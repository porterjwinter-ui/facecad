#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include "Document.hpp"
#include "Watch.hpp"
#include "Numbers.hpp"
#include <BRepCheck_Analyzer.hxx>
#include <functional>
#include <cstdio>
#include <cstring>
#include <cerrno>
#include <cstdlib>
#if defined(__linux__)
#include <unistd.h>   // gettid(), for the watchdog's timer; nothing else here needs it
#endif
#include <ctime>
#include <csignal>
#include <Standard_ErrorHandler.hxx>
#include <OSD.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepAlgoAPI_Defeaturing.hxx>
#include "Form.hpp"
#include "MeshSteps.hpp"
#include "SketchProject.hpp"
#include <optional>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <BRepTools_ReShape.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include "Surfaces.hpp"
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <map>
#include <set>
#include <BRepAlgoAPI_Cut.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <BRepAdaptor_CompCurve.hxx>
#include <gp_Lin.hxx>
#include <GProp_GProps.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomLProp_SLProps.hxx>
#include <BRepIntCurveSurface_Inter.hxx>
#include <TopExp.hxx>
#include <gp_Trsf.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include "Interop.hpp"
#include <TopoDS_Iterator.hxx>
#include <TopExp_Explorer.hxx>

#include <BRepAdaptor_Surface.hxx>
#include <Standard_ErrorHandler.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS.hxx>
#include <gp_Ax3.hxx>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace {
// OCCT's signal handlers, so OCC_CATCH_SIGNALS can turn an access violation
// inside the kernel into a Standard_Failure. Floating-point traps stay off.
const bool kSignalsGuarded = [] { OSD::SetSignal(Standard_False); return true; }();

// A feature that runs away: OCCT can take minutes over some surface pairs, or
// loop on them for ever. A timer aimed at this thread deals with it in two
// steps. At the limit it raises the stop flag, and nothing else: the kernel's
// long operations look at that flag as they work (kernelProgress()) and give
// up cleanly, their own data in order. Most do. For one that never looks --
// stuck inside a single intersection -- the timer, some seconds later, throws
// an OCCT exception from the signal, which unwinds to the feature's
// OCC_CATCH_SIGNALS as a crash would. That second step leaves whatever was
// interrupted half done, and is there only because the alternative is an
// application that never comes back.
// FACECAD_KERNEL_SECONDS sets the limit (default 45).
#if defined(__linux__)
struct Watchdog {
  timer_t id{};
  bool made = false;
  static inline volatile sig_atomic_t expired = 0;
  static inline volatile sig_atomic_t ticks = 0;      // timer fires since the flag went up
  static inline volatile sig_atomic_t patience = 0;   // how many of those before the jump
  // Made ahead of time: a signal handler must not allocate.
  static inline Handle(Standard_Failure) theEnd;
  static void fire(int) {
    expired = 1;
    fc::gKernelStop = 1;
    ticks = ticks + 1;
    if (ticks <= patience) return;
    // Thrown only where something is there to catch it. With nothing to
    // catch it the kernel's answer to an exception is to end the program --
    // which it then did not manage either, and said so five times a second.
    if (!theEnd.IsNull() && Standard_ErrorHandler::IsInTryBlock()) theEnd->Jump();
  }
  static double limit() {
    static const double s = [] {
      const char* v = std::getenv("FACECAD_KERNEL_SECONDS");
      const double x = v ? fc::numberOr(v, 45.0) : 45.0;
      return x > 0 ? x : 45.0;
    }();
    return s;
  }
  void arm() {
    if (!made) {
      struct sigaction sa {};
      sa.sa_handler = fire;
      sigemptyset(&sa.sa_mask);
      sa.sa_flags = SA_NODEFER;     // left by a long jump, so never left blocked
      sigaction(SIGRTMIN + 3, &sa, nullptr);
      sigevent sev {};
      sev.sigev_notify = SIGEV_THREAD_ID;
      sev.sigev_signo = SIGRTMIN + 3;
      sev._sigev_un._tid = gettid();
      made = timer_create(CLOCK_MONOTONIC, &sev, &id) == 0;
    }
    if (theEnd.IsNull()) theEnd = new Standard_Failure("the modelling kernel took too long on this and was stopped");
    expired = 0;
    fc::gKernelStop = 0;
    ticks = 0;
    if (!made) return;
    const double s = limit();
    // Time to notice the flag before being thrown out: a quarter of the
    // limit again, and never less than two seconds.
    patience = sig_atomic_t(std::max(2.0, 0.25 * s) / 0.2);
    // After the limit it keeps firing: OCCT catches the exception itself in
    // places (one face pair given up) and goes on to the next, which can be
    // stuck just the same.
    itimerspec t {};
    t.it_value.tv_sec = time_t(s);
    t.it_value.tv_nsec = long((s - std::floor(s)) * 1e9);
    t.it_interval.tv_nsec = 200000000;
    timer_settime(id, 0, &t, nullptr);
  }
  void disarm() {
    // The flag is this feature's: kernel calls made outside a rebuild must
    // not find it still up.
    if (made) {
      itimerspec t {};
      timer_settime(id, 0, &t, nullptr);
    }
    fc::gKernelStop = 0;
  }
};
#else
// Not Linux (macOS, Windows): a timer that interrupts one chosen thread is a
// Linux thing (timer_create with SIGEV_THREAD_ID, a real-time signal). Here
// only the first of the two steps is taken: a thread of its own waits out the
// limit and raises the stop flag, which the kernel's long operations look at
// as they work, and the feature is reported as having taken too long, as on
// Linux. The second step is not there: an operation that never looks at the
// flag is not thrown out, and runs until it ends by itself. That is the
// honest half -- the half that leaves the kernel's data in order -- and it is
// what stops most runaway features on Linux too.
struct Watchdog {
  static inline std::atomic<int> expired{0};
  // One clock for the process, as the flags it raises are the process's (one
  // rebuild runs at a time: see below). It is never destroyed and its thread
  // never joined: the thread sleeps until the program ends, and nothing it
  // touches is taken away under it on the way out.
  struct Clock {
    std::mutex m;
    std::condition_variable cv;
    bool armed = false;
    unsigned long turn = 0;                           // which arm() the deadline is of
    std::chrono::steady_clock::time_point at;
  };
  static Clock& clock() {
    static Clock* const c = [] {
      Clock* k = new Clock;
      try {
        std::thread([k] {
          std::unique_lock<std::mutex> lock(k->m);
          for (;;) {
            if (!k->armed) { k->cv.wait(lock); continue; }
            const unsigned long turn = k->turn;
            const auto at = k->at;
            // Woken early: disarmed, or armed again for the next feature.
            if (k->cv.wait_until(lock, at, [&] { return !k->armed || k->turn != turn; })) continue;
            // The limit has passed and the same feature is still being built.
            expired = 1;
            fc::gKernelStop = 1;
            k->armed = false;
          }
        }).detach();
      } catch (...) {}      // no thread to be had: no time limit, as on Linux with no timer
      return k;
    }();
    return *c;
  }
  // The same limit, set the same way, as on Linux above.
  static double limit() {
    static const double s = [] {
      const char* v = std::getenv("FACECAD_KERNEL_SECONDS");
      const double x = v ? fc::numberOr(v, 45.0) : 45.0;
      return x > 0 ? x : 45.0;
    }();
    return s;
  }
  void arm() {
    Clock& c = clock();
    std::lock_guard<std::mutex> lock(c.m);
    expired = 0;
    fc::gKernelStop = 0;
    c.at = std::chrono::steady_clock::now() +
           std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(limit()));
    c.armed = true;
    ++c.turn;
    c.cv.notify_one();
  }
  void disarm() {
    Clock& c = clock();
    std::lock_guard<std::mutex> lock(c.m);
    c.armed = false;
    ++c.turn;
    c.cv.notify_one();
    // The flag is this feature's: kernel calls made outside a rebuild must
    // not find it still up.
    fc::gKernelStop = 0;
  }
};
#endif
thread_local Watchdog gWatchdog;
// (A watchdog of its own for each thread that builds: its timer is aimed at
// the thread that armed it, the signal is handled on that thread, and the
// jump out of a stuck operation lands in that thread's own OCC_CATCH_SIGNALS
// -- OCCT keeps its error handlers by thread. The flags it raises are the
// process's, which is right while only one rebuild runs at a time; that is
// what gBuilding is for.)

// --- a rebuild as it runs (Document::watchBuild, setBuildRunner) -------------
std::atomic<bool> gBuilding{false};
std::function<void(const fc::Document::BuildEvent&)> gBuildWatch;
fc::Document::BuildRunner gBuildRunner;
double gBuildSlowMs = 60.0;
std::atomic<int> gSlowStepMs{-1};          // -1: not yet read from the environment

int slowStepMs() {
  int ms = gSlowStepMs.load();
  if (ms < 0) {
    const char* v = std::getenv("FACECAD_TEST_SLOW_STEP_MS");
    ms = v ? std::max(0, int(fc::numberOr(v, 0.0))) : 0;
    gSlowStepMs.store(ms);
  }
  return ms;
}

void tellBuild(const fc::Document::BuildEvent& ev) {
  if (!gBuildWatch) return;
  try { gBuildWatch(ev); } catch (...) {}      // a listener never stops a rebuild
}

// Asked for while a rebuild is running: refused, and said. (It cannot be
// queued -- every caller uses the answer at once -- and run inside the first
// it would change the design under the thread that is building it.)
bool refusedWhileBuilding(const char* what) {
  if (!gBuilding.load()) return false;
  std::fprintf(stderr, "facecad: %s refused: a rebuild is running\n", what);
  return true;
}
}  // namespace

namespace fc {

namespace {
bool anyEdge(const TopoDS_Shape&) { return true; }

// The plane a planar face lies in, with an X direction taken from the
// surface itself so the sketch's 2D axes are reproducible rather than
// whatever OCCT happens to hand back.
// The plane of a flat face, looking out of the material. False when the face
// is not flat: there is no plane to give, and a made-up one (the world's XY,
// as it used to be) put the sketch somewhere it had never been asked to go.
bool planeOfFace(const TopoDS_Shape& s, gp_Pln& pl) {
  try {
    if (s.IsNull() || s.ShapeType() != TopAbs_FACE) return false;
    if (!fc::flatPlane(TopoDS::Face(s), pl)) return false;
    if (s.Orientation() == TopAbs_REVERSED) {
      gp_Ax1 ax = pl.Axis(); ax.Reverse();
      pl.SetAxis(ax);
    }
    return true;
  } catch (...) { return false; }
}

// A feature parameter that is a bare number whatever unit the design is in:
// how many, how many times as big, a place along something from 0 to 1, a
// choice, a switch. An expression for one is never a length -- "count = n"
// with n = 4 is four in an inch design too, not 101.
bool bareNumber(const std::string& name) {
  static const std::set<std::string> known = {
      "count", "count2", "turns", "sx", "sy", "sz", "u", "v", "opacity", "aspect", "level", "scale",
      "type", "mode", "op", "extent", "profile", "plane", "side", "keep", "tool", "display",
      "both", "frenet", "toolIsFace", "flip", "deboss", "separate", "right", "modeled", "symmetric",
      "fit", "align", "ruled", "tangent", "chain", "copy", "half", "solid", "closed", "railScale"};
  return known.count(name) != 0;
}

// What a sketch's dimensions are called after: its name as something that
// can be typed in an expression (letters, digits and underscores).
std::string sketchPrefix(const std::string& name) {
  std::string out;
  for (char ch : name) out += std::isalnum(static_cast<unsigned char>(ch)) || ch == '_' ? ch : '_';
  if (out.empty() || std::isdigit(static_cast<unsigned char>(out[0]))) out = "_" + out;
  return out;
}

// `expr` with every name that starts `from`_ starting `to`_ instead.
std::string reprefixed(const std::string& expr, const std::string& from, const std::string& to) {
  std::string out;
  for (std::size_t i = 0; i < expr.size();) {
    const unsigned char ch = static_cast<unsigned char>(expr[i]);
    if (std::isalpha(ch) || ch == '_') {
      std::size_t e = i;
      while (e < expr.size() && (std::isalnum(static_cast<unsigned char>(expr[e])) || expr[e] == '_')) ++e;
      const std::string word = expr.substr(i, e - i);
      out += word.size() > from.size() + 1 && word.compare(0, from.size() + 1, from + "_") == 0 ? to + word.substr(from.size()) : word;
      i = e;
    } else if (std::isdigit(ch) || ch == '.') {
      // A whole number at once: the 'e' of 1e3 is not the start of a name.
      double skipped = 0;
      const std::size_t used = readNumber(expr, i, skipped);
      out += expr.substr(i, used ? used : 1);
      i += used ? used : 1;
    } else out += expr[i++];
  }
  return out;
}
}  // namespace

void Document::renameFeature(FeatureId id, const std::string& name) {
  Feature* f = feature(id);
  if (!f || name.empty() || f->name == name) return;
  const std::string was = f->name;
  f->name = name;
  if (f->kind != FeatureKind::Sketch) return;
  // What was written in terms of this sketch's dimensions under its old name
  // is written in terms of its new one.
  const std::string from = sketchPrefix(was), to = sketchPrefix(name);
  if (from == to) return;
  for (auto& g : myFeatures) {
    for (auto& q : g.params) if (!q.expression.empty()) q.expression = reprefixed(q.expression, from, to);
    if (g.sketch)
      for (const auto& c : g.sketch->constraints())
        if (!c.expression.empty()) {
          const std::string now = reprefixed(c.expression, from, to);
          if (now != c.expression) g.sketch->setExpression(c.id, now);
        }
  }
  for (auto& u : myUserParams) if (!u.expression.empty()) u.expression = reprefixed(u.expression, from, to);
}

double Feature::p(const std::string& n, double dflt) const {
  for (const auto& q : params) if (q.name == n) return q.value;
  return dflt;
}
void Feature::setP(const std::string& n, double v) {
  for (auto& q : params) if (q.name == n) { q.value = v; return; }
  params.push_back({n, v, {}});
}

Document::Document() { myUndo.push_back(capture("new")); myUndoAt = 1; }

Document::Document(const Document& other) { *this = other; }

Document& Document::operator=(const Document& o) {
  if (this == &o) return *this;
  myFeatures = o.myFeatures;
  myBody = o.myBody;
  myMarker = o.myMarker;
  myNextId = o.myNextId;
  myProps = o.myProps;
  myAngleVars = o.myAngleVars;
  myRevision = o.myRevision;
  myUserParams = o.myUserParams;
  myVars = o.myVars;
  myInPreview = o.myInPreview;
  myFits = o.myFits;
  myPreviewBase = o.myPreviewBase;
  myPreviewBody = o.myPreviewBody;
  myUndo = o.myUndo;
  myUndoAt = o.myUndoAt;
  myInTransaction = o.myInTransaction;
  myStepMs = o.myStepMs;
  // Drawings of its own, and the same one wherever the original used the
  // same one: the feature list and every undo entry hold a sketch by pointer.
  std::map<const sketch::Sketch*, std::shared_ptr<sketch::Sketch>> mine;
  auto own = [&](std::vector<Feature>& features) {
    for (auto& f : features) {
      if (!f.sketch) continue;
      std::shared_ptr<sketch::Sketch>& copy = mine[f.sketch.get()];
      if (!copy) {
        copy = std::make_shared<sketch::Sketch>();
        copy->restoreState(f.sketch->captureState());
      }
      f.sketch = copy;
    }
  };
  own(myFeatures);
  own(myPreviewBase.features);
  for (auto& s : myUndo) own(s.features);
  return *this;
}

FeatureId Document::addFeature(Feature f) {
  if (f.id == 0) f.id = myNextId++;
  else if (f.id >= myNextId) myNextId = f.id + 1;
  if (f.name.empty()) f.name = "Feature" + std::to_string(f.id);
  myFeatures.push_back(std::move(f));
  return myFeatures.back().id;
}

double Document::unitScale(const std::string& u) {
  if (u == "cm") return 10.0;
  if (u == "m")  return 1000.0;
  if (u == "in") return 25.4;
  if (u == "ft") return 304.8;
  return 1.0;
}

std::string Document::prop(const std::string& key, const std::string& dflt) const {
  auto it = myProps.find(key);
  return it == myProps.end() ? dflt : it->second;
}
void Document::setProp(const std::string& key, const std::string& value) {
  if (value.empty()) myProps.erase(key);
  else myProps[key] = value;
}

// ------------------------------------------------------------- authoring

FeatureId Document::addBox(double dx, double dy, double dz, const gp_Pnt& at) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Box;
  f.name = "Box" + std::to_string(f.id);
  f.params = {{"dx",dx,{}},{"dy",dy,{}},{"dz",dz,{}},
              {"x",at.X(),{}},{"y",at.Y(),{}},{"z",at.Z(),{}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addCylinder(double x,double y,double z,double r,double h) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Cylinder;
  f.name = "Cylinder" + std::to_string(f.id);
  f.params = {{"x",x,{}},{"y",y,{}},{"z",z,{}},{"r",r,{}},{"h",h,{}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addCylinderAlong(const gp_Pnt& base, const gp_Dir& along,
                                     double r, double h) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Cylinder;
  f.name = "Cylinder" + std::to_string(f.id);
  f.params = {{"x", base.X(), {}}, {"y", base.Y(), {}}, {"z", base.Z(), {}},
              {"r", r, {}}, {"h", h, {}}};
  f.axisOrigin = base;
  f.axisDir = along;
  myFeatures.push_back(f);
  return f.id;
}

// Every primitive shares this shape: add the solid, then -- unless the user
// asked for a separate body -- add the boolean against what came before. TWO
// features, so both the primitive and the operation stay editable afterwards,
// which is what makes "make that hole 2mm bigger" a one-click edit instead of a
// delete-and-redo.
FeatureId Document::finishPrimitive(FeatureId prim, int op) {
  switch (op) {
    // Join, with nothing yet to join to, is just the solid: a step that fuses
    // it with nothing is clutter in the timeline, and deleting it changed
    // nothing.
    case 1: if (!myBody.isNull()) addFuse(prim); break;
    case 2: addCut(prim);  break;
    case 3: addIntersect(prim); break;
    default: break;                 // 0 == new body
  }
  return prim;
}

FeatureId Document::addBoxAt(double x, double y, double z,
                             double dx, double dy, double dz, int op) {
  return finishPrimitive(addBox(dx, dy, dz, gp_Pnt(x, y, z)), op);
}

FeatureId Document::addCylinderOp(const gp_Pnt& base, const gp_Dir& axis,
                                  double r, double h, int op) {
  return finishPrimitive(addCylinderAlong(base, axis, r, h), op);
}

FeatureId Document::addSphere(const gp_Pnt& centre, double r, int op) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Sphere;
  f.name = "Sphere" + std::to_string(f.id);
  f.params = {{"x", centre.X(), {}}, {"y", centre.Y(), {}}, {"z", centre.Z(), {}},
              {"r", r, {}}};
  myFeatures.push_back(f);
  return finishPrimitive(f.id, op);
}

FeatureId Document::addTorus(const gp_Pnt& centre, double ring, double tube, int op) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Torus;
  f.name = "Torus" + std::to_string(f.id);
  f.params = {{"x", centre.X(), {}}, {"y", centre.Y(), {}}, {"z", centre.Z(), {}},
              {"R", ring, {}}, {"r", tube, {}}};
  myFeatures.push_back(f);
  return finishPrimitive(f.id, op);
}

FeatureId Document::addCone(const gp_Pnt& base, double r1, double r2,
                            double h, int op) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Cone;
  f.name = "Cone" + std::to_string(f.id);
  f.params = {{"x", base.X(), {}}, {"y", base.Y(), {}}, {"z", base.Z(), {}},
              {"r1", r1, {}}, {"r2", r2, {}}, {"h", h, {}}};
  myFeatures.push_back(f);
  return finishPrimitive(f.id, op);
}

FeatureId Document::addWedge(double dx, double dy, double dz, double topX, int op) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Wedge;
  f.name = "Wedge" + std::to_string(f.id);
  f.params = {{"dx", dx, {}}, {"dy", dy, {}}, {"dz", dz, {}}, {"tx", topX, {}}};
  myFeatures.push_back(f);
  return finishPrimitive(f.id, op);
}

FeatureId Document::addDraft(const std::vector<ElementKey>& faces,
                             double angleRad, const gp_Dir& pullDir) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Draft;
  f.name = "Draft" + std::to_string(f.id);
  f.refs = faces;
  f.params = {{"angle", angleRad, {}}};
  f.axisDir = pullDir;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addScale(double sx, double sy, double sz) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Scale;
  f.name = "Scale" + std::to_string(f.id);
  f.params = {{"sx", sx, {}}, {"sy", sy, {}}, {"sz", sz, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addSplitBody(const gp_Pnt& on, const gp_Dir& normal,
                                 bool keepBoth) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::SplitBody;
  f.name = "Split" + std::to_string(f.id);
  f.params = {{"both", keepBoth ? 1.0 : 0.0, {}}};
  f.axisOrigin = on;
  f.axisDir = normal;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addThicken(double thickness) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Thicken;
  f.name = "Thicken" + std::to_string(f.id);
  f.params = {{"t", thickness, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addIntersect(FeatureId tool) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Intersect;
  f.name = "Intersect" + std::to_string(f.id);
  f.params = {{"tool", double(tool), {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addSweep(FeatureId profileSketch, FeatureId pathSketch,
                             bool frenet, int op) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Sweep;
  f.name = "Sweep" + std::to_string(f.id);
  f.profileOf = profileSketch;
  f.profiles = {profileSketch, pathSketch};
  f.params = {{"frenet", frenet ? 1.0 : 0.0, {}}, {"op", double(op), {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addSweepAlong(FeatureId profileSketch, const std::vector<ElementKey>& path,
                                  bool frenet, int op) {
  // A sweep like any other, with no path sketch (the 0 keeps the place a
  // guide rail's sketch comes after) and its path among its references.
  const FeatureId id = addSweep(profileSketch, 0, frenet, op);
  Feature* f = feature(id);
  f->refs = path;
  f->props["pathRefs"] = std::to_string(path.size());
  return id;
}

FeatureId Document::addCoil(const gp_Pnt& centre, const gp_Dir& axis, double r,
                            double pitch, double turns, double wireRadius, int op) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Coil;
  f.name = "Coil" + std::to_string(f.id);
  f.axisOrigin = centre;
  f.axisDir = axis;
  f.params = {{"r", r, {}}, {"pitch", pitch, {}}, {"turns", turns, {}},
              {"wire", wireRadius, {}}};
  myFeatures.push_back(f);
  return finishPrimitive(f.id, op);
}

FeatureId Document::addPipe(FeatureId pathSketch, double outer, double inner, int op) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Pipe;
  f.name = "Pipe" + std::to_string(f.id);
  f.profileOf = pathSketch;
  f.profiles = {pathSketch};
  f.params = {{"outer", outer, {}}, {"inner", inner, {}}, {"op", double(op), {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addOffsetPlane(const ElementKey& fromFace, double distance) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::ConstructionPlane;
  f.name = "Plane" + std::to_string(f.id);
  f.refs = {fromFace};
  f.hasPlaneFace = true;
  f.planeFace = fromFace;
  f.params = {{"d", distance, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addOffsetPlaneAt(const gp_Pnt& origin, const gp_Dir& normal,
                                     double distance) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::ConstructionPlane;
  f.name = "Plane" + std::to_string(f.id);
  f.planeOrigin = origin;
  f.planeNormal = normal;
  f.params = {{"d", distance, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addAnglePlane(const gp_Pnt& origin, const gp_Dir& edgeDir,
                                  const gp_Dir& refNormal, double angleRad) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::ConstructionPlane;
  f.name = "Plane" + std::to_string(f.id);
  f.planeOrigin = origin;
  f.planeNormal = refNormal;
  f.axisDir = edgeDir;
  f.params = {{"angle", angleRad, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addMidplane(const gp_Pnt& a, const gp_Pnt& b,
                                const gp_Dir& normal) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::ConstructionPlane;
  f.name = "Midplane" + std::to_string(f.id);
  f.planeOrigin = gp_Pnt((a.X() + b.X()) / 2, (a.Y() + b.Y()) / 2,
                         (a.Z() + b.Z()) / 2);
  f.planeNormal = normal;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addConstructionAxis(const gp_Pnt& origin, const gp_Dir& dir) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::ConstructionAxis;
  f.name = "Axis" + std::to_string(f.id);
  f.axisOrigin = origin;
  f.axisDir = dir;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addConstructionPoint(const gp_Pnt& at) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::ConstructionPoint;
  f.name = "Point" + std::to_string(f.id);
  f.axisOrigin = at;
  myFeatures.push_back(f);
  return f.id;
}

std::vector<Datum> Document::datums() const {
  std::vector<Datum> out;
  for (const auto& f : myFeatures) {
    if (f.suppressed) continue;
    Datum d;
    d.id = f.id;
    d.name = f.name;
    switch (f.kind) {
      case FeatureKind::ConstructionPlane: {
        d.kind = Datum::Kind::Plane;
        gp_Pnt o = f.planeOrigin;
        gp_Dir n = f.planeNormal;
        // A plane anchored to a FACE follows that face. That is the whole
        // point of anchoring it: an offset plane that stays put when the face
        // it was measured from moves is a plane in the wrong place.
        if (f.hasPlaneFace && !myBody.isNull()) {
          Resolved r = myBody.resolve(f.planeFace);
          if (r.conf != Confidence::Lost && !r.shapes.empty() &&
              r.one().ShapeType() == TopAbs_FACE) {
            try {
              BRepAdaptor_Surface su(TopoDS::Face(r.one()), Standard_True);
              if (su.GetType() == GeomAbs_Plane) {
                const gp_Pln pl = asItLooks(su.Plane());
                o = pl.Location();
                n = pl.Axis().Direction();
                if (r.one().Orientation() == TopAbs_REVERSED) n.Reverse();
              }
            } catch (const Standard_Failure&) {}
          }
        }
        const double dist = f.p("d", 0);
        if (std::fabs(f.p("angle", 0)) > 1e-12) {
          // Tilted about the stored edge direction.
          n.Rotate(gp_Ax1(o, f.axisDir), f.p("angle"));
        }
        d.origin = o.Translated(gp_Vec(n) * dist);
        d.normal = n;
        // A stable X: project global X onto the plane, falling back to Y when
        // the normal IS X. Deterministic, so re-entering a sketch on this
        // plane gives the same axes as last time.
        gp_Dir ref = std::fabs(n.Dot(gp_Dir(1, 0, 0))) > 0.9 ? gp_Dir(0, 1, 0)
                                                             : gp_Dir(1, 0, 0);
        // A plane of a coordinate system keeps that system's X.
        if (f.p("ucs") != 0.0 && !f.planeXDir.IsParallel(n, 1e-6)) ref = f.planeXDir;
        const gp_Vec x = gp_Vec(ref) - gp_Vec(n) * gp_Vec(ref).Dot(gp_Vec(n));
        d.xdir = x.Magnitude() > 1e-9 ? gp_Dir(x) : gp_Dir(0, 1, 0);
        break;
      }
      case FeatureKind::ConstructionAxis:
        d.kind = Datum::Kind::Axis;
        d.origin = f.axisOrigin;
        d.normal = f.axisDir;
        break;
      case FeatureKind::ConstructionPoint:
        d.kind = Datum::Kind::Point;
        d.origin = f.axisOrigin;
        break;
      default:
        continue;
    }
    out.push_back(d);
  }
  return out;
}

std::vector<FeatureId> Document::idList(const std::string& csv) {
  std::vector<FeatureId> out;
  std::size_t at = 0;
  while (at < csv.size()) {
    const std::size_t comma = csv.find(',', at);
    const std::string tok = csv.substr(at, comma == std::string::npos ? std::string::npos : comma - at);
    if (!tok.empty()) out.push_back(FeatureId(std::strtoull(tok.c_str(), nullptr, 10)));
    if (comma == std::string::npos) break;
    at = comma + 1;
  }
  return out;
}

std::string Document::idList(const std::vector<FeatureId>& ids) {
  std::string out;
  for (FeatureId i : ids) out += (out.empty() ? "" : ",") + std::to_string(i);
  return out;
}

void Document::setTargetBodies(FeatureId feature, const std::vector<FeatureId>& bodies) {
  if (Feature* f = this->feature(feature)) {
    if (bodies.empty()) f->props.erase("bodies");
    else f->props["bodies"] = idList(bodies);
  }
}

FeatureId Document::addCombine(FeatureId target, const std::vector<FeatureId>& tools, int op, bool keepTools) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::Combine;
  f.name = "Combine" + std::to_string(f.id);
  f.params = {{"op", double(op), {}}, {"keep", keepTools ? 1.0 : 0.0, {}}};
  f.props["target"] = std::to_string(target);
  f.props["tools"] = idList(tools);
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addRemoveBodies(const std::vector<FeatureId>& bodies) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::RemoveBody;
  f.name = "Remove" + std::to_string(f.id);
  f.props["bodies"] = idList(bodies);
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addDeleteFaces(const std::vector<ElementKey>& faces) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::DeleteFace;
  f.name = "DeleteFace" + std::to_string(f.id);
  f.refs = faces;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addSplitFaces(const std::vector<ElementKey>& faces, const ElementKey& toolFace,
                                  const gp_Pnt& planeAt, const gp_Dir& planeNormal) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::SplitFace;
  f.name = "SplitFace" + std::to_string(f.id);
  // The tool is the LAST ref when it is a face; otherwise the plane.
  f.refs = faces;
  if (toolFace.feature) { f.refs.push_back(toolFace); f.params = {{"toolIsFace", 1.0, {}}}; }
  else f.params = {{"toolIsFace", 0.0, {}}};
  f.axisOrigin = planeAt;
  f.axisDir = planeNormal;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addFilletEx(const std::vector<ElementKey>& picks, int type, double r, double r2, bool chain) {
  const FeatureId id = addFilletByKeys(picks, r, chain);
  Feature& f = myFeatures.back();
  f.params.push_back({"type", double(type), {}});
  f.params.push_back({"r2", r2, {}});
  return id;
}

FeatureId Document::addChamferEx(const std::vector<ElementKey>& picks, int type, double d, double d2,
                                 double angleRad, bool flip, bool chain) {
  const FeatureId id = addChamfer(picks, d, chain);
  Feature& f = myFeatures.back();
  f.params.push_back({"type", double(type), {}});
  f.params.push_back({"d2", d2, {}});
  f.params.push_back({"angle", angleRad, {}, true});
  f.params.push_back({"flip", flip ? 1.0 : 0.0, {}});
  return id;
}

FeatureId Document::addMoveEx(const gp_Vec& delta, const gp_Dir& axis, const gp_Pnt& pivot, double angleRad,
                              bool copy, const std::vector<FeatureId>& bodies) {
  const FeatureId id = addMove(delta.X(), delta.Y(), delta.Z(), copy);
  Feature& f = myFeatures.back();
  f.params.push_back({"angle", angleRad, {}, true});
  f.params.push_back({"ox", pivot.X(), {}});
  f.params.push_back({"oy", pivot.Y(), {}});
  f.params.push_back({"oz", pivot.Z(), {}});
  f.axisDir = axis;
  if (!bodies.empty()) f.props["bodies"] = idList(bodies);
  return id;
}

FeatureId Document::addSplitBodyByFace(const ElementKey& toolFace, bool keepBoth) {
  const FeatureId id = addSplitBody(gp_Pnt(), gp_Dir(0, 0, 1), keepBoth);
  myFeatures.back().refs = {toolFace};
  return id;
}

std::vector<std::pair<FeatureId, TopoDS_Shape>> Document::bodyParts(const Body& body) const {
  std::vector<std::pair<FeatureId, TopoDS_Shape>> out;
  if (body.isNull()) return out;
  auto idOf = [&](const TopoDS_Shape& s) {
    // The earliest feature that named one of its faces made it.
    FeatureId first = 0;
    for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
      ElementKey k;
      if (!body.keyOf(f.Current(), k) || k.kind != Kind::Face) continue;
      if (k.feature && (!first || indexOf(k.feature) < indexOf(first))) first = k.feature;
    }
    return first;
  };
  const TopoDS_Shape& s = body.shape();
  if (s.ShapeType() == TopAbs_COMPOUND) {
    for (TopoDS_Iterator it(s); it.More(); it.Next()) {
      const TopoDS_Shape c = it.Value();
      if (c.ShapeType() == TopAbs_COMPOUND)
        for (TopExp_Explorer e(c, TopAbs_SOLID); e.More(); e.Next()) out.emplace_back(idOf(e.Current()), e.Current());
      else out.emplace_back(idOf(c), c);
    }
  } else if (s.ShapeType() == TopAbs_SOLID || s.ShapeType() == TopAbs_SHELL || s.ShapeType() == TopAbs_FACE) {
    // A surface body can be a single face.
    out.emplace_back(idOf(s), s);
  } else {
    for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) out.emplace_back(idOf(e.Current()), e.Current());
  }
  // No two bodies answer to one id: whatever acts on "body 2" would act on
  // both. Where a feature has left several (a cut that parts a body, a split
  // into three), the first keeps the id and the rest get it with a count on
  // top, in an order that does not depend on how the kernel listed them.
  std::map<FeatureId, std::vector<std::size_t>> sharing;
  for (std::size_t i = 0; i < out.size(); ++i) sharing[out[i].first].push_back(i);
  for (auto& [shared, who] : sharing) {
    if (who.size() < 2) continue;
    std::vector<std::pair<std::array<double, 3>, std::size_t>> placed;
    for (std::size_t i : who) {
      Bnd_Box bb;
      BRepBndLib::Add(out[i].second, bb);
      double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
      if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
      placed.push_back({{std::round((x0 + x1) * 5e2) / 1e3, std::round((y0 + y1) * 5e2) / 1e3, std::round((z0 + z1) * 5e2) / 1e3}, i});
    }
    std::sort(placed.begin(), placed.end());
    for (std::size_t n = 1; n < placed.size(); ++n)
      out[placed[n].second].first = shared + FeatureId(n) * (FeatureId(1) << 20);
  }
  return out;
}

namespace {
std::string u64List(const std::vector<std::uint64_t>& v) {
  std::string out;
  for (auto x : v) out += (out.empty() ? "" : ",") + std::to_string(x);
  return out;
}
std::vector<std::uint64_t> u64Parse(const std::string& csv) {
  std::vector<std::uint64_t> out;
  std::size_t at = 0;
  while (at < csv.size()) {
    std::size_t c = csv.find(',', at);
    if (c == std::string::npos) c = csv.size();
    if (c > at) out.push_back(std::strtoull(csv.substr(at, c - at).c_str(), nullptr, 10));
    at = c + 1;
  }
  return out;
}
}  // namespace

namespace {
// A reference that now answers to several faces -- the one it named has been
// cut in pieces that cannot be told apart by what is beside them. One is not
// picked for the user: a hole drilled on "one of them" lands on a different
// one after the next edit.
std::string severalPieces(const char* what, std::size_t n) {
  return std::string(what) + " is in " + std::to_string(n) + " pieces now - pick the one that is meant";
}

// The profiles a feature was given, found again in the sketch as it is now.
//
// A profile is picked by its place in the sketch's list of regions, and that
// place shifts when a loop is drawn or deleted elsewhere in the sketch: the
// disk that was region 0 becomes region 1 and the extrude quietly moves to
// whatever is region 0 now. So beside the places is kept what each region IS
// (Profile::sides), written down at the first rebuild after the pick, and at
// every later rebuild the regions are looked up by that and the places put
// right. A region cut in pieces since is all its pieces; one that has lost a
// curve is what is left of it. False when a picked region is gone.
//
// Beside what each region is are kept where it was (its centre), whether
// another region had the same curves on the same sides just then, and the
// newest curve the sketch had. A long curve bounds many regions -- the top of
// a rectangle cut in three strips is on the same side of all three -- so
// "has a side in common and none against" took in the far strip when a hole
// was drawn in the near one. What the picked region can have become is made
// of its own sides and of curves drawn since, and of nothing else.
bool followProfiles(Feature& f, const std::vector<Profile>& profs, const sketch::Sketch* sk) {
  auto list = f.props.find("profiles");
  const bool asList = list != f.props.end() && !list->second.empty();
  std::vector<int> picked;
  if (asList) for (auto i : u64Parse(list->second)) picked.push_back(int(i));
  else if (int(f.p("profile", -1)) >= 0) picked.push_back(int(f.p("profile", -1)));
  static const char* const kept[] = {"profileKeys", "profileKeysFor", "profileAt", "profileDup", "profileTop"};
  if (picked.empty()) {
    for (const char* k : kept) f.props.erase(k);
    return true;
  }
  std::uint64_t top = 0;
  if (sk) for (const auto& e : sk->entities()) top = std::max<std::uint64_t>(top, e.id);
  auto placesText = [](const std::vector<int>& v) {
    std::string out;
    for (int x : v) out += (out.empty() ? "" : ",") + std::to_string(x);
    return out;
  };
  auto record = [&](const std::vector<int>& places) {
    std::string keys, where, dup;
    for (int i : places) {
      if (!keys.empty()) { keys += ';'; where += ';'; dup += ';'; }
      if (i < 0 || i >= int(profs.size())) { dup += '0'; continue; }
      const Profile& p = profs[std::size_t(i)];
      bool first = true;
      for (auto v : p.sides) { keys += (first ? "" : ".") + std::to_string(v); first = false; }
      where += numberText(p.cu) + "," + numberText(p.cv);
      bool twin = false;
      for (int j = 0; j < int(profs.size()) && !twin; ++j) twin = j != i && profs[std::size_t(j)].sides == p.sides;
      dup += twin ? '1' : '0';
    }
    f.props["profileKeys"] = keys;
    f.props["profileKeysFor"] = placesText(places);
    f.props["profileAt"] = where;
    f.props["profileDup"] = dup;
    f.props["profileTop"] = std::to_string(top);
  };

  auto keys = f.props.find("profileKeys");
  auto keysFor = f.props.find("profileKeysFor");
  if (keys == f.props.end() || keysFor == f.props.end() || keysFor->second != placesText(picked)) {
    record(picked);                       // picked just now, or in a design saved before this was kept
    return true;
  }
  auto part = [](const std::string& text, std::size_t n) {
    std::size_t at = 0;
    for (std::size_t i = 0; i < n && at <= text.size(); ++i) {
      const std::size_t semi = text.find(';', at);
      if (semi == std::string::npos) return std::string();
      at = semi + 1;
    }
    const std::size_t end = text.find(';', at);
    return text.substr(at, end == std::string::npos ? std::string::npos : end - at);
  };
  const std::string wheres = f.props.count("profileAt") ? f.props["profileAt"] : std::string();
  const std::string dups = f.props.count("profileDup") ? f.props["profileDup"] : std::string();
  const bool knowsTop = f.props.count("profileTop") != 0;
  const std::uint64_t topThen = knowsTop ? std::strtoull(f.props["profileTop"].c_str(), nullptr, 10) : 0;

  std::vector<int> now;
  bool gone = false;
  const std::string text = keys->second;
  for (std::size_t n = 0; n < picked.size(); ++n) {
    std::vector<std::uint64_t> key;
    for (auto v : [&] {
           std::vector<std::uint64_t> out;
           const std::string one = part(text, n);
           for (std::size_t p = 0; p < one.size();) {
             std::size_t dot = one.find('.', p);
             if (dot == std::string::npos) dot = one.size();
             if (dot > p) out.push_back(std::strtoull(one.substr(p, dot - p).c_str(), nullptr, 10));
             p = dot + 1;
           }
           return out;
         }()) key.push_back(v);
    if (key.empty()) {                    // nothing was known about it: its place stands
      if (std::find(now.begin(), now.end(), picked[n]) == now.end()) now.push_back(picked[n]);
      continue;
    }
    // What it can be now: regions with a side of it and none against it --
    // and, where it is known which curves have been drawn since, with no
    // side on a curve that was there then and was not one of its own.
    std::vector<int> found, loose;
    for (int i = 0; i < int(profs.size()); ++i) {
      bool shares = false, clashes = false, foreign = false;
      for (auto v : profs[std::size_t(i)].sides) {
        if (std::binary_search(key.begin(), key.end(), v)) shares = true;
        else if (std::binary_search(key.begin(), key.end(), v ^ 1ull)) clashes = true;
        else if (v / 2 <= topThen) foreign = true;
      }
      if (!shares || clashes) continue;
      loose.push_back(i);
      if (knowsTop && !foreign) found.push_back(i);
    }
    if (found.empty()) {
      // A design from before that was kept, or a region that has taken in a
      // neighbour (a curve between them deleted): the one that is the same,
      // else whatever has a side of it.
      for (int i : loose) if (profs[std::size_t(i)].sides == key) { found.push_back(i); break; }
      if (found.empty()) found = loose;
    }
    // Two regions that were the same in everything but place: the one that
    // is where this one was.
    const std::string where = part(wheres, n);
    if (found.size() > 1 && part(dups, n) == "1" && where.find(',') != std::string::npos) {
      const double u = numberOr(where.substr(0, where.find(','))), v = numberOr(where.substr(where.find(',') + 1));
      int best = found.front();
      double bestD = 1e300;
      for (int i : found) {
        const double d = std::hypot(profs[std::size_t(i)].cu - u, profs[std::size_t(i)].cv - v);
        if (d < bestD) { bestD = d; best = i; }
      }
      found.assign(1, best);
    }
    if (found.empty()) { gone = true; continue; }
    for (int i : found) if (std::find(now.begin(), now.end(), i) == now.end()) now.push_back(i);
  }
  if (gone || now.empty()) return false;
  if (now != picked) {
    if (asList || now.size() > 1) f.props["profiles"] = placesText(now);
    else f.setP("profile", now.front());
  }
  // Written afresh every time: the same regions, as they are now -- under
  // their new places, with the hole one has been given, where they have moved
  // to.
  record(now);
  return true;
}

// The regions a feature that is made from one profile is to be made from:
// the one picked -- or all its pieces, once it has been cut in several.
std::vector<int> pickedProfiles(const Feature& f, std::size_t count) {
  std::vector<int> out;
  if (auto it = f.props.find("profiles"); it != f.props.end())
    for (auto i : u64Parse(it->second))
      if (i < count && std::find(out.begin(), out.end(), int(i)) == out.end()) out.push_back(int(i));
  if (out.empty() && count) out.push_back(std::clamp(int(f.p("profile", 0)), 0, int(count) - 1));
  return out;
}

// Letters. A letter that was picked is that letter and no other ("letters");
// a text that was picked whole ("texts", by the text's own id) is every
// letter it has NOW, so the word can be changed after it has been extruded.
// In a design from before letters could be picked one by one neither is
// written, and there a picked letter stands for its whole text, as it did.
// False when a text picked whole is no longer in the sketch.
bool withWholeTexts(const Feature& f, const std::vector<Profile>& profs, std::vector<int>& chosen) {
  auto all = [&](sketch::EntityId owner) {
    bool any = false;
    for (int j = 0; j < int(profs.size()); ++j) {
      if (profs[std::size_t(j)].textOwner != owner) continue;
      any = true;
      if (std::find(chosen.begin(), chosen.end(), j) == chosen.end()) chosen.push_back(j);
    }
    return any;
  };
  const auto singly = f.props.find("letters");
  if (singly == f.props.end() || singly->second != "1") {
    const std::vector<int> picked = chosen;
    for (int c : picked)
      if (c >= 0 && c < int(profs.size()) && profs[std::size_t(c)].textOwner) all(profs[std::size_t(c)].textOwner);
  }
  bool there = true;
  if (const auto whole = f.props.find("texts"); whole != f.props.end())
    for (auto t : u64Parse(whole->second))
      if (!all(sketch::EntityId(t))) there = false;
  return there;
}
}  // namespace

FeatureId Document::addPointHoles(FeatureId sketch, const std::vector<std::uint64_t>& points, int type, double dia,
                                  double depth, double headDia, double headDepth, double sinkRad, double tipRad,
                                  bool flip) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::PointHole;
  f.name = "Hole" + std::to_string(f.id);
  f.profileOf = sketch;
  f.props["points"] = u64List(points);
  f.params = {{"type", double(type), {}}, {"dia", dia, {}}, {"depth", depth, {}}, {"headDia", headDia, {}},
              {"headDepth", headDepth, {}}, {"sink", sinkRad, {}, true}, {"tip", tipRad, {}, true},
              {"flip", flip ? 1.0 : 0.0, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addEmboss(FeatureId sketch, const std::vector<int>& profiles, const ElementKey& face,
                              double depth, bool deboss) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::Emboss;
  f.name = (deboss ? "Deboss" : "Emboss") + std::to_string(f.id);
  f.profileOf = sketch;
  std::string list;
  for (int i : profiles) list += (list.empty() ? "" : ",") + std::to_string(i);
  f.props["profiles"] = list;
  f.refs = {face};
  f.params = {{"depth", depth, {}}, {"deboss", deboss ? 1.0 : 0.0, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addRib(FeatureId sketch, const std::vector<std::uint64_t>& curves, double thickness, int side,
                           bool separate) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::Rib;
  f.name = (separate ? "Web" : "Rib") + std::to_string(f.id);
  f.profileOf = sketch;
  f.props["curves"] = u64List(curves);
  f.params = {{"t", thickness, {}}, {"side", double(side), {}}, {"separate", separate ? 1.0 : 0.0, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addThread(const ElementKey& cylFace, double pitch, double length, bool rightHand,
                              bool modeled, const std::string& designation) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::Thread;
  f.name = "Thread" + std::to_string(f.id);
  f.refs = {cylFace};
  f.props["size"] = designation;
  f.params = {{"pitch", pitch, {}}, {"length", length, {}}, {"right", rightHand ? 1.0 : 0.0, {}},
              {"modeled", modeled ? 1.0 : 0.0, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addPattern(const PatternSpec& sp) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::Pattern;
  static const char* const kNames[] = {"RectangularPattern", "CircularPattern", "PathPattern", "Mirror", "MoveFaces"};
  f.name = std::string(kNames[std::clamp(sp.type, 0, 4)]) + std::to_string(f.id);
  f.params = {{"type", double(sp.type), {}}, {"mode", double(sp.mode), {}}, {"count", double(sp.count), {}},
              {"count2", double(sp.count2), {}}, {"step", sp.step, {}}, {"step2", sp.step2, {}},
              {"angle", sp.angle, {}, true}, {"symmetric", sp.symmetric ? 1.0 : 0.0, {}},
              {"fit", sp.fit ? 1.0 : 0.0, {}}, {"align", sp.align ? 1.0 : 0.0, {}}};
  f.axisOrigin = sp.origin;
  f.axisDir = sp.dir1;
  f.planeNormal = sp.dir2;
  if (sp.mode == 2) f.refs = sp.faces;
  else f.props[sp.mode == 1 ? "features" : "bodies"] = idList(sp.sources);
  if (sp.mode == 0 && sp.sources.empty()) f.props.erase("bodies");
  f.profileOf = sp.pathSketch;
  if (!sp.pathCurves.empty()) f.props["pathCurves"] = u64List(sp.pathCurves);
  if (!sp.suppressed.empty()) {
    std::string list;
    for (int i : sp.suppressed) list += (list.empty() ? "" : ",") + std::to_string(i);
    f.props["suppress"] = list;
  }
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addSurface(const SurfaceSpec& sp) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::Surface;
  static const char* const kNames[] = {"SurfaceExtrude", "SurfaceRevolve", "SurfaceSweep", "SurfaceLoft",
                                       "Patch", "SurfaceOffset", "Ruled", "BoundaryFill"};
  f.name = std::string(kNames[std::clamp(sp.type, 0, 7)]) + std::to_string(f.id);
  f.params = {{"type", double(sp.type), {}}, {"d", sp.distance, {}}, {"angle", sp.angle, {}, true},
              {"symmetric", sp.symmetric ? 1.0 : 0.0, {}}, {"ruled", sp.ruled ? 1.0 : 0.0, {}},
              {"tangent", sp.tangent ? 1.0 : 0.0, {}}, {"op", double(sp.op), {}}};
  f.profileOf = sp.sketch;
  f.props["curves"] = u64List(sp.curves);
  if (sp.pathSketch) { f.profiles = {sp.pathSketch}; f.props["pathCurves"] = u64List(sp.pathCurves); }
  std::string secs;
  for (const auto& [sk, ids] : sp.sections) secs += (secs.empty() ? "" : ";") + std::to_string(sk) + "|" + u64List(ids);
  if (!secs.empty()) f.props["sections"] = secs;
  f.refs = sp.refs;
  if (!sp.bodies.empty()) f.props["tools"] = idList(sp.bodies);
  f.axisOrigin = sp.origin;
  f.axisDir = sp.axis;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addSurfaceEdit(int type, const std::vector<FeatureId>& bodies, const std::vector<ElementKey>& refs,
                                   double value, const gp_Pnt& at) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::SurfaceEdit;
  static const char* const kNames[] = {"Thicken", "Stitch", "Unstitch", "ReverseNormal", "Trim", "Untrim",
                                       "Extend", "DeleteFaces", "Merge", "ReplaceFace"};
  f.name = std::string(kNames[std::clamp(type, 0, 9)]) + std::to_string(f.id);
  f.params = {{"type", double(type), {}}, {"value", value, {}}, {"px", at.X(), {}}, {"py", at.Y(), {}}, {"pz", at.Z(), {}}};
  if (!bodies.empty()) f.props["bodies"] = idList(bodies);
  f.refs = refs;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addForm(const std::string& cage, int level) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::Form;
  f.name = "Form" + std::to_string(f.id);
  f.props["cage"] = cage;
  f.params = {{"level", double(level), {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addImport(const std::string& brep, const std::string& source) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::Import;
  std::string base = source;
  if (const auto slash = base.find_last_of("/\\"); slash != std::string::npos) base = base.substr(slash + 1);
  if (const auto dot = base.find_last_of('.'); dot != std::string::npos && dot > 0) base = base.substr(0, dot);
  f.name = base.empty() ? "Import" + std::to_string(f.id) : base;
  f.props["brep"] = brep;
  f.props["source"] = source;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addCanvas(const std::string& imageBase64, double aspect, int plane,
                              double x, double y, double w, double angleRad, double opacity) {
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::Canvas;
  f.name = "Canvas" + std::to_string(f.id);
  f.props["image"] = imageBase64;
  f.params = {{"plane", double(plane), {}}, {"x", x, {}}, {"y", y, {}}, {"w", w, {}},
              {"angle", angleRad, {}, true}, {"opacity", opacity, {}}, {"aspect", aspect, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addHole(const ElementKey& face, HoleType type, double diameter,
                            double depth, double headDiameter, double headDepth,
                            double sinkAngleRad, double u, double v, double tipAngleRad) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Hole;
  f.name = "Hole" + std::to_string(f.id);
  f.refs = {face};
  f.params = {{"type", double(int(type)), {}}, {"dia", diameter, {}},
              {"depth", depth, {}}, {"headDia", headDiameter, {}},
              {"headDepth", headDepth, {}}, {"sink", sinkAngleRad, {}},
              {"u", u, {}}, {"v", v, {}}, {"tip", tipAngleRad, {}, true}};
  // Across and along the face as the plane's own frame has them: see
  // steadyFrame.
  f.props["frame"] = "plane";
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addCut(FeatureId tool) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Cut;
  f.name = "Cut" + std::to_string(f.id);
  f.params = {{"tool", double(tool), {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addFuse(FeatureId tool) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Fuse;
  f.name = "Fuse" + std::to_string(f.id);
  f.params = {{"tool", double(tool), {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addFillet(double radius) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Fillet;
  f.name = "Fillet" + std::to_string(f.id);
  f.params = {{"r",radius,{}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addFilletByKeys(const std::vector<ElementKey>& picks,
                                    double radius, bool tangentChain) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::FilletEdges;
  f.name = "Fillet" + std::to_string(f.id);
  f.params = {{"r", radius, {}}, {"chain", tangentChain ? 1.0 : 0.0, {}}};
  f.refs = picks;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addChamfer(const std::vector<ElementKey>& picks,
                               double distance, bool tangentChain) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Chamfer;
  f.name = "Chamfer" + std::to_string(f.id);
  f.params = {{"d", distance, {}}, {"chain", tangentChain ? 1.0 : 0.0, {}}};
  f.refs = picks;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addOffsetFace(const ElementKey& face, double dist) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::OffsetFace;
  f.name = "OffsetFace" + std::to_string(f.id);
  f.params = {{"d",dist,{}}};
  f.refs.push_back(face);
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addSketch() {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Sketch;
  f.name = "Sketch" + std::to_string(f.id);
  f.sketch = std::make_shared<sketch::Sketch>();
  myFeatures.push_back(f);
  return f.id;
}

sketch::Sketch* Document::sketchOf(FeatureId id) {
  Feature* f = feature(id);
  return (f && f->sketch) ? f->sketch.get() : nullptr;
}

bool Document::setSketchPlane(FeatureId id, const gp_Pnt& o,
                              const gp_Dir& n, const gp_Dir& x) {
  Feature* f = feature(id);
  if (!f || f->kind != FeatureKind::Sketch) return false;
  f->planeOrigin = o; f->planeNormal = n; f->planeXDir = x;
  f->hasPlaneFace = false;
  return true;
}

bool Document::setSketchPlaneOnFace(FeatureId id, const ElementKey& face) {
  Feature* f = feature(id);
  if (!f || f->kind != FeatureKind::Sketch) return false;
  Resolved r = myBody.resolve(face);
  if (r.conf == Confidence::Lost || r.shapes.empty()) return false;
  // Seed the numeric fallback from the face as it stands, so the sketch still
  // has a sane pose if the reference later goes Lost.
  gp_Pln pl;
  if (!planeOfFace(r.one(), pl)) return false;      // a sketch stands on a flat face
  f->planeFace = face;
  f->hasPlaneFace = true;
  // Its frame is the plane's, not the face's own: see steadyFrame.
  f->props["frame"] = "plane";
  const gp_Ax3 frame = steadyFrame(pl.Axis().Direction(), pl.Location());
  f->planeOrigin = frame.Location();
  f->planeNormal = frame.Direction();
  f->planeXDir   = frame.XDirection();
  return true;
}

gp_Pln Document::sketchPlane(FeatureId id) const {
  const Feature* f = feature(id);
  if (!f) return gp_Pln();
  // The stored numbers, which recompute keeps in step with the face the
  // sketch is anchored to -- resolved against the body AS IT IS AT THE
  // SKETCH'S PLACE IN THE TIMELINE. Resolving here against the finished body
  // gave a pad the plane from the previous rebuild, so it lagged one edit
  // behind the face it stood on.
  return gp_Pln(gp_Ax3(f->planeOrigin, f->planeNormal, f->planeXDir));
}

FeatureId Document::addFaceExtrude(const std::vector<ElementKey>& faces, double height,
                                   int op, int extent, double second) {
  const FeatureId id = addPadEx(0, height, op, extent, second, -1);
  if (Feature* f = feature(id)) { f->refs = faces; f->name = "Extrude" + std::to_string(id); }
  return id;
}

FeatureId Document::addPadEx(FeatureId sketchFeature, double height, int op,
                             int extent, double second, int profileIndex) {
  const FeatureId id = addPad(sketchFeature, height, op);
  if (Feature* f = feature(id)) {
    f->setP("extent", extent);
    f->setP("h2", second);
    f->setP("profile", profileIndex);
  }
  return id;
}

FeatureId Document::addPad(FeatureId sketchFeature, double height, int op) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Pad;
  f.name = "Pad" + std::to_string(f.id);
  f.profileOf = sketchFeature;
  f.params = {{"h", height, {}}, {"op", double(op), {}}, {"profile", 0, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addRevolve(FeatureId sketchFeature, const gp_Pnt& o,
                               const gp_Dir& d, double angle, int op) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Revolve;
  f.name = "Revolve" + std::to_string(f.id);
  f.profileOf = sketchFeature;
  f.axisOrigin = o; f.axisDir = d;
  f.params = {{"angle", angle, {}}, {"op", double(op), {}}, {"profile", 0, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addLoft(const std::vector<FeatureId>& sketchFeatures) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Loft;
  f.name = "Loft" + std::to_string(f.id);
  f.profiles = sketchFeatures;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addMirror(const gp_Pnt& o, const gp_Dir& n) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Mirror;
  f.name = "Mirror" + std::to_string(f.id);
  f.axisOrigin = o; f.axisDir = n;
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addMirrorOnFace(const ElementKey& face) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Mirror;
  f.name = "Mirror" + std::to_string(f.id);
  f.refs.push_back(face);
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addLinearPattern(const gp_Dir& d, double step, int count) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::LinearPattern;
  f.name = "LinearPattern" + std::to_string(f.id);
  f.axisDir = d;
  f.params = {{"step", step, {}}, {"count", double(count), {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addCircularPattern(const gp_Pnt& o, const gp_Dir& ax,
                                       int count, double angleSpan) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::CircularPattern;
  f.name = "CircularPattern" + std::to_string(f.id);
  f.axisOrigin = o; f.axisDir = ax;
  f.params = {{"count", double(count), {}}, {"span", angleSpan, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addShell(const std::vector<ElementKey>& openFaces,
                             double thickness) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Shell;
  f.name = "Shell" + std::to_string(f.id);
  f.refs = openFaces;
  f.params = {{"t", thickness, {}}};
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addMove(double dx, double dy, double dz, bool keepOriginal) {
  Feature f;
  f.id = myNextId++; f.kind = FeatureKind::Move;
  f.name = "Move" + std::to_string(f.id);
  f.params = {{"dx", dx, {}}, {"dy", dy, {}}, {"dz", dz, {}},
              {"copy", keepOriginal ? 1.0 : 0.0, {}}};
  myFeatures.push_back(f);
  return f.id;
}

void Document::clear() {
  myFeatures.clear();
  myProps.clear();
  myUserParams.clear();
  myVars.clear();
  myMarker = 0;
  myFits = FitState();
  // myNextId is deliberately NOT reset. An ElementKey names a face by the
  // feature that made it, so reusing ids would let a stale key from the old
  // document resolve against a face in the new one -- silently, and to the
  // wrong face.
}

Feature* Document::feature(FeatureId id) {
  for (auto& f : myFeatures) if (f.id == id) return &f;
  return nullptr;
}
const Feature* Document::feature(FeatureId id) const {
  for (const auto& f : myFeatures) if (f.id == id) return &f;
  return nullptr;
}

void Document::truncateFeatures(std::size_t count) {
  if (count >= myFeatures.size()) return;
  myFeatures.resize(count);
  if (myMarker >= myFeatures.size()) myMarker = 0;
}

// After the last feature is the end, and the end is 0: kept as a count equal
// to the number of features, the next feature added landed past the marker
// and was silently never built.
void Document::setMarker(std::size_t i) { myMarker = i >= myFeatures.size() ? 0 : i; }

// ------------------------------------------------------------ recompute

namespace {

// ---- fingerprints of a step's inputs, for the rebuild cache ----
void mix(std::size_t& h, std::size_t v) { h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2); }
void mix(std::size_t& h, double v) { std::uint64_t b = 0; std::memcpy(&b, &v, sizeof b); mix(h, std::size_t(b)); }
void mix(std::size_t& h, const std::string& v) { mix(h, std::hash<std::string>()(v)); }
void mix(std::size_t& h, const gp_XYZ& p) { mix(h, p.X()); mix(h, p.Y()); mix(h, p.Z()); }
void mix(std::size_t& h, const ElementKey& k) {
  mix(h, std::size_t(k.feature)); mix(h, std::size_t(k.kind)); mix(h, std::size_t(k.prov));
  mix(h, std::size_t(k.seed)); mix(h, std::size_t(k.parent));
}

std::size_t sketchSignature(const sketch::Sketch& s) {
  std::size_t h = 0x51ed270b;
  for (const auto& e : s.entities()) {
    mix(h, std::size_t(e.id)); mix(h, std::size_t(e.type)); mix(h, e.name);
    mix(h, std::size_t(e.construction)); mix(h, std::size_t(e.centerline));
    for (int p : e.params) mix(h, s.paramValue(p));
    mix(h, e.text); mix(h, e.font); mix(h, e.textHeight); mix(h, e.textAngle);
    mix(h, std::size_t(e.bold)); mix(h, std::size_t(e.italic)); mix(h, std::size_t(e.textAlign));
    mix(h, std::size_t(e.textPath)); mix(h, std::size_t(e.textFlip)); mix(h, std::size_t(e.textVAlign));
    for (auto b : e.textBox) mix(h, std::size_t(b));
    mix(h, std::size_t(e.splineDeg)); mix(h, std::size_t(e.periodic)); mix(h, std::size_t(e.fit));
    for (const auto& t : e.fitTangents) { mix(h, t.first); mix(h, t.second); }
    for (double c : e.fitCurvature) mix(h, c);
    mix(h, e.projected);
  }
  for (const auto& c : s.constraints()) {
    mix(h, std::size_t(c.id)); mix(h, std::size_t(c.type)); mix(h, c.name);
    for (auto o : c.operands) mix(h, std::size_t(o));
    for (int p : c.operandPart) mix(h, std::size_t(p));
    mix(h, c.value); mix(h, std::size_t(c.driving)); mix(h, std::size_t(c.alignment));
    mix(h, std::size_t(c.halfSpace)); mix(h, c.expression);
  }
  return h;
}

std::size_t featureSignature(const Feature& f) {
  std::size_t h = 0x2f0b6a31;
  // A part or a fit changes nothing any step is built from: whatever is
  // edited on one -- its value, its limits, on or off -- nothing is rebuilt.
  if (f.kind == FeatureKind::Part || f.kind == FeatureKind::Fit) {
    mix(h, std::size_t(f.id)); mix(h, std::size_t(f.kind));
    return h;
  }
  mix(h, std::size_t(f.id)); mix(h, std::size_t(f.kind)); mix(h, std::size_t(f.suppressed)); mix(h, f.name);
  for (const auto& q : f.params) {
    mix(h, q.name); mix(h, q.expression); mix(h, std::size_t(q.isAngle)); mix(h, std::size_t(q.plain));
    // A size written as an expression is whatever the names say when it is
    // reached; its number is an output, not an input.
    if (q.expression.empty()) mix(h, q.value);
  }
  for (const auto& [k, v] : f.props) { mix(h, k); mix(h, v); }
  for (const auto& k : f.refs) mix(h, k);
  mix(h, std::size_t(f.profileOf));
  for (FeatureId p : f.profiles) mix(h, std::size_t(p));
  mix(h, f.axisOrigin.XYZ()); mix(h, f.axisDir.XYZ());
  mix(h, f.planeOrigin.XYZ()); mix(h, f.planeNormal.XYZ()); mix(h, f.planeXDir.XYZ());
  mix(h, f.planeFace); mix(h, std::size_t(f.hasPlaneFace));
  if (f.sketch) mix(h, sketchSignature(*f.sketch));
  return h;
}

bool envOn(const char* name) { const char* v = std::getenv(name); return v && *v && *v != '0'; }

}  // namespace

// ------------------------------------------------- a rebuild as it runs

void Document::watchBuild(std::function<void(const BuildEvent&)> each) { gBuildWatch = std::move(each); }
void Document::setBuildRunner(BuildRunner runner, double slowMs) {
  gBuildRunner = std::move(runner);
  gBuildSlowMs = slowMs;
}
bool Document::building() { return gBuilding.load(); }
void Document::setSlowStepForTests(int ms) { gSlowStepMs.store(std::max(0, ms)); }

double Document::stepBuildMs(FeatureId id) const {
  const auto it = myStepMs.find(id);
  return it == myStepMs.end() ? -1.0 : it->second;
}

// Whether the steps from `from` up to `upTo` are worth handing to the runner:
// going to another thread and back costs something, and a preview is rebuilt
// many times a second.
bool Document::wantsRunner(std::size_t from, std::size_t upTo) const {
  if (!gBuildRunner) return false;
  if (gBuildSlowMs <= 0) return true;
  const double slowed = slowStepMs();
  double expected = 0;
  int unknown = 0;
  for (std::size_t i = from; i < upTo && i < myFeatures.size(); ++i) {
    const Feature& f = myFeatures[i];
    if (f.suppressed) continue;
    expected += slowed;
    if (const auto it = myStepMs.find(f.id); it != myStepMs.end()) expected += it->second;
    else switch (f.kind) {
      // Never built here, and of a kind that is slow more often than not.
      case FeatureKind::Thread: case FeatureKind::Emboss: case FeatureKind::Pattern:
      case FeatureKind::LinearPattern: case FeatureKind::CircularPattern:
      case FeatureKind::Import: case FeatureKind::Mesh: case FeatureKind::Form:
      case FeatureKind::Coil: case FeatureKind::Sweep: case FeatureKind::Loft:
        return true;
      default: ++unknown; break;
    }
    if (expected >= gBuildSlowMs) return true;
  }
  // A design just opened: nothing is known of any step, and there are many.
  return unknown > 8;
}

// One step being built. It says so as it starts and as it ends -- however the
// step is left -- and keeps how long it took.
struct BuildStep {
  Document& doc;
  Document::BuildEvent ev;
  std::chrono::steady_clock::time_point began = std::chrono::steady_clock::now();
  BuildStep(Document& d, std::size_t index, std::size_t upTo, FeatureId id, bool viaRunner) : doc(d) {
    ev.kind = Document::BuildEvent::StepBegin;
    ev.doc = &d; ev.index = index; ev.upTo = upTo; ev.id = id; ev.viaRunner = viaRunner;
    tellBuild(ev);
  }
  ~BuildStep() {
    doc.myStepMs[ev.id] = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began).count();
    ev.kind = Document::BuildEvent::StepEnd;
    tellBuild(ev);
  }
};

RecomputeReport Document::recompute(bool rebaseline) {
  if (refusedWhileBuilding("recompute")) {
    RecomputeReport busy;
    busy.ok = false;
    busy.error = "Building";
    return busy;
  }
  // From here to the end, and however it ends: a rebuild is running.
  struct Running { Running() { gBuilding.store(true); } ~Running() { gBuilding.store(false); } } running;
  static const bool check = envOn("FACECAD_CHECK_BUILD_CACHE");
  static bool checking = false;
  if (!check || checking) return recomputeFrom(rebaseline);
  // Both ways, and say so when they differ: the cached way first, then from
  // the first step with nothing kept. The second is what is used.
  checking = true;
  const RecomputeReport quick = recomputeFrom(rebaseline);
  const std::size_t from = myRebuiltFrom;
  const Body got = myBody;
  myCache = BuildCache();
  const RecomputeReport full = recomputeFrom(rebaseline);
  checking = false;
  if (from > 0) {
    auto volume = [](const Body& b) { return b.isNull() ? 0.0 : measuredVolume(b.shape()).Mass(); };
    const double a = volume(got), b = volume(myBody);
    if (quick.ok != full.ok || got.faceCount() != myBody.faceCount() || std::fabs(a - b) > 1e-6 * std::max(1.0, std::fabs(b)))
      std::fprintf(stderr, "BUILD CACHE MISMATCH from step %zu of %zu: ok %d/%d, faces %zu/%zu, volume %.6f/%.6f\n",
                   from, myFeatures.size(), int(quick.ok), int(full.ok), got.faceCount(), myBody.faceCount(), a, b);
  }
  return full;
}

RecomputeReport Document::recomputeFrom(bool rebaseline) {
  RecomputeReport rep;
  ++myRevision;
  const std::size_t upTo = myMarker ? myMarker : myFeatures.size();

  // The design's unit: what a bare number in an expression means.
  sketch::setLengthUnit(unitScale(units()));

  // Names first: everything downstream may be written in terms of them.
  std::map<std::string, double> vars;
  if (const std::string err = evaluateUserParameters(vars); !err.empty()) {
    rep.ok = false; rep.error = err;
    return rep;
  }

  // A standalone solid is a body of its own unless a boolean further down the
  // timeline consumes it. Knowing which, up front, is what lets "New Body" put
  // a second solid beside the first instead of hiding it in the tool pool.
  auto consumedLater = [&](std::size_t at, FeatureId id) {
    for (std::size_t j = at + 1; j < upTo; ++j) {
      const Feature& g = myFeatures[j];
      if (g.suppressed) continue;
      if ((g.kind == FeatureKind::Cut || g.kind == FeatureKind::Fuse ||
           g.kind == FeatureKind::Intersect) &&
          static_cast<FeatureId>(g.p("tool")) == id)
        return true;
    }
    return false;
  };

  Body cur;
  // The body around every feature, so a pattern of features can take what
  // each one added and removed. (Kept from one rebuild to the next, with the
  // rest of what the cache keeps.)
  std::map<FeatureId, Body>& stateBefore = myCache.stateBefore;
  std::map<FeatureId, Body>& stateAfter = myCache.stateAfter;
  // Bodies produced by standalone primitives, so a later boolean can name
  // its tool by feature id rather than by position in the list.
  std::vector<std::pair<FeatureId, Body>> pool;
  // The names sketches have published their dimensions under so far. Every
  // sketch's own number is spoken for from the start.
  std::set<std::string> sketchNames;
  for (const auto& sf : myFeatures)
    if (sf.kind == FeatureKind::Sketch) sketchNames.insert("Sketch" + std::to_string(sf.id));

  // Where to start: the first step that is not, with every step before it,
  // what it was when the state kept for that point was worked out.
  static const bool cacheOff = envOn("FACECAD_NO_BUILD_CACHE");
  std::vector<std::size_t> sigs(upTo);
  for (std::size_t i = 0; i < upTo; ++i) {
    sigs[i] = featureSignature(myFeatures[i]);
    mix(sigs[i], std::size_t(consumedLater(i, myFeatures[i].id)));
  }
  std::size_t global = 0x6c8e9cf5;
  mix(global, unitScale(units()));
  for (const auto& [name, value] : vars) { mix(global, name); mix(global, value); }
  for (const auto& name : myAngleVars) mix(global, name);
  std::size_t start = 0;
  if (!cacheOff && myCache.global == global && !myCache.before.empty()) {
    const std::size_t most = std::min({upTo, myCache.before.size() - 1, myCache.sig.size()});
    while (start < most && myCache.sig[start] == sigs[start]) ++start;
  }
  myCache.global = global;
  if (start > 0) {
    const StepState& kept = myCache.before[start];
    cur = kept.cur;
    pool = kept.pool;
    vars = kept.vars;
    // (With the names every sketch there is now has by right, some of which
    // may be newer than what was kept.)
    sketchNames.insert(kept.sketchNames.begin(), kept.sketchNames.end());
    myAngleVars = kept.angleVars;
  }
  myCache.sig.resize(start);
  myCache.before.resize(start);
  {
    // What is kept of each step's before-and-after belongs to the steps that
    // are not built again.
    std::set<FeatureId> keep;
    for (std::size_t i = 0; i < start; ++i) keep.insert(myFeatures[i].id);
    for (auto* m : {&stateBefore, &stateAfter})
      for (auto it = m->begin(); it != m->end();) it = keep.count(it->first) ? std::next(it) : m->erase(it);
    for (std::size_t i = 0; i < start; ++i) myFeatures[i].error.clear();
  }
  myRebuiltFrom = start;
  rep.rebuiltFrom = start;

  // The steps themselves, and everything after them: the part of a rebuild
  // that takes time. It is one job, so that it can be handed to a runner
  // (setBuildRunner) when it is expected to be slow, and is otherwise run
  // right here. Nothing in it touches anything but this document and the
  // kernel.
  const bool viaRunner = wantsRunner(start, upTo);
  const auto steps = [&]() -> RecomputeReport {
  for (std::size_t i = start; i < upTo; ++i) {
    // Said as it starts and as it ends, and timed.
    BuildStep building(*this, i, upTo, myFeatures[i].id, viaRunner);
    // The state this step starts from, and what it is made from: kept, so the
    // next rebuild can start here if nothing up to here has changed.
    myCache.before.push_back(StepState{cur, pool, vars, sketchNames, myAngleVars});
    myCache.sig.push_back(sigs[i]);
    Feature& f = myFeatures[i];
    f.error.clear();
    f.lastResolve = Confidence::Exact;
    if (f.suppressed) continue;

    // Parameters written as expressions take their value from the names as
    // they stand at this point in the timeline.
    for (auto& q : f.params) {
      if (q.expression.empty()) continue;
      double v = 0; std::string err;
      if (!sketch::evalExpression(q.expression, vars, v, &err, !q.isAngle && !q.plain && !bareNumber(q.name), &myAngleVars)) {
        f.error = q.name + " = " + q.expression + ": " + err;
        break;
      }
      q.value = q.isAngle ? v * M_PI / 180.0 : v;
    }
    // Nothing is built from a value that is not a number: the kernel takes a
    // NaN or an infinity without complaint and hands back a body that fails
    // every check, or grinds until it is stopped -- and the design could no
    // longer be saved.
    if (f.error.empty()) {
      for (const auto& q : f.params)
        if (!std::isfinite(q.value)) { f.error = "'" + q.name + "' is not a number"; break; }
      auto finite = [](const gp_XYZ& p) { return std::isfinite(p.X()) && std::isfinite(p.Y()) && std::isfinite(p.Z()); };
      if (f.error.empty() && !(finite(f.axisOrigin.XYZ()) && finite(f.axisDir.XYZ()) && finite(f.planeOrigin.XYZ()) &&
                               finite(f.planeNormal.XYZ()) && finite(f.planeXDir.XYZ())))
        f.error = "its position is not a number";
    }
    // A feature made from sketches is made from them as they are at THIS
    // rebuild, so they have to have been rebuilt already: before it in the
    // timeline, and not suppressed. (A file edited by hand, or one from
    // before reordering checked this, can have it otherwise; built anyway,
    // it used the sketch as the previous rebuild had left it.)
    {
      std::vector<FeatureId> sketches;
      if (f.profileOf) sketches.push_back(f.profileOf);
      for (FeatureId p : f.profiles) sketches.push_back(p);
      for (FeatureId sid : sketches) {
        const std::size_t at = indexOf(sid);
        if (at >= myFeatures.size() || myFeatures[at].kind != FeatureKind::Sketch) continue;
        if (at >= i) { f.error = "its sketch, " + myFeatures[at].name + ", comes after it in the timeline"; break; }
        if (myFeatures[at].suppressed) { f.error = "its sketch, " + myFeatures[at].name + ", is suppressed"; break; }
      }
    }
    if (!f.error.empty()) {
      rep.ok = false; rep.error = f.error; rep.failedAt = f.id;
      return rep;
    }
    const std::size_t poolBefore = pool.size();
    const bool hadBody = !cur.isNull();
    const Body curBefore = cur;
    // The mesh bodies stand beside the exact shape, and no kernel operation
    // carries them into what it makes: held here through the step -- only a
    // mesh step, or one that removes bodies, changes them -- and put back on
    // the body at its end.
    MeshParts meshes = cur.meshes();
    // What is said when a step for exact bodies is aimed at one of them.
    static const char* const kNotForMesh = "Not for a mesh body";
    // Whatever names its bodies in a list (a move, a combine, a pattern, a
    // surface edit) is refused here, before the kernel is handed a body it
    // cannot find. Removing a body, and putting one in a part, are not
    // modelling: those take a mesh like any other.
    if (!meshes.empty() && f.kind != FeatureKind::Mesh && f.kind != FeatureKind::RemoveBody &&
        f.kind != FeatureKind::Part && f.kind != FeatureKind::Fit)
      for (const char* prop : {"bodies", "tools", "target", "features"})
        if (const auto it = f.props.find(prop); it != f.props.end())
          for (FeatureId id : idList(it->second))
            if (meshes.count(id)) f.error = kNotForMesh;
    // A feature aimed at some bodies sees only those; the rest go round it.
    Body untouched;
    bool targeted = false;
    if (auto it = f.props.find("bodies"); it != f.props.end() && !it->second.empty() &&
        (f.kind == FeatureKind::Move || f.kind == FeatureKind::Scale || f.kind == FeatureKind::Mirror ||
         f.kind == FeatureKind::LinearPattern || f.kind == FeatureKind::CircularPattern ||
         f.kind == FeatureKind::Thicken)) {
      const auto ids = idList(it->second);
      std::vector<TopoDS_Shape> in, out;
      for (const auto& [bid, shape] : bodyParts(cur))
        (std::find(ids.begin(), ids.end(), bid) != ids.end() ? in : out).push_back(shape);
      const bool aMesh = std::any_of(ids.begin(), ids.end(), [&](FeatureId id) { return meshes.count(id) != 0; });
      if (aMesh) { f.error = kNotForMesh; }
      else if (in.empty()) { f.error = "the bodies it acts on are gone"; }
      else {
        targeted = true;
        untouched = subsetOf(cur, out);
        cur = subsetOf(cur, in);
      }
    }

    // A local operation (offset, shell) needs the one solid the face is on:
    // with several bodies it runs on that body and the rest are put back.
    auto onBodyOf = [&](const ElementKey& k, const std::function<Body(const Body&)>& op) -> Body {
      int solids = 0;
      for (TopExp_Explorer x(cur.shape(), TopAbs_SOLID); x.More(); x.Next()) ++solids;
      const Resolved rk = cur.resolve(k);
      if (solids < 2 || rk.shapes.empty()) return op(cur);
      std::vector<TopoDS_Shape> mine, others;
      for (TopExp_Explorer x(cur.shape(), TopAbs_SOLID); x.More(); x.Next()) {
        bool has = false;
        for (TopExp_Explorer fx(x.Current(), TopAbs_FACE); fx.More() && !has; fx.Next()) has = fx.Current().IsSame(rk.one());
        (has ? mine : others).push_back(x.Current());
      }
      if (mine.empty()) return op(cur);
      for (TopExp_Explorer x(cur.shape(), TopAbs_SHELL, TopAbs_SOLID); x.More(); x.Next()) others.push_back(x.Current());
      for (TopExp_Explorer x(cur.shape(), TopAbs_FACE, TopAbs_SHELL); x.More(); x.Next()) others.push_back(x.Current());
      const Body done = op(subsetOf(cur, mine));
      if (done.isNull()) return Body();
      return others.empty() ? done : together(subsetOf(cur, others), done);
    };

    // What this feature stands on, as the body is at its place in the
    // timeline.
    f.uses.clear();
    {
      auto add = [&](FeatureId id) {
        if (id && id != f.id && std::find(f.uses.begin(), f.uses.end(), id) == f.uses.end()) f.uses.push_back(id);
      };
      std::vector<ElementKey> keys = f.refs;
      if (f.hasPlaneFace) keys.push_back(f.planeFace);
      TopTools_IndexedDataMapOfShapeListOfShape around;
      bool mapped = false;
      for (const auto& k : keys) {
        // A sketch, a profile, a plane, a whole body: named outright.
        if (k.kind == Kind::Face || k.prov != Provenance::Derived || cur.isNull()) { add(k.feature); continue; }
        const Resolved r = cur.resolve(k);
        if (r.shapes.empty()) { add(k.feature); continue; }
        if (!mapped) {
          TopExp::MapShapesAndAncestors(cur.shape(), TopAbs_EDGE, TopAbs_FACE, around);
          TopExp::MapShapesAndAncestors(cur.shape(), TopAbs_VERTEX, TopAbs_FACE, around);
          mapped = true;
        }
        for (const auto& cell : r.shapes) {
          if (!around.Contains(cell)) continue;
          for (TopTools_ListOfShape::Iterator it(around.FindFromKey(cell)); it.More(); it.Next()) {
            ElementKey fk;
            if (cur.keyOf(it.Value(), fk)) add(fk.feature);
          }
        }
      }
    }

    try {
    // A crash inside OCCT (it has a few, on awkward geometry) becomes an
    // exception here rather than taking the application down: the feature
    // reports it and the edit is rolled back.
    OCC_CATCH_SIGNALS
    gWatchdog.arm();
    // For tests: a step that takes a known, long time.
    if (const int slow = slowStepMs(); slow > 0) std::this_thread::sleep_for(std::chrono::milliseconds(slow));
    if (f.error.empty()) switch (f.kind) {
      case FeatureKind::Box: {
        // Placed on a plane: its own up and X (axis / plane X); Z and X by default.
        Body b = makeBox(f.id, f.p("dx"), f.p("dy"), f.p("dz"),
                         gp_Pnt(f.p("x"), f.p("y"), f.p("z")), f.axisDir, f.planeXDir);
        if (b.isNull()) { f.error = "box failed"; break; }
        pool.emplace_back(f.id, b);
        if (cur.isNull()) cur = b;
        break;
      }
      case FeatureKind::Cylinder: {
        // The axis comes from the FEATURE, not from a hardcoded +Z. A hole
        // drilled into a side face needs a cylinder along that face's normal,
        // and makeCylinder has always taken an axis -- only the call site was
        // pinning it upright.
        Body b = makeCylinder(f.id,
                    gp_Ax2(gp_Pnt(f.p("x"),f.p("y"),f.p("z")), f.axisDir),
                    f.p("r"), f.p("h"));
        if (b.isNull()) { f.error = "cylinder failed"; break; }
        pool.emplace_back(f.id, b);
        break;
      }
      case FeatureKind::Cut:
      case FeatureKind::Fuse: {
        const FeatureId toolId = static_cast<FeatureId>(f.p("tool"));
        const Body* tool = nullptr;
        for (auto& pr : pool) if (pr.first == toolId) tool = &pr.second;
        if (!tool) { f.error = "tool feature not built"; break; }
        // Joining onto nothing is just the tool: a first primitive set to Join.
        if (cur.isNull() && f.kind == FeatureKind::Fuse) { cur = *tool; break; }
        if (cur.isNull()) { f.error = "there is nothing to cut"; break; }
        Body r = (f.kind == FeatureKind::Cut) ? cut(f.id, cur, *tool)
                                              : fuse(f.id, cur, *tool);
        if (r.isNull()) {
          f.error = f.kind == FeatureKind::Cut ? "that cut leaves nothing of the body, or could not be made"
                                               : "the two could not be joined";
          break;
        }
        cur = r;
        break;
      }
      case FeatureKind::Fillet: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        Body r = filletEdges(f.id, cur, f.p("r"), anyEdge);
        if (r.isNull()) { f.error = "fillet failed"; break; }
        cur = r;
        break;
      }
      case FeatureKind::Sketch: {
        // Solving a sketch is part of recompute: a pad downstream must see
        // the geometry the current dimensions imply, not the last pose the
        // user happened to leave it in.
        if (!f.sketch) { f.error = "sketch missing"; break; }
        if (f.hasPlaneFace) {
          // Against the body as it is HERE in the timeline, and the result is
          // written back so everything that asks where this sketch is gets the
          // same answer.
          Resolved pr = cur.resolve(f.planeFace);
          f.lastResolve = pr.conf;
          if (pr.conf != Confidence::Lost && !pr.shapes.empty() &&
              pr.one().ShapeType() == TopAbs_FACE) {
            if (pr.conf == Confidence::Ambiguous) {
              rep.ambiguousRefs++;
              if (pr.shapes.size() > 1) { f.error = severalPieces("the face this sketch is on", pr.shapes.size()); break; }
            }
            gp_Pln pl;
            if (!planeOfFace(pr.one(), pl)) { f.error = "the face this sketch is on is no longer flat"; break; }
            // The plane's own frame -- or, in a design from before that was
            // how it was done, the one the face's surface happens to have,
            // which is the one its curves were drawn in.
            if (auto fr = f.props.find("frame"); fr != f.props.end() && fr->second == "plane")
              pl = gp_Pln(steadyFrame(pl.Axis().Direction(), pl.Location()));
            f.planeOrigin = pl.Location();
            f.planeNormal = pl.Axis().Direction();
            f.planeXDir   = pl.Position().XDirection();
          } else {
            // The face is gone. The sketch stays where it last was and says
            // so, rather than taking the whole edit down with it.
            rep.lostRefs++;
          }
        }
        // Projected curves go where their edges now project: the model as it
        // is HERE in the timeline. A lost edge leaves its curve where it was.
        if (!cur.isNull()) {
          const gp_Ax3 ax(f.planeOrigin, f.planeNormal, f.planeXDir);
          std::map<std::uint64_t, std::vector<SeenCurve>> outlinesOf;
          for (const auto& e : f.sketch->entities()) {
            if (e.projected.empty()) continue;
            const auto keys = decodeKeys(e.projected);
            if (keys.empty()) continue;
            const Resolved pr = cur.resolve(keys.front());
            // What it follows: an edge of the model, or -- marked ";o<name>"
            // after the key -- the outline of that name of a round face.
            const std::size_t mark = e.projected.rfind(";o");
            const std::string outline = mark == std::string::npos ? std::string() : e.projected.substr(mark + 2);
            const TopAbs_ShapeEnum want = outline.empty() ? TopAbs_EDGE : TopAbs_FACE;
            if (pr.conf == Confidence::Lost || pr.shapes.empty() || pr.one().ShapeType() != want) {
              // Said, not swallowed: the sketch shows that a curve of it has
              // stopped following the model.
              rep.lostRefs++;
              f.lastResolve = Confidence::Lost;
              continue;
            }
            if (pr.conf == Confidence::Ambiguous) { rep.ambiguousRefs++; if (f.lastResolve == Confidence::Exact) f.lastResolve = Confidence::Ambiguous; }
            // As it is seen from the sketch's plane NOW (SketchProject): the
            // same reading that brought it in, so a circle that came in as
            // the line it looks like edge-on stays that line, as long as the
            // circle is now wide. One that has changed its kind -- the plane
            // or the model turned, and the line is an ellipse -- is left
            // where it was, and said to be lost.
            SeenCurve seen;
            bool got = false;
            if (outline.empty()) got = seenEdge(TopoDS::Edge(pr.one()), ax, seen);
            else {
              // (A face's outlines are worked out once for all the curves
              // that follow them, not once for each.) By NAME: when the face
              // no longer has an outline of this name -- a hole now cuts its
              // side in two -- the curve is lost, not moved to another.
              const std::uint64_t which = keys.front().hash();
              auto it = outlinesOf.find(which);
              if (it == outlinesOf.end()) it = outlinesOf.emplace(which, seenOutlines(TopoDS::Face(pr.one()), ax)).first;
              for (const SeenCurve& o : it->second)
                if (o.outline == outline) { seen = o; got = true; break; }
            }
            using SK = SeenCurve::Kind;
            if (got && e.type == sketch::GeomType::Line && seen.kind == SK::Line)
              f.sketch->placeLine(e.id, seen.x1, seen.y1, seen.x2, seen.y2);
            else if (got && e.type == sketch::GeomType::Circle && seen.kind == SK::Circle)
              f.sketch->placeCircle(e.id, seen.x1, seen.y1, seen.r);
            else if (got && e.type == sketch::GeomType::Arc && seen.kind == SK::Arc)
              f.sketch->placeArc(e.id, seen.x1, seen.y1, seen.r, seen.a0, seen.a1);
            else {
              rep.lostRefs++;
              f.lastResolve = Confidence::Lost;
            }
          }
        }
        f.sketch->setVariables(vars, myAngleVars);
        auto d = f.sketch->solve();
        if (!d.expressionError.empty()) f.error = "sketch: " + d.expressionError;
        else if (d.status == sketch::SolveStatus::Failed) f.error = "sketch does not solve";
        else if (d.status == sketch::SolveStatus::Conflicting) f.error = "sketch has conflicting constraints";
        if (f.error.empty()) {
          // Its dimensions, for later features to use, under two names: by
          // the sketch's own number ("Sketch3_d1"), which nothing changes,
          // and by what the sketch is called -- unless an earlier sketch is
          // called that already, in which case the name stays the earlier
          // one's. A sketch can be renamed without breaking what refers to
          // it, and a second sketch given the same name does not quietly
          // take over what those expressions mean.
          const std::string fixed = "Sketch" + std::to_string(f.id), shown = sketchPrefix(f.name);
          const bool own = shown != fixed && sketchNames.insert(shown).second;
          for (const auto& c : f.sketch->constraints()) {
            if (!c.isDimension() || c.name.empty()) continue;
            for (const std::string& prefix : {fixed, own ? shown : fixed}) {
              vars[prefix + "_" + c.name] = sketch::Sketch::toUser(c);
              if (c.type == sketch::ConstraintType::Angle) myAngleVars.insert(prefix + "_" + c.name);
            }
          }
        }
        break;
      }
      case FeatureKind::Pad: {
        std::vector<Profile> profs;
        gp_Dir dir(0, 0, 1);
        if (f.profileOf == 0 && !f.refs.empty()) {
          // Extruding FACES of the body: each picked face is a profile of its
          // own, swept along its outward normal.
          if (cur.isNull()) { f.error = "there is no body to take a face from"; break; }
          bool first = true;
          // (The last refs are what its ends go to, not faces to extrude:
          // one for props "to", one for "to2".)
          const std::size_t nFaces = f.refs.size() - std::min<std::size_t>(f.refs.size() - 1, f.props.count("to") + f.props.count("to2"));
          for (std::size_t r = 0; r < nFaces; ++r) {
            Resolved rr = cur.resolve(f.refs[r]);
            if (rr.conf > f.lastResolve) f.lastResolve = rr.conf;
            if (rr.conf == Confidence::Lost || rr.shapes.empty() ||
                rr.one().ShapeType() != TopAbs_FACE) {
              f.error = "a face this extrude was made from is gone"; rep.lostRefs++; break;
            }
            if (rr.conf == Confidence::Ambiguous) rep.ambiguousRefs++;
            const TopoDS_Face face = TopoDS::Face(rr.one());
            gp_Pln flat;
            if (!flatPlane(face, flat)) { f.error = "only a flat face can be extruded"; break; }
            gp_Dir n = flat.Axis().Direction();
            if (face.Orientation() == TopAbs_REVERSED) n.Reverse();
            if (first) { dir = n; first = false; }
            Profile pr = profileOfFace(cur, face);
            if (!pr.ok()) { f.error = "that face cannot be made into a profile"; break; }
            profs.push_back(std::move(pr));
          }
          if (!f.error.empty()) break;
        } else {
          Feature* sf = feature(f.profileOf);
          if (!sf || !sf->sketch) { f.error = "pad has no sketch"; break; }
          profs = profilesOf(*sf->sketch, sketchPlane(sf->id));
          if (profs.empty()) { f.error = "sketch has no closed profile"; break; }
          dir = sketchPlane(sf->id).Axis().Direction();
        }
        const int op = int(f.p("op"));

        // Extent, in Fusion's terms: 0 distance, 1 symmetric, 2 two sides,
        // 3 all (through everything both ways).
        const int extent = int(f.p("extent", 0));
        double up = f.p("h");
        double down = f.p("h2", 0);
        // Symmetric: h is the whole length, or (half != 0) each side's.
        if (extent == 1) { up = down = f.p("half") != 0.0 ? f.p("h") : f.p("h") / 2; }
        else if (extent == 4) {
          // To Object: as far as a face of the model, measured along the
          // extrusion from the first profile's middle each rebuild -- so the
          // extrude follows the face when it moves.
          if (f.refs.empty() || !f.props.count("to")) { f.error = "to-object has no target"; break; }
          Resolved tr = cur.isNull() ? Resolved() : cur.resolve(f.refs.back());
          if (tr.conf == Confidence::Lost || tr.shapes.empty()) { f.error = "the face it extrudes to is gone"; rep.lostRefs++; break; }
          gp_Pnt from;
          {
            GProp_GProps g;
            BRepGProp::SurfaceProperties(BRepBuilderAPI_MakeFace(profs.front().wire, Standard_True).Face(), g);
            from = g.CentreOfMass();
          }
          double best = 1e300;
          try {
            BRepIntCurveSurface_Inter hit;
            for (hit.Init(tr.one(), gp_Lin(from, dir), 1e-7); hit.More(); hit.Next())
              if (std::fabs(hit.W()) < std::fabs(best) && std::fabs(hit.W()) > 1e-9) best = hit.W();
          } catch (const Standard_Failure&) {}
          if (best > 1e299) {
            GProp_GProps g;
            BRepGProp::SurfaceProperties(tr.one(), g);
            best = gp_Vec(from, g.CentreOfMass()).Dot(gp_Vec(dir));
          }
          if (std::fabs(best) < 1e-9) { f.error = "the target is on the sketch plane"; break; }
          up = best;
          down = 0;
        }
        else if (extent == 3) {
          // Through all: long enough to clear the body in both directions,
          // measured from the body rather than guessed at.
          // Each way as far as the body goes that way from the profile, and a
          // little past: twice the size of the whole part both ways, as it
          // was, a taper of a few degrees had closed the profile up long
          // before the end and nothing could be made at all.
          double above = 1000.0, below = 1000.0;
          if (!cur.isNull() && !profs.empty()) {
            Bnd_Box bb;
            BRepBndLib::Add(cur.shape(), bb);
            TopExp_Explorer corner(profs.front().wire, TopAbs_VERTEX);
            if (!bb.IsVoid() && corner.More()) {
              const gp_Pnt from = BRep_Tool::Pnt(TopoDS::Vertex(corner.Current()));
              Standard_Real xm, ym, zm, xM, yM, zM;
              bb.Get(xm, ym, zm, xM, yM, zM);
              above = below = 0;
              for (double x : {xm, xM}) for (double y : {ym, yM}) for (double z : {zm, zM}) {
                const double t = gp_Vec(from, gp_Pnt(x, y, z)).Dot(gp_Vec(dir));
                above = std::max(above, t);
                below = std::max(below, -t);
              }
              const double past = 0.05 * std::max({xM - xm, yM - ym, zM - zm, 1.0}) + 1.0;
              above += past;
              below += past;
            }
          }
          up = above;
          down = below;
        }

        // The two ends given one by one (props "end1" and "end2": the Extrude
        // command's End 1 and End 2), for what the extents above have no word
        // for. Each is "dist" (h, h2), "to" -- as far as a face or a point of
        // the model, measured along the extrusion at every rebuild, and off1 /
        // off2 further -- or "all": through everything, that way only. End 2
        // is also "none", or "same": as far as End 1 goes, the other way. What
        // they go to are the last refs (props "to", "to2"), End 1's first.
        if (const auto e1 = f.props.find("end1"); e1 != f.props.end()) {
          const std::string k1 = e1->second;
          const auto e2 = f.props.find("end2");
          const std::string k2 = e2 == f.props.end() ? std::string("none") : e2->second;
          if (profs.empty()) { f.error = "there is no profile to extrude"; break; }
          gp_Pnt from;
          {
            GProp_GProps g;
            BRepGProp::SurfaceProperties(BRepBuilderAPI_MakeFace(profs.front().wire, Standard_True).Face(), g);
            from = g.CentreOfMass();
          }
          // How far along the extrusion the target is (`back` from the last ref).
          auto reach = [&](std::size_t back, double& out) {
            if (f.refs.size() <= back) { f.error = "to-object has no target"; return false; }
            Resolved tr = cur.isNull() ? Resolved() : cur.resolve(f.refs[f.refs.size() - 1 - back]);
            if (tr.conf == Confidence::Lost || tr.shapes.empty()) { f.error = "what it extrudes to is gone"; rep.lostRefs++; return false; }
            if (tr.one().ShapeType() == TopAbs_VERTEX) {
              out = gp_Vec(from, BRep_Tool::Pnt(TopoDS::Vertex(tr.one()))).Dot(gp_Vec(dir));
              return true;
            }
            double best = 1e300;
            try {
              BRepIntCurveSurface_Inter hit;
              for (hit.Init(tr.one(), gp_Lin(from, dir), 1e-7); hit.More(); hit.Next())
                if (std::fabs(hit.W()) < std::fabs(best) && std::fabs(hit.W()) > 1e-9) best = hit.W();
            } catch (const Standard_Failure&) {}
            if (best > 1e299) {
              GProp_GProps g;
              BRepGProp::SurfaceProperties(tr.one(), g);
              best = gp_Vec(from, g.CentreOfMass()).Dot(gp_Vec(dir));
            }
            out = best;
            return true;
          };
          // Clear of the body one way: as far as it goes that way, and a little past.
          auto beyond = [&](bool behind) {
            Bnd_Box bb;
            if (!cur.isNull()) BRepBndLib::Add(cur.shape(), bb);
            if (bb.IsVoid()) return 1000.0;
            Standard_Real xm, ym, zm, xM, yM, zM;
            bb.Get(xm, ym, zm, xM, yM, zM);
            double far = 0;
            for (double x : {xm, xM}) for (double y : {ym, yM}) for (double z : {zm, zM})
              far = std::max(far, gp_Vec(from, gp_Pnt(x, y, z)).Dot(gp_Vec(dir)) * (behind ? -1.0 : 1.0));
            return far + 0.05 * std::max({xM - xm, yM - ym, zM - zm, 1.0}) + 1.0;
          };
          // An offset is further the way the end already goes.
          auto further = [](double r, double off) { return r < 0 ? r - off : r + off; };
          bool reached = true;
          double r = 0;
          up = f.p("h");
          down = 0;
          if (k1 == "to") { reached = reach(k2 == "to" ? 1 : 0, r); up = further(r, f.p("off1")); }
          else if (k1 == "all") up = beyond(false);
          if (reached) {
            if (k2 == "same") down = up;
            else if (k2 == "dist") down = f.p("h2");
            else if (k2 == "all") down = beyond(true);
            else if (k2 == "to") { reached = reach(0, r); down = further(-r, f.p("off2")); }
          }
          if (!reached) break;
        }

        // ALL profiles, not just one. A sketch with two closed loops is two
        // profiles, and extruding only the first silently drops the user's
        // work -- the `profile` parameter selects one only when it is set to a
        // valid index by an explicit choice.
        if (f.profileOf != 0 && !followProfiles(f, profs, feature(f.profileOf)->sketch.get())) { f.error = "a profile this was made from is no longer in the sketch"; rep.lostRefs++; break; }
        const int only = int(f.p("profile", -1));
        // The profiles the user actually picked, when they picked some: a
        // sketch with a plate and four holes in it is five profiles, and
        // "extrude this one" has to be sayable.
        std::vector<int> chosen;
        if (auto it = f.props.find("profiles"); it != f.props.end()) {
          std::size_t at = 0;
          const std::string& list = it->second;
          while (at < list.size()) {
            const std::size_t comma = list.find(',', at);
            const std::string tok = list.substr(at, comma == std::string::npos ? std::string::npos : comma - at);
            if (!tok.empty()) chosen.push_back(std::atoi(tok.c_str()));
            if (comma == std::string::npos) break;
            at = comma + 1;
          }
        }
        // The letters: each one picked, and all of every text picked whole.
        if (!withWholeTexts(f, profs, chosen)) { f.error = "the text this was made from is no longer in the sketch"; rep.lostRefs++; break; }
        PadOptions po;
        po.startOffset = gp_Vec(dir) * f.p("start");
        po.thin = f.p("thin") != 0.0 ? f.p("thinT", 1) : 0.0;
        po.thinSide = int(f.p("thinSide"));
        po.taper = f.p("taper");
        // The regions it is made from.
        std::vector<int> build;
        for (int i = 0; i < int(profs.size()); ++i) {
          if (!chosen.empty()) {
            if (std::find(chosen.begin(), chosen.end(), i) == chosen.end()) continue;
          } else if (only >= 0) {
            if (i != only) continue;
          } else if (profs[std::size_t(i)].depth % 2 != 0) {
            // Nothing picked: the material regions -- not the disk a hole
            // leaves, or the hole would be filled back in.
            continue;
          }
          build.push_back(i);
        }

        // A letter taken together with what it stands in -- or the middle of
        // an O with its O -- is one region with that hole filled in, not two
        // prisms set wall to wall and joined: a word on a disc was eleven
        // prisms and ten joins, each of them the slow kind (every wall of one
        // lying on a wall of the next), and took seconds. Straight sides
        // only: thin walls and leaning sides are each region's own.
        if (build.size() > 1 && po.thin == 0.0 && std::fabs(po.taper) < 1e-12) {
          auto edgesOf = [](const TopoDS_Wire& w) {
            TopTools_IndexedMapOfShape edges;
            TopExp::MapShapes(w, TopAbs_EDGE, edges);
            return std::size_t(edges.Extent());
          };
          for (bool again = true; again;) {
            again = false;
            for (std::size_t bi = 0; bi < build.size() && !again; ++bi) {
              const Profile& in = profs[std::size_t(build[bi])];
              if (!in.inner.empty()) continue;         // its own holes are not all filled yet
              for (std::size_t ai = 0; ai < build.size() && !again; ++ai) {
                if (ai == bi) continue;
                Profile& host = profs[std::size_t(build[ai])];
                if (in.textOwner == 0 && host.textOwner == 0) continue;   // letters and their middles only
                std::size_t owner = 0;
                for (std::size_t h = 0; h < host.inner.size(); ++h) {
                  const std::size_t count = edgesOf(host.inner[h]);
                  if (!host.inner[h].IsSame(in.wire)) { owner += count; continue; }
                  host.inner.erase(host.inner.begin() + std::ptrdiff_t(h));
                  if (owner + count <= host.innerOwners.size())
                    host.innerOwners.erase(host.innerOwners.begin() + std::ptrdiff_t(owner),
                                           host.innerOwners.begin() + std::ptrdiff_t(owner + count));
                  build.erase(build.begin() + std::ptrdiff_t(bi));
                  again = true;
                  break;
                }
              }
            }
          }
        }

        // Each way from the plane. With straight sides, both ways is one
        // prism through the plane: made as two that meet there, a New Body
        // came out as two bodies stacked on each other, and the far end of
        // each had the same name. Leaning sides lean away from the plane, so
        // those are two after all.
        struct Leg { double h; gp_Dir d; gp_Vec from; bool second; };
        std::vector<Leg> legs;
        const bool goesUp = std::fabs(up) > Precision::Confusion(), goesDown = std::fabs(down) > Precision::Confusion();
        if (goesUp && goesDown && up > 0 && down > 0 && std::fabs(po.taper) < 1e-12) {
          legs.push_back({up + down, dir, gp_Vec(dir) * -down, false});
        } else {
          // A negative distance goes the other way: "-5" from a top face is 5
          // down into the part, which is how a cut is usually typed.
          if (goesUp) legs.push_back({std::fabs(up), up > 0 ? dir : dir.Reversed(), gp_Vec(), false});
          if (goesDown) legs.push_back({std::fabs(down), down > 0 ? dir.Reversed() : dir, gp_Vec(), goesUp});
        }
        if (legs.empty()) { f.error = "the extrude distance is zero"; break; }

        // The names of the faces each prism leaves. The region whose outline
        // was drawn first has the names an extrude of one region has always
        // had, so nothing built on it is disturbed when a second region
        // appears; every other has its own, made from what the region is.
        // Sharing them, the top of one boss of two had no name at all and the
        // tops of two bodies made at once answered to one.
        std::map<int, PadOptions> named;
        {
          auto firstCurve = [](const Profile& p) {
            std::uint64_t m = 0;
            for (auto o : p.edgeOwners) if (o && (!m || o < m)) m = o;
            return m;
          };
          auto whatItIs = [](const Profile& p) {
            std::uint64_t h = 0x50524F46ull;
            for (auto v : p.sides) h = hashCombine(h, v);
            if (p.sides.empty()) for (auto o : p.edgeOwners) h = hashCombine(h, o);
            return h;
          };
          std::vector<int> order = build;
          std::sort(order.begin(), order.end(), [&](int a, int b) {
            const auto ka = std::make_pair(firstCurve(profs[std::size_t(a)]), whatItIs(profs[std::size_t(a)]));
            const auto kb = std::make_pair(firstCurve(profs[std::size_t(b)]), whatItIs(profs[std::size_t(b)]));
            return ka != kb ? ka < kb : a < b;
          });
          std::vector<sketch::EntityId> swept;
          std::vector<std::uint64_t> salts;
          for (std::size_t n = 0; n < order.size(); ++n) {
            const Profile& p = profs[std::size_t(order[n])];
            PadOptions o = po;
            if (n > 0) {
              o.salt = hashCombine(0x4E414D45ull, hashCombine(firstCurve(p), whatItIs(p)));
              // Two regions the same in everything but place (see Profile::cu).
              while (std::find(salts.begin(), salts.end(), o.salt) != salts.end()) o.salt = hashCombine(o.salt, n);
              salts.push_back(o.salt);
              o.shared = swept;
            }
            named[order[n]] = o;
            swept.insert(swept.end(), p.edgeOwners.begin(), p.edgeOwners.end());
            swept.insert(swept.end(), p.innerOwners.begin(), p.innerOwners.end());
          }
        }
        auto tool = [&](int i, const Leg& leg, const gp_Dir& d, FeatureId tid) {
          PadOptions o = named[i];
          o.startOffset = po.startOffset + leg.from;
          if (leg.second) {
            o.salt = hashCombine(o.salt ? o.salt : 0x4E414D45ull, 0x4C454732ull);
            o.saltWalls = true;
          }
          return padEx(tid, profs[std::size_t(i)], leg.h, d, o);
        };

        Body r = cur;
        bool anyBuilt = false;
        if (op == 3 && !r.isNull()) {
          // Intersect: what the body shares with the whole of the extrusion.
          // Taken with each prism in turn, two regions left nothing.
          // (What it shares with each prism, put together: a prism that
          // misses the body altogether -- the leg of a through-all that goes
          // the other way -- then takes no part, where joining the prisms
          // first could fail on it.)
          Body shared;
          bool failed = false;
          for (int i : build)
            for (const auto& leg : legs) {
              Body t = tool(i, leg, leg.d, f.id * 1000 + 1);
              if (t.isNull()) continue;
              Body part = common(f.id, r, t);
              if (part.isNull()) continue;
              if (shared.isNull()) { shared = part; continue; }
              shared = fuse(f.id, shared, part);
              if (shared.isNull()) { failed = true; break; }
            }
          if (!failed && !shared.isNull()) { r = shared; anyBuilt = true; }
          else r = Body();
        } else {
          // A region or a leg that cannot be made, joined or cut is the
          // extrude failing. (It used to be passed over: the feature went
          // through with one boss or one hole of several simply not there,
          // and said nothing. A tool that merely misses is not this case --
          // a cut then hands the body back as it was, and a join sets the
          // prism beside it.)
          bool refused = false;
          for (int i : build) {
            if (refused) break;
            Body mine;                    // this region's own body, for New Body
            for (const auto& leg : legs) {
              Body step;
              // A cut goes the way it was pointed, and only that way. (One
              // that missed the part used to be turned round and made into
              // it: dragged outward from a face it then cut inward, the
              // opposite of what was on screen. A cut that removes nothing is
              // said to be that, below.)
              if (op == 0) {
                // New Body: one body of this region, whichever ways it goes.
                Body t = tool(i, leg, leg.d, f.id);
                if (t.isNull()) { refused = true; break; }
                if (!mine.isNull()) {
                  t = fuse(f.id, mine, t);
                  if (t.isNull()) { refused = true; break; }
                }
                mine = t;
                continue;
              }
              if (r.isNull()) {
                step = tool(i, leg, leg.d, f.id);
              } else {
                Body t = tool(i, leg, leg.d, f.id * 1000 + 1);
                if (!t.isNull()) step = op == 2 ? cut(f.id, r, t) : fuse(f.id, r, t);
              }
              if (step.isNull()) { refused = true; break; }
              r = step;
              anyBuilt = true;
            }
            if (!refused && !mine.isNull()) {
              // Beside what is already there, not instead of it.
              r = r.isNull() ? mine : together(r, mine);
              anyBuilt = true;
            }
          }
          if (refused) r = Body();
          if (op == 2 && !refused && !r.isNull() && !cur.isNull() &&
              cur.volume() - r.volume() < 1e-9 * std::max(1.0, cur.volume())) {
            f.error = "this cut removes nothing: it points away from the part - drag the arrow into the part, or type a negative distance";
            break;
          }
        }
        if (!anyBuilt || r.isNull()) { f.error = "pad failed"; break; }
        cur = r;
        break;
      }
      case FeatureKind::FilletEdges:
      case FeatureKind::Chamfer: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        if (f.refs.empty()) { f.error = "no edge or face reference"; break; }
        const bool   fillet = (f.kind == FeatureKind::FilletEdges);
        const double size   = fillet ? f.p("r") : f.p("d");
        const bool   chain  = f.p("chain", 1.0) != 0.0;
        // The stored picks are resolved against the CURRENT body, every
        // recompute. They are never expanded into the document.
        EdgeSelection sel;
        const int type = int(f.p("type"));
        if (fillet && type == 3) {
          // Full round: the refs are faces; each becomes a round.
          Body r = fullRound(f.id, cur, f.refs);
          if (r.isNull()) { f.error = "full round needs a face between two parallel flat faces"; break; }
          cur = r;
          break;
        }
        std::vector<double> pickSizes;
        if (type == 0 && f.props.count("pickSizes")) {
          const std::string csv = f.props["pickSizes"];
          std::size_t at = 0;
          while (at < csv.size()) {
            std::size_t comma = csv.find(',', at);
            if (comma == std::string::npos) comma = csv.size();
            pickSizes.push_back(numberOr(csv.substr(at, csv.find(',', at) == std::string::npos ? std::string::npos : csv.find(',', at) - at)));
            at = comma + 1;
          }
          if (pickSizes.size() != f.refs.size()) pickSizes.clear();
        }
        Body r = !pickSizes.empty() ? blendSets(f.id, cur, f.refs, pickSizes, fillet, chain, &sel)
               : fillet ? (type == 1 ? filletChord(f.id, cur, f.refs, size, chain, &sel)
                         : type == 2 ? filletVariable(f.id, cur, f.refs, size, f.p("r2", size), chain, &sel)
                                     : filletByKeys(f.id, cur, f.refs, size, chain, &sel))
                        : chamferEx(f.id, cur, f.refs, type, size,
                                    type == 1 ? f.p("d2", size) : f.p("angle", M_PI / 4),
                                    f.p("flip") != 0.0, chain, &sel);
        // Set this even when the feature fails: a reference that went Lost is
        // exactly the case the UI has to be able to flag.
        f.lastResolve = sel.conf;
        if (sel.conf == Confidence::Lost)      rep.lostRefs++;
        if (sel.conf == Confidence::Ambiguous) rep.ambiguousRefs++;
        if (!sel.ok()) { f.error = sel.error; break; }
        if (r.isNull()) {
          // Said as what to do about it. (It was "fillet failed: no valid
          // solid at r=3.000000", in millimetres whatever the design is in.)
          // A size of nothing (an expression that has come to zero) is its
          // own case: "smaller" would be exactly the wrong way to go.
          double least = size;
          if (fillet && type == 2) least = std::min(least, f.p("r2", size));
          for (double s : pickSizes) least = std::min(least, s);
          if (!(least > Precision::Confusion()))
            f.error = fillet ? "the radius must be greater than zero" : "the distance must be greater than zero";
          else if (!fillet && type == 2)
            f.error = "that distance and angle do not fit these edges - try a smaller distance or another angle";
          else
            f.error = fillet ? "that radius does not fit these edges - try a smaller one"
                             : "that distance does not fit these edges - try a smaller one";
          break;
        }
        cur = r;
        break;
      }
      case FeatureKind::Revolve: {
        Feature* sf = feature(f.profileOf);
        if (!sf || !sf->sketch) { f.error = "revolve has no sketch"; break; }
        auto profs = profilesOf(*sf->sketch, sketchPlane(sf->id));
        if (profs.empty()) { f.error = "sketch has no closed profile"; break; }
        if (!followProfiles(f, profs, sf->sketch.get())) { f.error = "the profile this was made from is no longer in the sketch"; rep.lostRefs++; break; }
        // The region picked -- all its pieces, once a line has been drawn
        // across it.
        const std::vector<int> pieces = pickedProfiles(f, profs.size());
        const gp_Ax1 ax(f.axisOrigin, f.axisDir);
        const int op = int(f.p("op"));
        // One side, symmetric (half each way) or two sides, as legs: each is
        // a revolve the right way round, run one after the other.
        const int extent = int(f.p("extent"));
        std::vector<std::pair<double, gp_Ax1>> legs;
        if (extent == 1) { legs = {{f.p("angle") / 2, ax}, {f.p("angle") / 2, ax.Reversed()}}; }
        else if (extent == 2) { legs = {{f.p("angle"), ax}}; if (f.p("angle2") > 1e-9) legs.push_back({f.p("angle2"), ax.Reversed()}); }
        else legs = {{f.p("angle"), ax}};
        Body r;
        if (op == 0 || cur.isNull()) {
          bool failed = false;
          for (std::size_t pi = 0; pi < pieces.size() && !failed; ++pi)
            for (std::size_t li = 0; li < legs.size(); ++li) {
              Body leg = revolve(pi == 0 && li == 0 ? f.id : f.id * 1000 + 2, profs[std::size_t(pieces[pi])], legs[li].second, legs[li].first);
              if (leg.isNull()) { r = Body(); failed = true; break; }
              r = r.isNull() ? leg : fuse(f.id, r, leg);
              if (r.isNull()) { failed = true; break; }
            }
          if (!r.isNull() && op == 0 && !cur.isNull()) r = together(cur, r);
        } else if (op == 3 && pieces.size() > 1) {
          // What the body shares with the whole of it, not with each piece in
          // turn (which would leave nothing).
          // (A piece that cannot be revolved, or joined to the rest, is the
          // feature failing -- not a piece quietly left out.)
          Body all;
          bool failed = false;
          for (std::size_t pi = 0; pi < pieces.size() && !failed; ++pi)
            for (const auto& [a, axl] : legs) {
              Body t = revolve(f.id * 1000 + 3, profs[std::size_t(pieces[pi])], axl, a);
              if (!t.isNull() && !all.isNull()) t = fuse(f.id * 1000 + 3, all, t);
              if (t.isNull()) { failed = true; break; }
              all = t;
            }
          r = failed || all.isNull() ? Body() : common(f.id, cur, all);
        } else {
          r = cur;
          for (std::size_t pi = 0; pi < pieces.size() && !r.isNull(); ++pi)
            for (const auto& [a, axl] : legs) {
              const Profile& pr = profs[std::size_t(pieces[pi])];
              if (op == 3) {
                Body t = revolve(f.id * 1000 + 3, pr, axl, a);
                r = t.isNull() ? Body() : common(f.id, r, t);
              } else {
                r = revolveOnto(f.id, r, pr, axl, a, op == 2);
              }
              if (r.isNull()) break;
            }
        }
        if (r.isNull()) { f.error = "revolve failed"; break; }
        cur = r;
        break;
      }
      case FeatureKind::Loft: {
        std::vector<Profile> sections;
        std::vector<TopoDS_Face> sectionFaces;     // parallel: the face a section came from, if any
        // Sections in order: "p<sketch>:<profile>" or "f<i>" (refs[i], a face).
        const std::string list = f.props["sections"];
        if (!list.empty()) {
          std::size_t at = 0;
          while (at < list.size() && f.error.empty()) {
            std::size_t comma = list.find(',', at);
            if (comma == std::string::npos) comma = list.size();
            const std::string tok = list.substr(at, comma - at);
            at = comma + 1;
            if (tok.size() < 2) continue;
            if (tok[0] == 'f') {
              const std::size_t ri = std::size_t(std::atoi(tok.c_str() + 1));
              if (ri >= f.refs.size() || cur.isNull()) { f.error = "a loft section face is gone"; break; }
              Resolved rr = cur.resolve(f.refs[ri]);
              if (rr.conf == Confidence::Lost || rr.shapes.empty()) { f.error = "a loft section face is gone"; rep.lostRefs++; break; }
              Profile pr = profileOfFace(cur, TopoDS::Face(rr.one()));
              if (!pr.ok()) { f.error = "a loft section face cannot be used"; break; }
              sections.push_back(pr);
              sectionFaces.push_back(TopoDS::Face(rr.one()));
            } else {
              const FeatureId sid = FeatureId(std::strtoull(tok.c_str() + 1, nullptr, 10));
              const auto colon = tok.find(':');
              const int idx = colon == std::string::npos ? 0 : std::atoi(tok.c_str() + colon + 1);
              Feature* sf = feature(sid);
              if (!sf || !sf->sketch) { f.error = "loft section missing"; break; }
              auto ps = profilesOf(*sf->sketch, sketchPlane(sid));
              if (idx < 0 || idx >= int(ps.size())) { f.error = "a loft section profile is gone"; break; }
              sections.push_back(ps[std::size_t(idx)]);
              sectionFaces.emplace_back();
            }
          }
        } else {
          for (FeatureId sid : f.profiles) {
            Feature* sf = feature(sid);
            if (!sf || !sf->sketch) { f.error = "loft section missing"; break; }
            auto ps = profilesOf(*sf->sketch, sketchPlane(sid));
            if (ps.empty()) { f.error = "a loft section has no closed profile"; break; }
            sections.push_back(ps.front());
            sectionFaces.emplace_back();
          }
        }
        if (!f.error.empty()) break;
        // End conditions, and points the loft may start or finish at.
        LoftEnd ends[2];
        for (int i = 0; i < 2; ++i) {
          const std::string w = i ? "end" : "start";
          LoftEnd& e = ends[i];
          e.type = int(f.p(w));
          e.angle = f.p(w + "Angle");
          e.weight = f.p(w + "Weight", 1);
          if (f.props.count(w + "Point")) {
            const std::string spec = f.props[w + "Point"];
            const auto bar = spec.find('|');
            Feature* sf = bar == std::string::npos ? nullptr : feature(FeatureId(std::strtoull(spec.c_str(), nullptr, 10)));
            double u, v;
            const auto ent = bar == std::string::npos ? 0 : sketch::EntityId(std::strtoull(spec.c_str() + bar + 1, nullptr, 10));
            if (!sf || !sf->sketch || !sf->sketch->pointAt(ent, 0, u, v)) { f.error = "the loft's " + w + " point is gone"; break; }
            const sketch::Entity* se = sf->sketch->entity(ent);
            if (se && se->type == sketch::GeomType::Circle) sf->sketch->pointAt(ent, 2, u, v);
            const gp_Pln pl = sketchPlane(sf->id);
            e.isPoint = true;
            e.point = pl.Location().Translated(gp_Vec(pl.Position().XDirection()) * u + gp_Vec(pl.Position().YDirection()) * v);
          } else if (!sections.empty()) {
            const TopoDS_Face& face = i ? sectionFaces.back() : sectionFaces.front();
            if (!face.IsNull() && !cur.isNull()) { e.face = face; e.body = cur.shape(); }
          }
        }
        if (!f.error.empty()) break;
        if (sections.size() + int(ends[0].isPoint) + int(ends[1].isPoint) < 2 || sections.empty()) {
          f.error = "a loft needs at least two sections"; break;
        }
        const bool conditioned = ends[0].isPoint || ends[1].isPoint || ends[0].type || ends[1].type;
        // Along a centerline (and a rail), when one was given.
        auto wireOf = [&](const std::string& spec) {
          const auto bar = spec.find('|');
          if (bar == std::string::npos) return TopoDS_Wire();
          Feature* sf = feature(FeatureId(std::strtoull(spec.c_str(), nullptr, 10)));
          if (!sf || !sf->sketch) return TopoDS_Wire();
          std::vector<sketch::EntityId> ids;
          for (auto e : u64Parse(spec.substr(bar + 1))) ids.push_back(sketch::EntityId(e));
          return pathOf(*sf->sketch, sketchPlane(sf->id), &ids);
        };
        const TopoDS_Wire centre = f.props.count("centerline") ? wireOf(f.props["centerline"]) : TopoDS_Wire();
        const TopoDS_Wire rail = f.props.count("rail") ? wireOf(f.props["rail"]) : TopoDS_Wire();
        // Without a centerline, rails shape the sides: one chain of curves is
        // one rail, separate curves are separate rails.
        std::vector<TopoDS_Wire> rails;
        if (centre.IsNull() && f.props.count("rail")) {
          if (!rail.IsNull()) rails.push_back(rail);
          else {
            const std::string spec = f.props["rail"];
            const auto bar = spec.find('|');
            if (bar != std::string::npos)
              for (auto e : u64Parse(spec.substr(bar + 1)))
                if (TopoDS_Wire w = wireOf(spec.substr(0, bar) + "|" + std::to_string(e)); !w.IsNull()) rails.push_back(w);
          }
          if (rails.empty()) { f.error = "the loft's rail is gone"; break; }
        }
        Body r = !centre.IsNull() ? loftAlong(f.id, sections, centre, rail)
               : (conditioned || !rails.empty()) && f.p("closed") == 0.0 ? loftEnds(f.id, sections, ends[0], ends[1], rails)
               : loftEx(f.id, sections, f.p("solid", 1) != 0.0, f.p("ruled") != 0.0, f.p("closed") != 0.0);
        if (r.isNull()) { f.error = "loft failed - the sections may not line up"; break; }
        const int op = int(f.p("op", 0));
        if (cur.isNull() || op == 0) cur = cur.isNull() ? r : together(cur, r);
        else {
          Body m = op == 2 ? cut(f.id, cur, r) : op == 3 ? common(f.id, cur, r) : fuse(f.id, cur, r);
          if (m.isNull()) { f.error = "the loft could not be combined"; break; }
          cur = m;
        }
        break;
      }
      case FeatureKind::Mirror: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        gp_Pln pl(f.axisOrigin, f.axisDir);
        if (!f.refs.empty()) {
          Resolved rr = cur.resolve(f.refs.front());
          f.lastResolve = rr.conf;
          if (rr.conf == Confidence::Lost) { f.error = "mirror plane face is gone"; break; }
          if (rr.conf == Confidence::Ambiguous) {
            rep.ambiguousRefs++;
            if (rr.shapes.size() > 1) { f.error = severalPieces("the face to mirror in", rr.shapes.size()); break; }
          }
          if (!planeOfFace(rr.one(), pl)) { f.error = "a mirror needs a flat face to mirror in"; break; }
        }
        Body r = mirrorBody(f.id, cur, pl);
        if (r.isNull()) { f.error = "mirror failed"; break; }
        cur = r;
        break;
      }
      case FeatureKind::LinearPattern: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        Body r = linearPattern(f.id, cur, f.axisDir, f.p("step"), int(f.p("count")));
        if (r.isNull()) { f.error = "linear pattern failed"; break; }
        cur = r;
        break;
      }
      case FeatureKind::CircularPattern: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        Body r = circularPattern(f.id, cur, gp_Ax1(f.axisOrigin, f.axisDir),
                                 int(f.p("count")), f.p("span"));
        if (r.isNull()) { f.error = "circular pattern failed"; break; }
        cur = r;
        break;
      }
      case FeatureKind::Shell: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        if (f.refs.empty()) { f.error = "shell needs faces to open"; break; }
        Confidence worst = Confidence::Exact;
        for (const auto& k : f.refs) {
          Resolved rr = cur.resolve(k);
          if (rr.conf == Confidence::Lost)      worst = Confidence::Lost;
          else if (rr.conf == Confidence::Ambiguous &&
                   worst != Confidence::Lost)   worst = Confidence::Ambiguous;
        }
        f.lastResolve = worst;
        if (worst == Confidence::Lost)      { f.error = "a face to open is gone"; rep.lostRefs++; break; }
        if (worst == Confidence::Ambiguous) { rep.ambiguousRefs++; }
        const bool rounded = f.p("rounded") != 0.0;
        // The wall's side is said outright where it is known (side: 0 inside,
        // 1 outside, 2 both), with the thickness as it was typed; without it
        // the sign of the thickness says it, as it always did.
        const int side = int(f.p("side", -1));
        const double wall = side < 0 ? f.p("t") : side == 1 ? std::fabs(f.p("t")) : -std::fabs(f.p("t"));
        const bool both = side < 0 ? (f.p("t2") > 0 && f.p("t") < 0) : (side == 2 && f.p("t2") > 0);
        Body r = onBodyOf(f.refs.front(), [&](const Body& b) {
          Body in = shellBody(f.id, b, f.refs, wall, rounded);
          if (!in.isNull() && both) {
            // Both sides: the wall inside the surface, fused with the one outside it.
            Body out = shellBody(f.id, b, f.refs, f.p("t2"), rounded);
            in = out.isNull() ? Body() : fuse(f.id, in, out);
          }
          return in;
        });
        if (r.isNull()) { f.error = "shell failed"; break; }
        cur = r;
        break;
      }
      case FeatureKind::Hole: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        if (f.refs.empty()) { f.error = "a hole needs a face to sit on"; break; }
        Resolved rr = cur.resolve(f.refs.front());
        f.lastResolve = rr.conf;
        if (rr.conf == Confidence::Lost) { f.error = "the face the hole sits on is gone"; rep.lostRefs++; break; }
        if (rr.conf == Confidence::Ambiguous) {
          rep.ambiguousRefs++;
          if (rr.shapes.size() > 1) { f.error = severalPieces("the face the hole sits on", rr.shapes.size()); break; }
        }
        // Into the body the face is on, and no other: a hole through all of
        // one part does not carry on through whatever stands behind it.
        Body r = onBodyOf(f.refs.front(), [&](const Body& mine) {
          return drillHole(f.id, mine, f.refs.front(), int(f.p("type")),
                           f.p("dia"), f.p("depth"), f.p("headDia"),
                           f.p("headDepth"), f.p("sink"),
                           f.p("u", 0.5), f.p("v", 0.5), f.p("tip", 0.0),
                           f.props.count("frame") && f.props.at("frame") == "plane");
        });
        if (r.isNull()) { f.error = "the hole removed nothing, or the whole body - check its size and position"; break; }
        cur = r;
        break;
      }
      // Construction geometry carries no solid: the body passes straight
      // through. Treating a datum as a modelling step is how a shell ends up
      // trying to hollow a plane.
      case FeatureKind::ConstructionPlane:
      case FeatureKind::ConstructionAxis:
      case FeatureKind::ConstructionPoint:
      case FeatureKind::Canvas:
        break;
      // Placement is worked out after the rebuild (evaluateFits), on top of
      // the body: these change nothing in it.
      case FeatureKind::Part:
      case FeatureKind::Fit:
        break;
      // A step on mesh bodies: all of it is in MeshSteps.cpp. What it hands
      // back for the exact shape is an exact body made from a mesh -- a body
      // of its own, like an import -- or one to take away, tessellated and
      // not kept.
      case FeatureKind::Mesh: {
        MeshStepIO io;
        io.exactBody = [&](FeatureId id) {
          for (const auto& [bid, shape] : bodyParts(cur)) if (bid == id) return shape;
          return TopoDS_Shape();
        };
        f.error = runMeshStep(f, meshes, io);
        if (!f.error.empty()) break;
        if (io.taken) {
          std::vector<TopoDS_Shape> rest;
          for (const auto& [bid, shape] : bodyParts(cur)) if (bid != io.taken) rest.push_back(shape);
          cur = subsetOf(cur, rest);
        }
        if (!io.made.isNull()) {
          pool.emplace_back(f.id, io.made);
          if (cur.isNull()) cur = io.made;
        }
        break;
      }
      case FeatureKind::Combine: {
        const FeatureId target = FeatureId(std::strtoull(f.props["target"].c_str(), nullptr, 10));
        const auto tools = idList(f.props["tools"]);
        if (meshes.count(target) || std::any_of(tools.begin(), tools.end(), [&](FeatureId id) { return meshes.count(id) != 0; })) {
          f.error = kNotForMesh;
          break;
        }
        if (cur.isNull()) { f.error = "there are no bodies to combine"; break; }
        std::vector<TopoDS_Shape> tgt, tl, rest;
        for (const auto& [bid, shape] : bodyParts(cur)) {
          if (bid == target) tgt.push_back(shape);
          else if (std::find(tools.begin(), tools.end(), bid) != tools.end()) tl.push_back(shape);
          else rest.push_back(shape);
        }
        if (tgt.empty()) { f.error = "the target body is gone"; break; }
        if (tl.empty()) { f.error = "the tool bodies are gone"; break; }
        const Body tb = subsetOf(cur, tgt), toolBody = subsetOf(cur, tl);
        const int op = int(f.p("op"));
        Body r = op == 1 ? cut(f.id, tb, toolBody) : op == 2 ? common(f.id, tb, toolBody) : fuse(f.id, tb, toolBody);
        if (r.isNull()) {
          f.error = op == 2 ? "the bodies do not overlap"
                  : op == 1 ? "that cut leaves nothing of the body, or could not be made"
                            : "the bodies could not be joined";
          break;
        }
        if (op == 0) {
          // Joined, bodies that touch are fewer bodies. As many as went in
          // means none of them met: nothing was joined, and saying it had
          // been left the tool bodies answering to this feature's number.
          auto solidsIn = [](const TopoDS_Shape& s) { int n = 0; for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) ++n; return n; };
          const int before = solidsIn(tb.shape()) + solidsIn(toolBody.shape());
          if (before > 1 && solidsIn(r.shape()) >= before) { f.error = "those bodies do not touch - there is nothing to join"; break; }
        }
        if (f.p("keep") != 0.0) r = together(r, toolBody);
        cur = together(subsetOf(cur, rest), r);
        break;
      }
      case FeatureKind::RemoveBody: {
        const auto ids = idList(f.props["bodies"]);
        // Mesh bodies are removed like any other.
        int gone = 0;
        for (FeatureId id : ids) gone += int(meshes.erase(id));
        if (cur.isNull() && !gone) { f.error = "there are no bodies"; break; }
        std::vector<TopoDS_Shape> keep;
        int exact = 0;
        for (const auto& [bid, shape] : bodyParts(cur))
          if (std::find(ids.begin(), ids.end(), bid) == ids.end()) keep.push_back(shape); else ++exact;
        if (!gone && !exact) { f.error = "the bodies it removes are gone"; break; }
        if (exact) cur = subsetOf(cur, keep);
        break;
      }
      case FeatureKind::DeleteFace: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        if (f.refs.empty()) { f.error = "no faces to delete"; break; }
        Body r = deleteFaces(f.id, cur, f.refs);
        if (r.isNull()) { f.error = "those faces cannot be removed and healed over"; break; }
        cur = r;
        break;
      }
      case FeatureKind::SplitFace: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        if (f.p("silhouette") != 0.0) {
          // Along the outline seen from the direction.
          const bool bodies = f.p("silhouette") == 2.0;
          Body r = silhouetteSplit(f.id, cur, f.axisDir, bodies);
          if (r.isNull()) {
            f.error = bodies ? "the outline does not close all round, so the body cannot be cut along it"
                             : "nothing turns edge-on to that direction";
            break;
          }
          cur = r;
          break;
        }
        std::vector<ElementKey> faces = f.refs;
        TopoDS_Shape tool;
        if (f.p("toolIsFace") != 0.0 && !faces.empty()) {
          Resolved rr = cur.resolve(faces.back());
          faces.pop_back();
          if (rr.conf == Confidence::Lost || rr.shapes.empty()) { f.error = "the splitting face is gone"; break; }
          tool = rr.one();
          try {
            BRepAdaptor_Surface su(TopoDS::Face(tool));
            if (su.GetType() == GeomAbs_Plane) tool = BRepBuilderAPI_MakeFace(su.Plane(), -1e4, 1e4, -1e4, 1e4).Face();
          } catch (const Standard_Failure&) {}
        } else {
          tool = BRepBuilderAPI_MakeFace(gp_Pln(f.axisOrigin, f.axisDir), -1e4, 1e4, -1e4, 1e4).Face();
        }
        if (faces.empty()) { f.error = "no faces to split"; break; }
        Body r = splitFacesBy(f.id, cur, faces, tool);
        if (r.isNull()) { f.error = "the tool does not cross those faces"; break; }
        cur = r;
        break;
      }
      case FeatureKind::PointHole: {
        if (cur.isNull()) { f.error = "there is nothing to drill"; break; }
        Feature* sf = feature(f.profileOf);
        if (!sf || !sf->sketch) { f.error = "the hole's sketch is gone"; break; }
        const gp_Pln pl = sketchPlane(sf->id);
        std::vector<gp_Pnt> pts;
        std::vector<std::uint64_t> which;
        for (auto e : u64Parse(f.props["points"])) {
          double u, v;
          if (!sf->sketch->pointAt(sketch::EntityId(e), 0, u, v)) continue;
          const sketch::Entity* ent = sf->sketch->entity(sketch::EntityId(e));
          if (ent && ent->type == sketch::GeomType::Circle) sf->sketch->pointAt(sketch::EntityId(e), 2, u, v);
          pts.push_back(pl.Location().Translated(gp_Vec(pl.Position().XDirection()) * u +
                                                 gp_Vec(pl.Position().YDirection()) * v));
          which.push_back(std::uint64_t(e));
        }
        if (pts.empty()) { f.error = "the hole's points are gone"; break; }
        HoleSpec h;
        h.type = int(f.p("type")); h.diameter = f.p("dia"); h.depth = f.p("depth");
        h.headDiameter = f.p("headDia"); h.headDepth = f.p("headDepth");
        h.sinkAngle = f.p("sink"); h.tipAngle = f.p("tip");
        gp_Dir into = pl.Axis().Direction();
        if (f.p("flip") == 0.0) into.Reverse();
        Body r = holesAt(f.id, cur, pts, into, h, which);
        if (r.isNull()) { f.error = "the holes miss the body - try Flip"; break; }
        cur = r;
        break;
      }
      case FeatureKind::Emboss: {
        if (cur.isNull()) { f.error = "there is no face to emboss on"; break; }
        Feature* sf = feature(f.profileOf);
        if (!sf || !sf->sketch) { f.error = "the emboss sketch is gone"; break; }
        if (f.refs.empty()) { f.error = "emboss needs a face"; break; }
        const gp_Pln pl = sketchPlane(sf->id);
        const auto profs = profilesOf(*sf->sketch, pl);
        if (!followProfiles(f, profs, sf->sketch.get())) { f.error = "a profile this was made from is no longer in the sketch"; rep.lostRefs++; break; }
        std::vector<int> chosen;
        for (auto i : u64Parse(f.props["profiles"])) chosen.push_back(int(i));
        // The letters, as with Extrude: each one picked, and all of every
        // text picked whole.
        if (!withWholeTexts(f, profs, chosen)) { f.error = "the text this was made from is no longer in the sketch"; rep.lostRefs++; break; }
        std::vector<TopoDS_Face> faces;
        for (int i : chosen) {
          if (i < 0 || i >= int(profs.size())) continue;
          bool ok = false;
          const TopoDS_Face face = profileToFace(profs[std::size_t(i)], ok);
          if (ok) faces.push_back(face);
        }
        if (faces.empty()) { f.error = "the emboss profiles are gone"; break; }
        // Placement on the face: turned about the profiles' middle, then
        // shifted along the sketch's own X and Y.
        if (std::fabs(f.p("rotate")) > 1e-12 || std::fabs(f.p("shiftX")) > 1e-12 || std::fabs(f.p("shiftY")) > 1e-12) {
          GProp_GProps g;
          for (const auto& fc : faces) { GProp_GProps one; BRepGProp::SurfaceProperties(fc, one); g.Add(one); }
          gp_Trsf turn, move;
          turn.SetRotation(gp_Ax1(g.CentreOfMass(), pl.Axis().Direction()), f.p("rotate"));
          move.SetTranslation(gp_Vec(pl.Position().XDirection()) * f.p("shiftX") + gp_Vec(pl.Position().YDirection()) * f.p("shiftY"));
          for (auto& fc : faces) fc = TopoDS::Face(BRepBuilderAPI_Transform(fc, move * turn, Standard_True).Shape());
        }
        Body r = embossFaces(f.id, cur, faces, pl.Axis().Direction(), f.refs.front(), f.p("depth"), f.p("deboss") != 0.0);
        if (r.isNull()) { f.error = "the profiles do not land on that face"; break; }
        cur = r;
        break;
      }
      case FeatureKind::Rib: {
        if (cur.isNull()) { f.error = "a rib needs a body to grow to"; break; }
        Feature* sf = feature(f.profileOf);
        if (!sf || !sf->sketch) { f.error = "the rib's sketch is gone"; break; }
        const gp_Pln pl = sketchPlane(sf->id);
        const auto ids = u64Parse(f.props["curves"]);
        std::vector<std::vector<sketch::EntityId>> groups;
        if (f.p("separate") != 0.0) for (auto e : ids) groups.push_back({sketch::EntityId(e)});
        else groups.push_back(std::vector<sketch::EntityId>(ids.begin(), ids.end()));
        Body r = cur;
        for (const auto& g : groups) {
          const TopoDS_Wire w = pathOf(*sf->sketch, pl, &g);
          if (w.IsNull()) { f.error = "a rib curve is gone"; break; }
          Body next = ribFrom(f.id, r, w, pl, f.p("t"), int(f.p("side")));
          if (next.isNull()) { f.error = "a rib does not reach the body - its curve must touch or face it"; break; }
          r = next;
        }
        if (!f.error.empty()) break;
        cur = r;
        break;
      }
      case FeatureKind::Thread: {
        if (cur.isNull()) { f.error = "there is no body to thread"; break; }
        if (f.refs.empty()) { f.error = "a thread needs a cylindrical face"; break; }
        if (f.p("modeled") == 0.0) {
          // Cosmetic: a note on the face, not geometry.
          Resolved rr = cur.resolve(f.refs.front());
          if (rr.conf == Confidence::Lost) { f.error = "the threaded face is gone"; rep.lostRefs++; }
          break;
        }
        Body r = threadOn(f.id, cur, f.refs.front(), f.p("pitch"), f.p("length"), f.p("right", 1) != 0.0);
        if (r.isNull()) { f.error = "the thread could not be cut on that face"; break; }
        cur = r;
        break;
      }
      case FeatureKind::Pattern: {
        if (cur.isNull()) { f.error = "there is nothing to pattern"; break; }
        const int type = int(f.p("type")), mode = int(f.p("mode"));
        std::vector<gp_Trsf> ts;
        if (type == 0) {
          const int n1 = std::max(1, int(std::lround(f.p("count")))), n2 = std::max(1, int(std::lround(f.p("count2"))));
          const bool sym = f.p("symmetric") != 0.0;
          for (int i = 0; i < n1; ++i)
            for (int j = 0; j < n2; ++j) {
              // Symmetric: that many in all, the original among them, spread
              // either side of it one spacing apart -- with an even number,
              // the odd one out goes ahead. (Centred on half-spacings, an even
              // number came out as one more than asked, unevenly spaced.)
              const double a = sym ? i - (n1 - 1) / 2 : i, b = sym ? j - (n2 - 1) / 2 : j;
              if (std::fabs(a) < 1e-12 && std::fabs(b) < 1e-12) continue;
              gp_Trsf t;
              t.SetTranslation(gp_Vec(f.axisDir) * (f.p("step") * a) + gp_Vec(f.planeNormal) * (f.p("step2") * b));
              ts.push_back(t);
            }
        } else if (type == 1) {
          const int n = std::max(1, int(std::lround(f.p("count"))));
          const double span = f.p("angle", 2 * M_PI);
          const bool full = std::fabs(std::fabs(span) - 2 * M_PI) < 1e-9;
          for (int i = 1; i < n; ++i) {
            gp_Trsf t;
            t.SetRotation(gp_Ax1(f.axisOrigin, f.axisDir), span * i / (full ? n : std::max(1, n - 1)));
            ts.push_back(t);
          }
        } else if (type == 2) {
          Feature* sf = feature(f.profileOf);
          if (!sf || !sf->sketch) { f.error = "the pattern's path is gone"; break; }
          std::vector<sketch::EntityId> ids;
          for (auto e : u64Parse(f.props["pathCurves"])) ids.push_back(sketch::EntityId(e));
          const TopoDS_Wire path = pathOf(*sf->sketch, sketchPlane(sf->id), ids.empty() ? nullptr : &ids);
          if (path.IsNull()) { f.error = "the pattern's path has no curve"; break; }
          BRepAdaptor_CompCurve cc(path);
          GCPnts_AbscissaPoint::Length(cc);
          const double L = GCPnts_AbscissaPoint::Length(cc);
          const int n = std::max(1, int(std::lround(f.p("count"))));
          const double step = f.p("fit") != 0.0 ? (n > 1 ? L / (n - 1) : 0) : f.p("step");
          gp_Pnt p0; gp_Vec t0;
          cc.D1(cc.FirstParameter(), p0, t0);
          for (int i = 1; i < n; ++i) {
            const double s = step * i;
            if (s > L + 1e-9) break;
            GCPnts_AbscissaPoint ap(cc, s, cc.FirstParameter());
            if (!ap.IsDone()) break;
            gp_Pnt pi; gp_Vec ti;
            cc.D1(ap.Parameter(), pi, ti);
            gp_Trsf t;
            // Turn with the path: the start tangent onto this one, about the
            // start point, in the path's own plane -- by the angle between
            // them measured round that plane's normal. (It was turned about
            // the cross of the two tangents, and only when they were "not
            // parallel": which a tangent pointing straight back is, so on the
            // return leg of a U every copy was left facing the way the first
            // one does.)
            const gp_Dir across = sketchPlane(sf->id).Axis().Direction();
            const double turn = f.p("align") != 0.0 && t0.Magnitude() > 1e-12 && ti.Magnitude() > 1e-12
                                    ? gp_Dir(t0).AngleWithRef(gp_Dir(ti), across) : 0.0;
            if (std::fabs(turn) > 1e-12) {
              gp_Trsf rot;
              rot.SetRotation(gp_Ax1(p0, across), turn);
              gp_Trsf move;
              move.SetTranslation(gp_Vec(p0, pi));
              t = move * rot;
            } else {
              t.SetTranslation(gp_Vec(p0, pi));
            }
            ts.push_back(t);
          }
        } else if (type == 4) {
          // Move faces: translated, then turned about the axis.
          gp_Trsf move, turn;
          move.SetTranslation(gp_Vec(f.p("dx"), f.p("dy"), f.p("dz")));
          if (std::fabs(f.p("angle", 0)) > 1e-12) turn.SetRotation(gp_Ax1(f.axisOrigin, f.axisDir), f.p("angle"));
          ts.push_back(move * turn);
        } else {
          gp_Trsf t;
          t.SetMirror(gp_Ax2(f.axisOrigin, f.axisDir));
          ts.push_back(t);
        }
        if (f.props.count("suppress")) {
          // Copies left out, by their number in the layout (1 = the first copy).
          std::vector<gp_Trsf> kept;
          const std::string list = f.props["suppress"];
          std::vector<int> out;
          for (std::size_t at = 0; at < list.size();) {
            std::size_t comma = list.find(',', at);
            if (comma == std::string::npos) comma = list.size();
            out.push_back(std::atoi(list.c_str() + at));
            at = comma + 1;
          }
          for (std::size_t i = 0; i < ts.size(); ++i)
            if (std::find(out.begin(), out.end(), int(i) + 1) == out.end()) kept.push_back(ts[i]);
          ts = kept;
        }
        if (ts.empty()) { f.error = "the pattern has only one instance"; break; }
        Body r;
        if (mode == 2) {
          // Faces as such: what they add to or take from the body is what
          // taking them out (and healing the gap) changes, done again at
          // each instance.
          if (f.refs.empty()) { f.error = "pick the faces to pattern"; break; }
          std::vector<TopoDS_Shape> faces;
          for (const auto& k : f.refs) {
            Resolved rr = cur.resolve(k);
            if (rr.conf == Confidence::Lost || rr.shapes.empty()) { f.error = "a face to pattern is gone"; rep.lostRefs++; break; }
            for (const auto& s : rr.shapes) faces.push_back(s);
          }
          if (!f.error.empty()) break;
          try {
            BRepAlgoAPI_Defeaturing df;
            df.SetShape(cur.shape());
            for (const auto& s : faces) df.AddFaceToRemove(s);
            df.SetRunParallel(Standard_False);
            df.Build(kernelProgress());
            if (!df.IsDone()) { f.error = "those faces cannot be taken out to be repeated"; break; }
            const TopoDS_Shape without = df.Shape();
            // The two share nearly every face, so the boolean glues them
            // rather than intersecting coincident faces (OCCT can loop for
            // ever intersecting a face with itself).
            auto glued = [](const TopoDS_Shape& a, const TopoDS_Shape& b) {
              BRepAlgoAPI_Cut op;
              TopTools_ListOfShape args, tools;
              args.Append(a);
              tools.Append(b);
              op.SetArguments(args);
              op.SetTools(tools);
              op.SetGlue(BOPAlgo_GlueShift);
              op.Build(kernelProgress());
              return op.IsDone() && !op.HasErrors() ? op.Shape() : TopoDS_Shape();
            };
            const TopoDS_Shape plusShape = glued(cur.shape(), without), minusShape = glued(without, cur.shape());
            BRep_Builder bb;
            TopoDS_Compound add, rem;
            bb.MakeCompound(add); bb.MakeCompound(rem);
            bool anyAdd = false, anyRem = false;
            if (!plusShape.IsNull()) for (TopExp_Explorer e(plusShape, TopAbs_SOLID); e.More(); e.Next()) { bb.Add(add, e.Current()); anyAdd = true; }
            if (!minusShape.IsNull()) for (TopExp_Explorer e(minusShape, TopAbs_SOLID); e.More(); e.Next()) { bb.Add(rem, e.Current()); anyRem = true; }
            if (!anyAdd && !anyRem) { f.error = "those faces make no feature to repeat"; break; }
            // Moving (not copying) faces: the feature leaves where it was first.
            Body base = cur;
            if (type == 4 && f.p("copy") == 0.0) {
              BRepAlgoAPI_Defeaturing again;
              again.SetShape(cur.shape());
              for (const auto& sh : faces) again.AddFaceToRemove(sh);
              again.SetRunParallel(Standard_False);
              again.Build(kernelProgress());
              FeatureBuilder fb(f.id);
              fb.carry(cur, again, again.Shape());
              fb.deriveLowerCells();
              base = fb.take();
            }
            r = applyDeltas(f.id, base, anyAdd ? TopoDS_Shape(add) : TopoDS_Shape(), anyRem ? TopoDS_Shape(rem) : TopoDS_Shape(), ts);
          } catch (const Standard_Failure&) { f.error = "patterning those faces failed"; break; }
        } else if (mode == 1) {
          // What each chosen feature did, done again at each instance -- one
          // feature at a time, in the order they were made. Pooled (all the
          // material added, then all of it removed) a pin standing in a
          // pocket, or the rounds of a pocket's corners, were added into
          // solid plate and then cut away with the pocket: missing from
          // every copy.
          std::vector<FeatureId> srcs = idList(f.props["features"]);
          std::sort(srcs.begin(), srcs.end(), [&](FeatureId a, FeatureId b) { return indexOf(a) < indexOf(b); });
          bool any = false;
          r = cur;
          for (FeatureId src : srcs) {
            auto ib = stateBefore.find(src), ia = stateAfter.find(src);
            if (ia == stateAfter.end()) { f.error = "a patterned feature is not built"; break; }
            const TopoDS_Shape before = ib == stateBefore.end() ? TopoDS_Shape() : ib->second.shape();
            const TopoDS_Shape after = ia->second.shape();
            BRep_Builder bb;
            TopoDS_Compound add, rem;
            bb.MakeCompound(add); bb.MakeCompound(rem);
            bool anyAdd = false, anyRem = false;
            // The faces the feature made, wherever they sit in what it added
            // or removed, with the names they have in the original.
            std::vector<std::pair<TopoDS_Shape, ElementKey>> named;
            auto nameIn = [&](BRepAlgoAPI_Cut* op, const TopoDS_Shape& delta) {
              TopTools_IndexedMapOfShape in;
              TopExp::MapShapes(delta, TopAbs_FACE, in);
              for (const auto& k : ia->second.keys()) {
                if (k.kind != Kind::Face || k.feature != src) continue;
                const Resolved made = ia->second.resolve(k);
                for (const auto& s : made.shapes) {
                  bool any = false;
                  if (op)
                    for (TopTools_ListOfShape::Iterator it(op->Modified(s)); it.More(); it.Next())
                      if (in.Contains(it.Value())) { named.push_back({it.Value(), k}); any = true; }
                  if (!any && in.Contains(s)) named.push_back({s, k});
                }
              }
            };
            if (before.IsNull()) { bb.Add(add, after); anyAdd = true; nameIn(nullptr, after); }
            else {
              BRepAlgoAPI_Cut plus(after, before, kernelProgress()), minus(before, after, kernelProgress());
              if (plus.IsDone()) {
                for (TopExp_Explorer e(plus.Shape(), TopAbs_SOLID); e.More(); e.Next()) { bb.Add(add, e.Current()); anyAdd = true; }
                nameIn(&plus, plus.Shape());
              }
              if (minus.IsDone()) {
                for (TopExp_Explorer e(minus.Shape(), TopAbs_SOLID); e.More(); e.Next()) { bb.Add(rem, e.Current()); anyRem = true; }
                nameIn(&minus, minus.Shape());
              }
            }
            if (!anyAdd && !anyRem) continue;
            r = applyDeltas(f.id, r, anyAdd ? TopoDS_Shape(add) : TopoDS_Shape(), anyRem ? TopoDS_Shape(rem) : TopoDS_Shape(), ts, named);
            if (r.isNull()) break;
            any = true;
          }
          if (!f.error.empty()) break;
          if (!any) { f.error = "the chosen features changed nothing to repeat"; break; }
        } else {
          const auto ids = idList(f.props["bodies"]);
          std::vector<TopoDS_Shape> chosen;
          for (const auto& [bid, shape] : bodyParts(cur))
            if (ids.empty() || std::find(ids.begin(), ids.end(), bid) != ids.end()) chosen.push_back(shape);
          if (chosen.empty()) { f.error = "the bodies to pattern are gone"; break; }
          r = copyBodies(f.id, cur, subsetOf(cur, chosen), ts);
        }
        if (r.isNull()) { f.error = "the pattern failed"; break; }
        // Copies that collide with what is there can leave something that
        // does not hold together: refused rather than kept.
        if (!BRepCheck_Analyzer(r.shape()).IsValid()) { f.error = type == 4 ? "the move leaves an invalid solid" : "the pattern leaves an invalid solid"; break; }
        cur = r;
        break;
      }
      case FeatureKind::Surface: {
        const int type = int(f.p("type"));
        auto curvesOf = [&](FeatureId sk, const std::string& csv, std::vector<TopoDS_Wire>& out) {
          Feature* sf = feature(sk);
          if (!sf || !sf->sketch) return false;
          std::vector<sketch::EntityId> ids;
          for (auto e : u64Parse(csv)) ids.push_back(sketch::EntityId(e));
          out = sketchWires(*sf->sketch, sketchPlane(sk), ids);
          return !out.empty();
        };
        auto resolved = [&](std::vector<TopoDS_Shape>& out) {
          for (const auto& k : f.refs) {
            Resolved rr = cur.isNull() ? Resolved() : cur.resolve(k);
            if (rr.conf == Confidence::Lost || rr.shapes.empty()) return false;
            for (const auto& sh : rr.shapes) out.push_back(sh);
          }
          return !out.empty();
        };
        TopoDS_Shape shape;
        std::vector<TopoDS_Wire> wires;
        std::vector<TopoDS_Shape> picked;
        SurfaceRoles roles;          // what made each face: what it is named by
        switch (type) {
          case 0:
            if (!curvesOf(f.profileOf, f.props["curves"], wires)) { f.error = "the surface's curves are gone"; break; }
            shape = surfaceExtrude(wires, gp_Vec(sketchPlane(f.profileOf).Axis().Direction()) * f.p("d"), f.p("symmetric") != 0.0, &roles);
            break;
          case 1:
            if (!curvesOf(f.profileOf, f.props["curves"], wires)) { f.error = "the surface's curves are gone"; break; }
            shape = surfaceRevolve(wires, gp_Ax1(f.axisOrigin, f.axisDir), f.p("angle", 2 * M_PI), &roles);
            break;
          case 2: {
            std::vector<TopoDS_Wire> path;
            if (!curvesOf(f.profileOf, f.props["curves"], wires) || f.profiles.empty() ||
                !curvesOf(f.profiles.front(), f.props["pathCurves"], path)) { f.error = "the sweep's curves are gone"; break; }
            shape = surfaceSweep(wires.front(), path.front(), &roles);
            break;
          }
          case 3: {
            std::vector<TopoDS_Wire> sections;
            const std::string all = f.props["sections"];
            std::size_t at = 0;
            while (at < all.size()) {
              std::size_t end = all.find(';', at);
              if (end == std::string::npos) end = all.size();
              const std::string part = all.substr(at, end - at);
              at = end + 1;
              const auto bar = part.find('|');
              if (bar == std::string::npos) continue;
              std::vector<TopoDS_Wire> w;
              if (!curvesOf(FeatureId(std::strtoull(part.c_str(), nullptr, 10)), part.substr(bar + 1), w)) {
                f.error = "a loft section is gone"; break;
              }
              sections.push_back(w.front());
            }
            if (!f.error.empty()) break;
            shape = surfaceLoft(sections, f.p("ruled") != 0.0, &roles);
            break;
          }
          case 4:
            if (!f.refs.empty()) {
              if (!resolved(picked)) { f.error = "the patch's edges are gone"; break; }
              shape = surfacePatch(picked, &roles);
            } else {
              if (!curvesOf(f.profileOf, f.props["curves"], wires)) { f.error = "the patch's curves are gone"; break; }
              shape = surfacePatch(std::vector<TopoDS_Shape>(wires.begin(), wires.end()), &roles);
            }
            if (shape.IsNull()) f.error = "a patch needs a boundary that closes up - those edges leave a gap, or no surface fits them";
            break;
          case 5:
            if (!resolved(picked)) { f.error = "the faces to offset are gone"; break; }
            for (const auto& s : picked)
              if (s.ShapeType() != TopAbs_FACE) { f.error = "Offset takes faces: an edge or a point has no surface to offset"; break; }
            if (!f.error.empty()) break;
            shape = surfaceOffset(picked, f.p("d"), &roles);
            break;
          case 6:
            if (!resolved(picked)) { f.error = "the edges for the ruled surface are gone"; break; }
            shape = surfaceRuled(cur.shape(), picked, f.p("d"), f.p("angle"), f.p("tangent") != 0.0, &roles);
            break;
          case 7: {
            std::vector<TopoDS_Shape> tools;
            const auto ids = idList(f.props["tools"]);
            for (const auto& [bid, part] : bodyParts(cur))
              if (std::find(ids.begin(), ids.end(), bid) != ids.end()) tools.push_back(part);
            if (!f.refs.empty()) resolved(tools);
            const auto cells = boundaryCells(tools);
            if (cells.empty()) { f.error = "those tools do not enclose anything"; break; }
            BRep_Builder bb;
            TopoDS_Compound c;
            bb.MakeCompound(c);
            // Each cell as a shape of its own. As the kernel returns it, a
            // cell is bounded by the very faces of the tools wherever they
            // were not cut -- one face in two bodies -- and so answered to
            // the tool's name: the filled volume took over the tool body's
            // id and its name, and the tool was given a number of its own.
            // Each face of it is known by the tool face it is (a piece of) and
            // by which cell it bounds -- the cell being known by all the tool
            // faces round it. Named by what they look like, the like faces
            // of two cells, or two opposite faces of one, took one name
            // between them.
            for (const auto& cell : cells) {
              BRepBuilderAPI_Copy copy(cell);
              std::vector<std::pair<TopoDS_Shape, std::uint64_t>> from;
              std::vector<std::uint64_t> round;
              for (TopExp_Explorer fx(cell, TopAbs_FACE); fx.More(); fx.Next()) {
                ElementKey tk;
                if (!cur.keyOf(fx.Current(), tk)) continue;
                from.push_back({fx.Current(), tk.hash()});
                round.push_back(tk.hash());
              }
              std::sort(round.begin(), round.end());
              std::uint64_t which = 0x43454C4Cull;
              for (auto h : round) which = hashCombine(which, h);
              for (const auto& [face, tool] : from) {
                try { roles.push_back({copy.ModifiedShape(face), hashCombine(tool, which)}); } catch (const Standard_Failure&) {}
              }
              bb.Add(c, copy.Shape());
            }
            shape = c;
            break;
          }
        }
        if (!f.error.empty()) break;
        if (shape.IsNull()) { f.error = "the surface could not be made"; break; }
        Body made = namedSurface(f.id, shape, roles);
        const int op = int(f.p("op"));
        if (type == 7 && !cur.isNull() && op != 0) {
          Body m = op == 2 ? cut(f.id, cur, made) : op == 3 ? common(f.id, cur, made) : fuse(f.id, cur, made);
          if (m.isNull()) { f.error = "the filled volume could not be combined"; break; }
          cur = m;
        } else {
          cur = cur.isNull() ? made : together(cur, made);
        }
        break;
      }
      case FeatureKind::SurfaceEdit: {
        if (cur.isNull()) { f.error = "there are no bodies to edit"; break; }
        const int type = int(f.p("type"));
        const auto ids = idList(f.props["bodies"]);
        const auto parts = bodyParts(cur);
        // The bodies acted on: those chosen, or those the picked faces are on.
        std::vector<TopoDS_Shape> chosen, rest;
        std::vector<TopoDS_Shape> faces;
        for (const auto& k : f.refs) {
          Resolved rr = cur.resolve(k);
          if (rr.conf == Confidence::Lost || rr.shapes.empty()) { f.error = "a picked face is gone"; rep.lostRefs++; break; }
          faces.push_back(rr.one());
        }
        if (!f.error.empty()) break;
        for (const auto& [bid, part] : parts) {
          bool mine = std::find(ids.begin(), ids.end(), bid) != ids.end();
          if (!mine && !faces.empty()) {
            TopTools_IndexedMapOfShape fm;
            TopExp::MapShapes(part, TopAbs_FACE, fm);
            for (std::size_t i = 0; i < faces.size(); ++i)
              if ((type != 4 && type != 9) || i == 0) mine |= fm.Contains(faces[i]);
          }
          (mine ? chosen : rest).push_back(part);
        }
        if (chosen.empty()) { f.error = "nothing to edit"; break; }
        TopoDS_Shape out;
        try {
          BRep_Builder bb;
          TopoDS_Compound c;
          bb.MakeCompound(c);
          switch (type) {
            case 0:
              for (const auto& part : chosen) {
                BRepOffset_MakeOffset mo;
                mo.Initialize(part, f.p("value", 1), 1e-6, BRepOffset_Skin, Standard_False, Standard_False,
                              GeomAbs_Intersection, Standard_True);
                mo.MakeOffsetShape();
                if (!mo.IsDone()) { f.error = "that surface cannot be thickened"; break; }
                bb.Add(c, mo.Shape());
              }
              out = c;
              break;
            case 1: out = stitch(chosen, std::max(1e-6, f.p("value", 1e-3))); break;
            case 2:
              for (const auto& part : chosen)
                for (TopExp_Explorer e(part, TopAbs_FACE); e.More(); e.Next()) bb.Add(c, e.Current());
              out = c;
              break;
            case 3: case 5: case 6: case 7: {
              Handle(BRepTools_ReShape) rs = new BRepTools_ReShape();
              for (const auto& fc : faces) {
                if (type == 3) rs->Replace(fc, fc.Reversed());
                else if (type == 7) rs->Remove(fc);
                else {
                  const TopoDS_Shape nf = type == 5 ? untrimFace(fc) : extendFace(fc, f.p("value", 5));
                  if (nf.IsNull()) { f.error = "that face cannot be changed that way"; break; }
                  rs->Replace(fc, nf);
                }
              }
              if (!f.error.empty()) break;
              for (const auto& part : chosen) {
                if (part.ShapeType() != TopAbs_SOLID) { bb.Add(c, rs->Apply(part)); continue; }
                // On a solid: taking a face off opens it into a surface body
                // (its shell, one face short). The other edits would leave
                // something still called a solid that no longer closes.
                if (type != 7) {
                  f.error = "that edit is for surface bodies, and this face is on a solid (Surface Delete Face opens a solid into one)";
                  break;
                }
                for (TopExp_Explorer sh(part, TopAbs_SHELL); sh.More(); sh.Next()) bb.Add(c, rs->Apply(sh.Current()));
              }
              if (!f.error.empty()) break;
              out = c;
              break;
            }
            case 4:
              if (faces.size() < 2) { f.error = "trim needs the surface and a tool"; break; }
              out = trimSurface(chosen.front(), faces[1], int(f.p("value")), gp_Pnt(f.p("px"), f.p("py"), f.p("pz")));
              for (std::size_t i = 1; i < chosen.size(); ++i) rest.push_back(chosen[i]);
              break;
            case 8:
              for (const auto& part : chosen) {
                ShapeUpgrade_UnifySameDomain u;
                bb.Add(c, unifySafely(part, u));
              }
              out = c;
              break;
            case 9:
              if (faces.size() < 2) { f.error = "replace face needs the face and the target"; break; }
              out = replaceFace(chosen.front(), faces[0], faces[1]);
              for (std::size_t i = 1; i < chosen.size(); ++i) rest.push_back(chosen[i]);
              break;
          }
        } catch (const Standard_Failure&) { f.error = "the surface edit failed"; }
        if (!f.error.empty()) break;
        if (out.IsNull()) { f.error = "the surface edit failed"; break; }
        cur = together(subsetOf(cur, rest), namedSurface(f.id, out));
        break;
      }
      case FeatureKind::Form: {
        Cage cage;
        if (!cageFromText(f.props["cage"], cage)) { f.error = "the form's cage is unreadable"; break; }
        // Box display: the cage itself, flat; otherwise the smooth form.
        std::vector<std::pair<TopoDS_Shape, int>> patches;
        const TopoDS_Shape shape = f.p("display") == 1.0 ? cageBoxShape(cage, &patches)
                                                         : formShape(cage, int(f.p("level", 3)), &patches);
        if (shape.IsNull()) {
          f.error = cage.closed() ? "the form does not close up into a solid - a face may fold over, or a finer smoothness is needed"
                                  : "the form could not be smoothed - a face may fold over";
          break;
        }
        // Each patch is named by the cage face it belongs to and which of
        // that face's corners it is, so picking the smooth surface picks the
        // cage face. By the patch each face WAS, followed through the sewing:
        // the order the finished shape lists its faces in is not the order
        // they were made in.
        FeatureBuilder b(f.id);
        b.setShape(shape);
        TopTools_IndexedMapOfShape inShape;
        TopExp::MapShapes(shape, TopAbs_FACE, inShape);
        for (const auto& [face, patch] : patches) {
          const int at = inShape.FindIndex(face);
          if (!at) continue;
          ElementKey k;
          k.feature = f.id; k.kind = Kind::Face; k.prov = Provenance::Primitive;
          k.seed = std::uint64_t(patch);
          b.bind(k, inShape(at));
        }
        for (int i = 1; i <= inShape.Extent(); ++i) {
          ElementKey named;
          if (b.body().keyOf(inShape(i), named)) continue;
          ElementKey k;
          k.feature = f.id; k.kind = Kind::Face; k.prov = Provenance::Primitive;
          k.seed = hashCombine(0x464F524Dull, geometricDiscriminator(inShape(i)));
          b.bind(k, inShape(i));
        }
        b.deriveLowerCells();
        Body made = b.take();
        pool.emplace_back(f.id, made);
        if (cur.isNull()) cur = made;
        break;
      }
      case FeatureKind::Import: {
        // Parsing BREP text is the slow part of a rebuild with an import in
        // it; the same text is the same shape, so it is parsed once.
        // Once per import feature, not once per text: the same file inserted
        // twice is two bodies, and from one parsed shape they were the same
        // faces twice -- the second body answered to the first one's names
        // and was given an id that nothing could aim at.
        // The body is kept with its names, not just the parsed shape: naming
        // every face of a large import is the other slow part, and the same
        // feature with the same text is the same body every time.
        static std::map<std::size_t, Body> parsed;
        const std::string& text = f.props["brep"];
        const std::size_t key = (std::hash<std::string>{}(text) ^ text.size()) + 0x9E3779B97F4A7C15ull * std::size_t(f.id);
        Body b;
        if (auto it = parsed.find(key); it != parsed.end()) b = it->second;
        else {
          TopoDS_Shape shape;
          if (!shapeFromText(text, shape)) { f.error = "the imported geometry is unreadable"; break; }
          b = nameImported(f.id, shape);
          if (parsed.size() > 32) parsed.clear();
          if (!b.isNull()) parsed[key] = b;
        }
        if (b.isNull()) { f.error = "the import has no solids or surfaces"; break; }
        pool.emplace_back(f.id, b);
        if (cur.isNull()) cur = b;
        break;
      }
      case FeatureKind::Sweep: {
        if (f.profiles.size() < 2) { f.error = "sweep needs a profile and a path"; break; }
        const Feature* pf = feature(f.profiles[0]);
        const Feature* qf = feature(f.profiles[1]);
        // The path is a sketch's curves, or it was picked from the body: then
        // the first "pathRefs" of the refs are its edges, or the one face it
        // goes round, and there is no path sketch (addSweepAlong).
        std::size_t onBody = 0;
        if (const auto it = f.props.find("pathRefs"); it != f.props.end())
          onBody = std::min(f.refs.size(), std::size_t(std::strtoul(it->second.c_str(), nullptr, 10)));
        if (!pf || !pf->sketch || (!onBody && (!qf || !qf->sketch))) {
          f.error = "sweep's profile or path sketch is gone"; break;
        }
        auto profs = profilesOf(*pf->sketch, sketchPlane(f.profiles[0]));
        if (profs.empty()) { f.error = "the profile sketch has no closed loop"; break; }
        auto entityIds = [](const std::string& csv) {
          std::vector<sketch::EntityId> out;
          for (FeatureId v : idList(csv)) out.push_back(sketch::EntityId(v));
          return out;
        };
        TopoDS_Wire path;
        if (!onBody) {
          const auto onlyIds = entityIds(f.props["pathCurves"]);
          path = pathOf(*qf->sketch, sketchPlane(f.profiles[1]), onlyIds.empty() ? nullptr : &onlyIds);
          if (path.IsNull()) { f.error = "the path sketch has no curve to sweep along - or the curves picked do not join into one path"; break; }
          // Extent: only so far along the path.
          if (const double ext = f.p("extent", 1); ext < 1 - 1e-12) {
            path = trimWire(path, ext);
            if (path.IsNull()) { f.error = "the sweep's extent leaves no path"; break; }
          }
        }
        TopoDS_Wire guide;
        if (f.profiles.size() > 2) {
          const Feature* gf = feature(f.profiles[2]);
          if (!gf || !gf->sketch) { f.error = "the guide rail's sketch is gone"; break; }
          const auto gids = entityIds(f.props["guideCurves"]);
          guide = pathOf(*gf->sketch, sketchPlane(f.profiles[2]), gids.empty() ? nullptr : &gids);
          if (guide.IsNull()) { f.error = "the guide rail has no curve"; break; }
        }
        if (!followProfiles(f, profs, pf->sketch.get())) { f.error = "the profile this was made from is no longer in the sketch"; rep.lostRefs++; break; }
        const std::vector<int> pieces = pickedProfiles(f, profs.size());
        TopoDS_Face surface;
        if (onBody) {
          // The path as the body has it NOW, at this place in the timeline:
          // found again by name, so it is wherever the body has put it.
          if (pieces.empty()) { f.error = "the profile this was made from is no longer in the sketch"; break; }
          const Profile& first = profs[std::size_t(pieces.front())];
          const BodyPath found = pathOnBody(cur, std::vector<ElementKey>(f.refs.begin(), f.refs.begin() + std::ptrdiff_t(onBody)), &first);
          if (found.conf > f.lastResolve) f.lastResolve = found.conf;
          if (found.wire.IsNull()) { f.error = found.why; if (found.lost) rep.lostRefs++; break; }
          if (found.conf == Confidence::Ambiguous) rep.ambiguousRefs++;
          // From the profile: an open path starts at the end the profile is
          // at, and where the start matters to a closed one -- it stops part
          // of the way round, or the profile grows or turns as it goes -- it
          // starts where the profile stands.
          const double ext = f.p("extent", 1);
          const bool part = ext < 1 - 1e-12;
          path = pathFrom(found.wire, first, part || std::fabs(f.p("scale", 1) - 1) > 1e-12 || std::fabs(f.p("twist")) > 1e-12,
                          part, f.p("flip") != 0.0);
          if (part) {
            path = trimWire(path, ext, true);
            if (path.IsNull()) { f.error = "the sweep's extent leaves no path"; break; }
          }
          // A profile has to face along its path. One drawn in the plane the
          // path runs in has nothing to sweep, and the kernel, asked anyway,
          // turns it over and sweeps something else.
          if (!crossesProfile(path, first)) {
            f.error = "the profile lies along the path where the sweep starts - draw it across the path, on a plane the path passes through";
            break;
          }
          // A face picked as the path is also what the profile is held to,
          // unless a guide surface was picked to hold it instead.
          surface = found.around;
        }
        if (f.refs.size() > onBody) {
          if (cur.isNull()) { f.error = "the guide surface is gone"; break; }
          Resolved g = cur.resolve(f.refs[onBody]);
          if (g.conf == Confidence::Lost || g.shapes.empty()) { f.error = "the guide surface is gone"; rep.lostRefs++; break; }
          surface = TopoDS::Face(g.one());
        }
        // The region picked: all its pieces, once a line has been drawn
        // across it, swept one by one and joined.
        Body r;
        // (A twist is not applied where a face holds the profile.)
        const bool plain = guide.IsNull() && std::fabs(f.p("scale", 1) - 1) < 1e-12 && (std::fabs(f.p("twist")) < 1e-12 || !surface.IsNull());
        for (std::size_t pi = 0; pi < pieces.size(); ++pi) {
          const FeatureId as = pi == 0 ? f.id : f.id * 1000 + 2;
          Body one = sweepEx(as, profs[std::size_t(pieces[pi])], path, f.p("frenet") != 0.0, guide,
                             f.p("scale", 1), f.p("twist"), surface, f.p("railScale") != 0.0);
          // Edges and faces of a body meet at corners of every kind, and the
          // kernel cannot turn all of them in one go: then a leg at a time.
          if (one.isNull() && onBody && plain) one = sweepByLegs(as, profs[std::size_t(pieces[pi])], path, f.p("frenet") != 0.0, surface);
          if (one.isNull()) { r = Body(); break; }
          r = r.isNull() ? one : fuse(f.id, r, one);
          if (r.isNull()) break;
        }
        if (r.isNull()) {
          f.error = "sweep failed - the path may turn tighter than the profile";
          // Along a path picked from the body the path itself often says why.
          if (onBody)
            if (const std::string why = whySweepFailed(path, f.p("scale", 1), surface.IsNull() ? f.p("twist") : 0.0); !why.empty()) f.error = why;
          break;
        }
        if (cur.isNull()) { cur = r; break; }
        const int op = int(f.p("op", 1));
        if (op == 0) { cur = together(cur, r); break; }
        Body merged = op == 2 ? cut(f.id, cur, r) : op == 3 ? common(f.id, cur, r) : fuse(f.id, cur, r);
        if (merged.isNull()) { f.error = "sweep could not be combined"; break; }
        if (onBody && op == 1) {
          // Joined, a sweep that meets the body makes no more bodies than
          // there were. As many as went in means it only touches the body it
          // was drawn on, or stands clear of it: nothing was joined, and
          // saying it had been leaves two bodies that look like one.
          auto solidsIn = [](const TopoDS_Shape& s) { int n = 0; for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) ++n; return n; };
          if (solidsIn(merged.shape()) >= solidsIn(cur.shape()) + solidsIn(r.shape())) {
            f.error = "the sweep does not join the body - it only touches it, or stands clear; draw the profile overlapping the body, or make the sweep a New Body";
            break;
          }
        }
        cur = merged;
        break;
      }
      case FeatureKind::Coil: {
        // One turn has to clear the next. A section taller than the pitch
        // sweeps a solid that passes through itself, which no check on the
        // result catches and every later operation chokes on.
        if (f.p("turns") > 1.0 + 1e-9 && std::fabs(f.p("pitch")) < 2 * f.p("wire") - 1e-9) {
          f.error = "the coil's turns run into each other - its section is larger than its pitch";
          break;
        }
        Body b = coilEx(f.id, gp_Ax2(f.axisOrigin, f.axisDir), f.p("r"), f.p("pitch"),
                        f.p("turns"), f.p("wire"), int(f.p("section")), int(f.p("position")),
                        f.p("spiral") != 0.0, f.p("taper"));
        if (b.isNull()) { f.error = "coil failed"; break; }
        pool.emplace_back(f.id, b);
        // The first solid in a document IS the document. Pooling it without
        // this leaves an empty body and a feature that looks like it worked.
        if (cur.isNull()) cur = b;
        break;
      }
      case FeatureKind::Pipe: {
        if (f.profiles.empty()) { f.error = "pipe needs a path sketch"; break; }
        const Feature* qf = feature(f.profiles[0]);
        if (!qf || !qf->sketch) { f.error = "the path sketch is gone"; break; }
        const TopoDS_Wire path = pathOf(*qf->sketch, sketchPlane(f.profiles[0]));
        if (path.IsNull()) { f.error = "the path sketch has no curve to follow"; break; }
        Body r = pipe(f.id, path, f.p("outer"), f.p("inner"));
        if (r.isNull()) { f.error = "pipe failed - check the radii"; break; }
        if (cur.isNull()) { cur = r; break; }
        const int op = int(f.p("op", 1));
        Body merged = op == 2 ? cut(f.id, cur, r) : fuse(f.id, cur, r);
        if (merged.isNull()) { f.error = "pipe could not be combined"; break; }
        cur = merged;
        break;
      }
      case FeatureKind::Draft: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        if (f.refs.empty()) { f.error = "draft needs faces to taper"; break; }
        Confidence worst = Confidence::Exact;
        for (const auto& k : f.refs) {
          Resolved rr = cur.resolve(k);
          if (rr.conf == Confidence::Lost) worst = Confidence::Lost;
          else if (rr.conf == Confidence::Ambiguous && worst != Confidence::Lost)
            worst = Confidence::Ambiguous;
        }
        f.lastResolve = worst;
        if (worst == Confidence::Lost) { f.error = "a face to draft is gone"; rep.lostRefs++; break; }
        if (worst == Confidence::Ambiguous) rep.ambiguousRefs++;
        std::optional<gp_Pln> fixed;
        if (f.p("fixed") != 0.0) fixed = gp_Pln(f.planeOrigin, f.planeNormal);
        std::string why;
        Body r = (f.p("parting") != 0.0 && fixed) ? draftParting(f.id, cur, f.refs, f.p("angle"), f.axisDir, *fixed,
                                                                         f.p("angle2", f.p("angle")))
                                                  : draftFaces(f.id, cur, f.refs, f.p("angle"), f.axisDir, fixed ? &*fixed : nullptr, &why);
        if (r.isNull()) { f.error = why.empty() ? "draft failed - the angle may be too steep for that face" : why; break; }
        cur = r;
        break;
      }
      case FeatureKind::Scale: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        Body r = scaleBody(f.id, cur, f.p("sx", 1), f.p("sy", 1), f.p("sz", 1), f.axisOrigin);
        if (r.isNull()) { f.error = "scale failed"; break; }
        cur = r;
        break;
      }
      case FeatureKind::SplitBody: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        Body r;
        if (!f.refs.empty()) {
          Resolved rr = cur.resolve(f.refs.front());
          f.lastResolve = rr.conf;
          if (rr.conf == Confidence::Lost || rr.shapes.empty()) { f.error = "the splitting face is gone"; rep.lostRefs++; break; }
          TopoDS_Shape tool = rr.one();
          // A flat face splits like the plane it lies in: far past its edges.
          try {
            BRepAdaptor_Surface su(TopoDS::Face(tool));
            if (su.GetType() == GeomAbs_Plane) {
              Bnd_Box bb;
              BRepBndLib::Add(cur.shape(), bb);
              const double big = bb.IsVoid() ? 1e4 : 4 * std::sqrt(bb.SquareExtent()) + 10;
              // Round the middle of the model, not round wherever the
              // plane's own origin is (a cap keeps its sketch's origin,
              // which can be a long way from the part).
              double mu = 0, mv = 0;
              if (!bb.IsVoid()) {
                Standard_Real x0, y0, z0, x1, y1, z1;
                bb.Get(x0, y0, z0, x1, y1, z1);
                const gp_Pln pl = su.Plane();
                const gp_Vec to(pl.Location(), gp_Pnt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2));
                mu = to.Dot(gp_Vec(pl.Position().XDirection()));
                mv = to.Dot(gp_Vec(pl.Position().YDirection()));
              }
              tool = BRepBuilderAPI_MakeFace(su.Plane(), mu - big, mu + big, mv - big, mv + big).Face();
            }
          } catch (const Standard_Failure&) {}
          // The tool's own body is not cut by itself.
          std::vector<TopoDS_Shape> others, owner;
          const auto parts = bodyParts(cur);
          for (const auto& [bid, shape] : parts) {
            TopTools_IndexedMapOfShape mine;
            TopExp::MapShapes(shape, TopAbs_FACE, mine);
            (mine.Contains(rr.one()) && parts.size() > 1 ? owner : others).push_back(shape);
          }
          Body pieces = splitByShape(f.id, subsetOf(cur, others), tool, true, gp_Pnt());
          if (!pieces.isNull() && f.p("both", 1.0) == 0.0) {
            // One side only: the pieces behind the face -- the side its own
            // material is on -- as a plane keeps the half behind it. A piece
            // is on the side its middle is on.
            try {
              const TopoDS_Face tf = TopoDS::Face(rr.one());
              const Handle(Geom_Surface) surf = BRep_Tool::Surface(tf);
              std::vector<TopoDS_Shape> behind;
              std::size_t all = 0;
              for (const auto& [bid, shape] : bodyParts(pieces)) {
                ++all;
                GProp_GProps g;
                if (shape.ShapeType() == TopAbs_SOLID) BRepGProp::VolumeProperties(shape, g);
                else BRepGProp::SurfaceProperties(shape, g);
                const gp_Pnt mid = g.CentreOfMass();
                GeomAPI_ProjectPointOnSurf foot(mid, surf);
                if (foot.NbPoints() < 1) { behind.push_back(shape); continue; }
                double fu = 0, fv = 0;
                foot.LowerDistanceParameters(fu, fv);
                GeomLProp_SLProps at(surf, fu, fv, 1, 1e-7);
                if (!at.IsNormalDefined()) { behind.push_back(shape); continue; }
                gp_Dir out = at.Normal();
                if (tf.Orientation() == TopAbs_REVERSED) out.Reverse();
                if (gp_Vec(foot.NearestPoint(), mid).Dot(gp_Vec(out)) < 0) behind.push_back(shape);
              }
              // Nothing behind it, or everything: the face did not part them.
              if (!behind.empty() && behind.size() < all) pieces = subsetOf(pieces, behind);
            } catch (const Standard_Failure&) {}
          }
          if (!pieces.isNull()) r = together(subsetOf(cur, owner), pieces);
        } else {
          r = splitBody(f.id, cur, gp_Pln(f.axisOrigin, f.axisDir), f.p("both") != 0.0);
        }
        if (r.isNull()) { f.error = "split failed - the plane may miss the body"; break; }
        // A split that parts nothing is not a split: left in the timeline it
        // was a feature that did nothing and said it had worked.
        if (f.p("both", 1.0) != 0.0 ? bodyParts(r).size() <= bodyParts(cur).size()
                                    : std::fabs(r.volume() - cur.volume()) <= 1e-9 * std::max(1.0, cur.volume())) {
          f.error = "that does not cut through the body - there is nothing to split";
          break;
        }
        cur = r;
        break;
      }
      case FeatureKind::Thicken: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        Body r = thickenBody(f.id, cur, f.p("t"));
        if (r.isNull()) { f.error = "thicken failed at that thickness"; break; }
        cur = r;
        break;
      }
      case FeatureKind::Intersect: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        const auto toolId = FeatureId(f.p("tool"));
        const Body* tool = nullptr;
        for (const auto& pr : pool) if (pr.first == toolId) tool = &pr.second;
        if (!tool) { f.error = "the tool body is gone"; break; }
        Body r = common(f.id, cur, *tool);
        if (r.isNull()) { f.error = "intersect produced nothing - the bodies may not overlap"; break; }
        cur = r;
        break;
      }
      case FeatureKind::Sphere: {
        Body b = makeSphere(f.id, gp_Pnt(f.p("x"), f.p("y"), f.p("z")), f.p("r"));
        if (b.isNull()) { f.error = "sphere failed"; break; }
        pool.emplace_back(f.id, b);
        // The first solid in a document IS the document. Pooling it without
        // this leaves an empty body and a feature that looks like it worked.
        if (cur.isNull()) cur = b;
        break;
      }
      case FeatureKind::Torus: {
        Body b = makeTorus(f.id, gp_Pnt(f.p("x"), f.p("y"), f.p("z")),
                           f.p("R"), f.p("r"), f.axisDir);
        if (b.isNull()) { f.error = "torus failed - the tube must be smaller than the ring"; break; }
        pool.emplace_back(f.id, b);
        // The first solid in a document IS the document. Pooling it without
        // this leaves an empty body and a feature that looks like it worked.
        if (cur.isNull()) cur = b;
        break;
      }
      case FeatureKind::Cone: {
        Body b = makeCone(f.id,
                          gp_Ax2(gp_Pnt(f.p("x"), f.p("y"), f.p("z")), f.axisDir),
                          f.p("r1"), f.p("r2"), f.p("h"));
        if (b.isNull()) { f.error = "cone failed"; break; }
        pool.emplace_back(f.id, b);
        // The first solid in a document IS the document. Pooling it without
        // this leaves an empty body and a feature that looks like it worked.
        if (cur.isNull()) cur = b;
        break;
      }
      case FeatureKind::Wedge: {
        Body b = makeWedge(f.id, f.p("dx"), f.p("dy"), f.p("dz"), f.p("tx"));
        if (b.isNull()) { f.error = "wedge failed"; break; }
        pool.emplace_back(f.id, b);
        // The first solid in a document IS the document. Pooling it without
        // this leaves an empty body and a feature that looks like it worked.
        if (cur.isNull()) cur = b;
        break;
      }
      case FeatureKind::Move: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        gp_Trsf t;
        t.SetTranslation(gp_Vec(f.p("dx"), f.p("dy"), f.p("dz")));
        if (std::fabs(f.p("angle")) > 1e-12) {
          gp_Trsf rot;
          rot.SetRotation(gp_Ax1(gp_Pnt(f.p("ox"), f.p("oy"), f.p("oz")), f.axisDir), f.p("angle"));
          t = t * rot;     // rotate about the pivot, then move
        }
        // A copy is a NEW body beside the original, as Create Copy is in
        // Fusion; a plain move keeps every face's name.
        Body r = f.p("copy") != 0.0 ? transformBody(f.id, cur, t, true)
               : std::fabs(f.p("angle")) > 1e-12 ? transformBody(f.id, cur, t, false)
               : moveBody(f.id, cur, gp_Vec(f.p("dx"), f.p("dy"), f.p("dz")), false);
        if (r.isNull()) { f.error = "move failed"; break; }
        cur = r;
        break;
      }
      case FeatureKind::OffsetFace: {
        if (cur.isNull()) { f.error = "no base body"; break; }
        if (f.refs.empty()) { f.error = "no face reference"; break; }
        // Resolve the stored generative name against the CURRENT body.
        Resolved rr = cur.resolve(f.refs.front());
        f.lastResolve = rr.conf;
        if (rr.conf == Confidence::Lost)      { f.error = "face reference lost"; rep.lostRefs++; break; }
        if (rr.conf == Confidence::Ambiguous) {
          rep.ambiguousRefs++;
          if (rr.shapes.size() > 1) { f.error = severalPieces("the face to move", rr.shapes.size()); break; }
        }
        std::string why;
        Body r = onBodyOf(f.refs.front(), [&](const Body& b) { return offsetFace(f.id, b, f.refs.front(), f.p("d"), &why); });
        if (r.isNull()) { f.error = why.empty() ? "offset failed" : why; break; }
        cur = r;
        break;
      }
    }
      if (targeted && f.error.empty()) cur = together(untouched, cur);
      if (f.error.empty()) { stateBefore[f.id] = curBefore; stateAfter[f.id] = cur; }
      // A primitive that no boolean consumes is a body in its own right. It
      // was pooled above and, when a body already existed, shown nowhere.
      if (f.error.empty() && pool.size() > poolBefore && !consumedLater(i, f.id)) {
        if (!hadBody) { if (cur.isNull()) cur = pool.back().second; }
        else if (cur.shape().IsSame(curBefore.shape()))
          cur = together(cur, pool.back().second);
      }
      // Bodies are separate things, whatever the kernel made of two of them
      // that touch.
      if (f.error.empty() && !cur.isNull()) cur = independentBodies(f.id, curBefore, cur);
      // And each is a body: not inside out, not without end. The kernel can
      // hand either back as done and valid, and what is built on it next goes
      // wrong in ways that have nothing to do with what was asked for.
      if (f.error.empty() && !cur.isNull()) {
        const std::string wrong = notABody(curBefore.isNull() ? TopoDS_Shape() : curBefore.shape(), cur.shape());
        if (!wrong.empty()) f.error = wrong + " - this could not be built as asked";
      }
      gWatchdog.disarm();
      // Interrupted, even if OCCT then handed something back: not trusted.
      if (Watchdog::expired) f.error = "the modelling kernel took too long on this and was stopped";
    } catch (const Standard_Failure& e) {
      // OCCT raises rather than returning status in many paths. A feature is
      // never allowed to propagate: it reports and the transaction rolls back.
      gWatchdog.disarm();
      // Some of what the kernel raises carries no words at all, and a feature
      // with an empty error is a feature that built: it must have some.
      const char* said = e.GetMessageString();
      f.error = said && *said ? said : "the modelling kernel could not build this";
    } catch (const std::exception& e) {
      gWatchdog.disarm();
      f.error = e.what() && *e.what() ? e.what() : "this could not be built";
    } catch (...) {
      gWatchdog.disarm();
      f.error = "unknown kernel failure";
    }

    if (!f.error.empty()) {
      rep.ok = false; rep.error = f.error; rep.failedAt = f.id;
      return rep;
    }
    // (Whatever the step made of the exact shape, the mesh bodies go with it.)
    cur.setMeshes(std::move(meshes));
  }

  // The state after the last step: where a rebuild with one more step starts.
  myCache.before.push_back(StepState{cur, pool, vars, sketchNames, myAngleVars});
  myBody = cur;
  myVars = vars;
  rep.ok = true;
  // Where the parts stand, on top of the body as it now is. Every time: a
  // fit is never one of the steps built above.
  evaluateFits();

  // A body has a name of its own from the moment it exists: the next "BodyN"
  // not yet given out, kept with the design. (Worked out afresh from a body's
  // place in the list, names swapped between bodies whenever one of them was
  // edited, and every later body was renamed when one was removed.)
  if (!myInPreview && !myBody.isNull()) {
    int given = 0;
    for (const auto& [key, value] : myProps) {
      if (key.rfind("body.", 0) != 0 || value.rfind("Body", 0) != 0 || value.size() <= 4) continue;
      if (value.find_first_not_of("0123456789", 4) != std::string::npos) continue;
      given = std::max(given, int(numberOr(value.substr(4), 0)));
    }
    for (const auto& [id, shape] : bodyParts(myBody)) {
      std::string& name = myProps["body." + std::to_string(id)];
      if (name.empty()) name = "Body" + std::to_string(++given);
    }
  }
  // A mesh body likewise, as the next "MeshN".
  if (!myInPreview && !myBody.meshes().empty()) {
    int given = 0;
    for (const auto& [key, value] : myProps) {
      if (key.rfind("body.", 0) != 0 || value.rfind("Mesh", 0) != 0 || value.size() <= 4) continue;
      if (value.find_first_not_of("0123456789", 4) != std::string::npos) continue;
      given = std::max(given, int(numberOr(value.substr(4), 0)));
    }
    for (const auto& [id, part] : myBody.meshes()) {
      std::string& name = myProps["body." + std::to_string(id)];
      if (name.empty()) name = "Mesh" + std::to_string(++given);
    }
  }

  // A direct edit followed by recompute() -- rather than a transact() -- is a
  // legitimate scripting style. Re-baseline so undo returns to THIS state
  // instead of to whatever the stack last saw, which would otherwise unwind
  // work the caller never put on the stack.
  if (rebaseline && !myInTransaction && !myInPreview && !myUndo.empty() && myUndoAt > 0)
    myUndo[myUndoAt - 1] = capture(myUndo[myUndoAt - 1].label);

  return rep;
  };   // steps

  myViaRunner = viaRunner;
  BuildEvent whole;
  whole.kind = BuildEvent::Begin;
  whole.doc = this; whole.index = start; whole.upTo = upTo; whole.viaRunner = viaRunner;
  tellBuild(whole);
  // Said to have ended however it ends.
  struct Ended {
    BuildEvent& ev;
    ~Ended() { ev.kind = BuildEvent::End; ev.index = ev.upTo; tellBuild(ev); }
  } ended{whole};
  if (!viaRunner) return steps();
  // On whatever thread the runner has for it; back here when it is done. What
  // it throws is thrown here, as if it had been run here.
  RecomputeReport out;
  bool ran = false;
  std::exception_ptr thrown;
  gBuildRunner([&] {
    ran = true;
    try { out = steps(); } catch (...) { thrown = std::current_exception(); }
  });
  if (thrown) std::rethrow_exception(thrown);
  // A runner that did not run it: it is run all the same.
  if (!ran) return steps();
  return out;
}

// ---------------------------------------------------------- transactions

Document::Snapshot Document::capture(const std::string& label) const {
  Snapshot snap{label, myFeatures, myMarker, myNextId, myProps, myUserParams, {}, myVars, myAngleVars};
  for (const auto& f : myFeatures)
    if (f.sketch) snap.sketches.emplace_back(f.id, f.sketch->captureState());
  return snap;
}
void Document::restore(const Snapshot& s) {
  myFeatures = s.features; myMarker = s.marker; myNextId = s.nextId;
  myProps = s.props;
  myUserParams = s.userParams;
  myVars = s.vars;
  myAngleVars = s.angleVars;
  // The drawings, not just the list of them. The Sketch objects are shared
  // with the snapshot's own feature list, so they are still alive to restore
  // into.
  for (const auto& kv : s.sketches)
    for (auto& f : myFeatures)
      if (f.id == kv.first && f.sketch) { f.sketch->restoreState(kv.second); break; }
}

RecomputeReport Document::transact(const std::string& label,
                                   const std::function<void()>& edit) {
  // One inside another is part of the outer one: it is the outer that
  // rebuilds, and commits or puts everything back. (Committed on its own, the
  // inner step stayed on the undo stack when the outer was refused.)
  // (Before anything else -- before the edit of one inside another is run,
  // too: the rebuild that is running may be that outer one's.)
  if (refusedWhileBuilding("an edit")) {
    RecomputeReport busy;
    busy.ok = false;
    busy.error = "Building";
    return busy;
  }
  if (myInTransaction) {
    edit();
    RecomputeReport inner;
    inner.ok = true;
    return inner;
  }
  if (myInPreview) endPreview();
  Snapshot before = capture(label);
  const Body beforeBody = myBody;
  const std::size_t countBefore = myFeatures.size();

  myInTransaction = true;
  // An edit that throws has changed nothing: the document goes back to how
  // it was, and the caller is told why.
  std::string threw;
  try { edit(); }
  catch (const Standard_Failure& e) { threw = e.GetMessageString() && *e.GetMessageString() ? e.GetMessageString() : "the modelling kernel refused this"; }
  catch (const std::exception& e) { threw = e.what() && *e.what() ? e.what() : "the edit failed"; }
  catch (...) { threw = "the edit failed"; }
  if (!threw.empty()) {
    myInTransaction = false;
    restore(before);
    myBody = beforeBody;
    evaluateFits();
    RecomputeReport failed;
    failed.ok = false;
    failed.error = threw;
    return failed;
  }
  // With the timeline rolled back, new features go in AT THE MARKER, which is
  // where the user is looking. Appending them past it would add a feature
  // that the marker then excludes from the build -- a command that reports
  // success and changes nothing on screen.
  if (myMarker && myMarker < countBefore && myFeatures.size() > countBefore) {
    const std::size_t added = myFeatures.size() - countBefore;
    std::rotate(myFeatures.begin() + std::ptrdiff_t(myMarker),
                myFeatures.begin() + std::ptrdiff_t(countBefore), myFeatures.end());
    myMarker += added;
  }
  RecomputeReport rep = recompute();
  myInTransaction = false;

  if (!rep.ok) {
    // The document is restored exactly as it was. "The sketch is unchanged"
    // is only writable in an error message because this makes it true.
    restore(before);
    myBody = beforeBody;
    evaluateFits();
    return rep;
  }

  // Commit: truncate any redo branch, push the new state.
  myUndo.resize(myUndoAt);
  myUndo.push_back(capture(label));
  myUndoAt = myUndo.size();
  if (gAfterEdit) gAfterEdit(*this, label);
  return rep;
}

void Document::transactNotes(const std::string& label, const std::function<void()>& edit) {
  // Inside a transaction it is part of that one, which rebuilds anyway.
  if (refusedWhileBuilding("a note")) return;
  if (myInTransaction) { edit(); return; }
  if (myInPreview) endPreview();
  const auto before = myProps;
  try { edit(); }
  catch (...) { myProps = before; return; }
  if (myProps == before) return;                 // nothing changed: nothing to undo
  ++myRevision;                                  // the design has changed all the same (autosave goes by this)
  myUndo.resize(myUndoAt);
  myUndo.push_back(capture(label));
  myUndo.back().notesOnly = true;
  myUndoAt = myUndo.size();
}

std::function<void(const Document&, const std::string&)> Document::gAfterEdit;
void Document::watchEdits(std::function<void(const Document&, const std::string&)> each) { gAfterEdit = std::move(each); }

RecomputeReport Document::beginPreview(const std::function<void()>& edit) {
  if (refusedWhileBuilding("a preview")) {
    RecomputeReport busy;
    busy.ok = false;
    busy.error = "Building";
    return busy;
  }
  if (myInPreview) endPreview();
  myPreviewBase = capture("preview");
  myPreviewBody = myBody;
  myInPreview = true;
  const std::size_t countBefore = myFeatures.size();
  try { edit(); }
  catch (...) {
    // A preview that could not even be set up shows the model as it was.
    restore(myPreviewBase);
    myBody = myPreviewBody;
    evaluateFits();
    RecomputeReport failed;
    failed.ok = false;
    failed.error = "that could not be previewed";
    return failed;
  }
  if (myMarker && myMarker < countBefore && myFeatures.size() > countBefore) {
    const std::size_t added = myFeatures.size() - countBefore;
    std::rotate(myFeatures.begin() + std::ptrdiff_t(myMarker),
                myFeatures.begin() + std::ptrdiff_t(countBefore), myFeatures.end());
    myMarker += added;
  }
  RecomputeReport rep = recompute();
  // A preview that does not build shows the model as it was, not half of it.
  if (!rep.ok) { myBody = myPreviewBody; evaluateFits(); }
  return rep;
}

void Document::endPreview() {
  if (!myInPreview) return;
  if (refusedWhileBuilding("ending a preview")) return;
  restore(myPreviewBase);
  myBody = myPreviewBody;
  evaluateFits();
  myInPreview = false;
  myPreviewBase = Snapshot{};
  myPreviewBody = Body();
}

// ------------------------------------------------------------------ bodies

std::vector<Document::BodyInfo> Document::bodies() const {
  std::vector<BodyInfo> out;
  for (const auto& [id, shape] : bodyParts(myBody)) {
    BodyInfo b;
    b.shape = shape;
    b.solid = shape.ShapeType() == TopAbs_SOLID;
    b.id = id;
    // Two bodies from one feature (a split, a pattern) keep distinct names.
    int dup = 0;
    for (const auto& o : out) if (o.id == id) dup++;
    const std::string stored = prop("body." + std::to_string(id) + (dup ? "." + std::to_string(dup) : ""));
    b.name = !stored.empty() ? stored : "Body" + std::to_string(out.size() + 1);
    out.push_back(b);
  }
  // The mesh bodies after them, each by the faces it is drawn by.
  for (const auto& [id, part] : myBody.meshes()) {
    BodyInfo b;
    b.id = id;
    b.shape = part.shown;
    b.solid = false;
    b.mesh = true;
    const std::string stored = prop("body." + std::to_string(id));
    b.name = !stored.empty() ? stored : "Mesh" + std::to_string(id);
    out.push_back(b);
  }
  return out;
}

// --------------------------------------------------------- user parameters

std::string Document::evaluateUserParameters(std::map<std::string, double>& vars) {
  sketch::setLengthUnit(unitScale(units()));
  myAngleVars.clear();
  for (const auto& q : myUserParams) if (q.isAngle) myAngleVars.insert(q.name);
  // Dependency order by repeated passes: a parameter is evaluated once every
  // name it mentions has a value. Whatever is left when a pass makes no
  // progress is either a cycle or refers to something that does not exist.
  std::vector<bool> done(myUserParams.size(), false);
  std::size_t remaining = myUserParams.size();
  while (remaining) {
    bool progressed = false;
    for (std::size_t i = 0; i < myUserParams.size(); ++i) {
      if (done[i]) continue;
      Parameter& q = myUserParams[i];
      if (q.expression.empty()) { vars[q.name] = q.value; done[i] = true; --remaining; progressed = true; continue; }
      bool ready = true;
      for (const auto& n : sketch::expressionNames(q.expression))
        if (!vars.count(n)) { ready = false; break; }
      if (!ready) continue;
      double v = 0; std::string err;
      if (!sketch::evalExpression(q.expression, vars, v, &err, !q.isAngle, &myAngleVars))
        return "parameter " + q.name + ": " + err;
      q.value = v;
      vars[q.name] = v;
      done[i] = true; --remaining; progressed = true;
    }
    if (!progressed) {
      for (std::size_t i = 0; i < myUserParams.size(); ++i)
        if (!done[i]) {
          for (const auto& n : sketch::expressionNames(myUserParams[i].expression)) {
            bool known = false;
            for (const auto& q : myUserParams) if (q.name == n) known = true;
            if (!known) return "parameter " + myUserParams[i].name + ": unknown name '" + n + "'";
          }
          return "parameter " + myUserParams[i].name + " depends on itself";
        }
    }
  }
  return {};
}

std::string Document::setUserParameter(const std::string& name, const std::string& expression) {
  if (name.empty() || !(std::isalpha((unsigned char)name[0]) || name[0] == '_'))
    return "a parameter name starts with a letter";
  for (char ch : name)
    if (!(std::isalnum((unsigned char)ch) || ch == '_'))
      return "a parameter name is letters, digits and underscores";
  // A parameter's value is worked out in the design's unit, whichever
  // document was rebuilt last.
  sketch::setLengthUnit(unitScale(units()));
  const std::vector<Parameter> was = myUserParams;
  Parameter* q = nullptr;
  for (auto& u : myUserParams) if (u.name == name) q = &u;
  // Accepted, a parameter called m or rad or min could never be used: an
  // expression reads the word as the unit or the function. (One that a
  // design already has, from before this was checked, can still be changed.)
  if (!q && sketch::isReservedName(name)) return "'" + name + "' is a unit or a function in expressions - choose another name";
  if (!q) { myUserParams.push_back({name, 0, {}, false}); q = &myUserParams.back(); }
  double v = 0;
  if (sketch::isPlainNumber(expression, v)) { q->value = q->isAngle ? v : v * unitScale(units()); q->expression.clear(); }
  else q->expression = expression;
  std::map<std::string, double> vars;
  const std::string err = evaluateUserParameters(vars);
  if (!err.empty()) { myUserParams = was; return err; }
  return {};
}

bool Document::removeUserParameter(const std::string& name) {
  for (auto it = myUserParams.begin(); it != myUserParams.end(); ++it)
    if (it->name == name) { myUserParams.erase(it); return true; }
  return false;
}

std::string Document::setParamExpression(FeatureId id, const std::string& param,
                                         const std::string& expression) {
  Feature* f = feature(id);
  if (!f) return "no such feature";
  sketch::setLengthUnit(unitScale(units()));      // this document's unit, whichever was rebuilt last
  for (auto& q : f->params) {
    if (q.name != param) continue;
    double v = 0;
    if (expression.empty()) { q.expression.clear(); return {}; }
    const bool bare = q.plain || bareNumber(q.name);
    if (sketch::isPlainNumber(expression, v)) {
      q.value = q.isAngle ? v * M_PI / 180.0 : bare ? v : v * unitScale(units());
      q.expression.clear();
      return {};
    }
    std::string err;
    if (!sketch::evalExpression(expression, myVars, v, &err, !q.isAngle && !bare, &myAngleVars)) {
      // A parameter made a moment ago, in this same edit, is not among the
      // names the last rebuild left: work the parameters out as they are now
      // and try once more before saying the name is unknown.
      std::map<std::string, double> now = myVars;
      const std::set<std::string> angles = myAngleVars;
      const bool known = evaluateUserParameters(now).empty();
      myAngleVars.insert(angles.begin(), angles.end());
      std::string again;
      if (!known || !sketch::evalExpression(expression, now, v, &again, !q.isAngle && !bare, &myAngleVars)) return err;
    }
    q.expression = expression;
    q.value = q.isAngle ? v * M_PI / 180.0 : v;
    return {};
  }
  return "no such parameter";
}

// --------------------------------------------------------- timeline editing

std::size_t Document::indexOf(FeatureId id) const {
  for (std::size_t i = 0; i < myFeatures.size(); ++i)
    if (myFeatures[i].id == id) return i;
  return myFeatures.size();
}

std::vector<FeatureId> Document::dependents(FeatureId id) const {
  std::vector<FeatureId> out;
  // A body after the first that one step leaves -- the far pieces of a split,
  // of a mesh taken apart -- answers to the step's id with a count on top
  // (bodyParts): a step aimed at one of those is built on that step too.
  // (It was not, and deleting the step was refused for the step left aimed
  // at a body that was gone.)
  auto itsBody = [&](FeatureId body) {
    return body == id || (body >> 20 != 0 && (body & ((FeatureId(1) << 20) - 1)) == id);
  };
  auto listed = [&](const Feature& f, const char* prop) {
    auto it = f.props.find(prop);
    if (it == f.props.end()) return false;
    const auto ids = idList(it->second);
    return std::any_of(ids.begin(), ids.end(), itsBody);
  };
  for (const auto& f : myFeatures) {
    if (f.id == id) continue;
    bool uses = f.profileOf == id;
    for (FeatureId p : f.profiles) if (p == id) uses = true;
    if ((f.kind == FeatureKind::Cut || f.kind == FeatureKind::Fuse ||
         f.kind == FeatureKind::Intersect) && static_cast<FeatureId>(f.p("tool")) == id)
      uses = true;
    // A face is named by the feature that made it. An edge or a vertex is
    // not -- it is named by the faces it lies between -- so for those it is
    // what the reference came to rest on at the last rebuild that counts.
    for (const auto& k : f.refs)
      if ((k.kind == Kind::Face || k.prov != Provenance::Derived) && k.feature == id) uses = true;
    if (std::find(f.uses.begin(), f.uses.end(), id) != f.uses.end()) uses = true;
    if (f.hasPlaneFace && f.planeFace.feature == id) uses = true;
    // Bodies and features named in a list: the tools of a combine, the
    // features a pattern repeats, the bodies a move or a mirror is aimed at.
    if (listed(f, "features") || listed(f, "tools") || listed(f, "bodies")) uses = true;
    if (auto it = f.props.find("target"); it != f.props.end() && !it->second.empty() &&
        itsBody(FeatureId(std::strtoull(it->second.c_str(), nullptr, 10)))) uses = true;
    if (uses) out.push_back(f.id);
  }
  return out;
}

FeatureId Document::makerOf(const ElementKey& k) const {
  if (k.kind == Kind::Face || k.prov != Provenance::Derived) return k.feature;
  const Body& b = body();
  if (b.isNull()) return 0;
  const Resolved r = b.resolve(k);
  if (r.shapes.empty()) return 0;
  FeatureId latest = 0;
  for (TopExp_Explorer fx(b.shape(), TopAbs_FACE); fx.More(); fx.Next()) {
    bool touches = false;
    for (TopExp_Explorer cx(fx.Current(), r.one().ShapeType()); cx.More() && !touches; cx.Next()) touches = cx.Current().IsSame(r.one());
    if (!touches) continue;
    ElementKey fk;
    if (!b.keyOf(fx.Current(), fk) || !fk.feature) continue;
    if (!latest || indexOf(fk.feature) > indexOf(latest)) latest = fk.feature;
  }
  return latest;
}

std::vector<FeatureId> Document::builtOn(FeatureId id) const {
  std::vector<FeatureId> all{id};
  for (std::size_t i = 0; i < all.size(); ++i)
    for (FeatureId d : dependents(all[i]))
      if (std::find(all.begin(), all.end(), d) == all.end()) all.push_back(d);
  all.erase(all.begin());
  return all;
}

namespace {
// The features that can do nothing but change a body that is already there,
// and those that neither make one nor need one. (Everything else may be what
// makes the body the first kind act on.)
bool changesOnly(FeatureKind k) {
  switch (k) {
    case FeatureKind::Fillet: case FeatureKind::FilletEdges: case FeatureKind::Chamfer:
    case FeatureKind::OffsetFace: case FeatureKind::Mirror: case FeatureKind::LinearPattern:
    case FeatureKind::CircularPattern: case FeatureKind::Shell: case FeatureKind::Move:
    case FeatureKind::Draft: case FeatureKind::Scale: case FeatureKind::SplitBody:
    case FeatureKind::Thicken: case FeatureKind::Hole: case FeatureKind::Cut:
    case FeatureKind::Intersect: case FeatureKind::DeleteFace: case FeatureKind::SplitFace:
      return true;
    default: return false;
  }
}
bool makesNothing(FeatureKind k) {
  return k == FeatureKind::Sketch || k == FeatureKind::ConstructionPlane || k == FeatureKind::ConstructionAxis ||
         k == FeatureKind::ConstructionPoint || k == FeatureKind::Canvas || k == FeatureKind::Part ||
         k == FeatureKind::Fit;
}
}  // namespace

std::vector<FeatureId> Document::removedWith(FeatureId id) const {
  if (indexOf(id) >= myFeatures.size()) return {};
  // Everything downstream of it, transitively.
  std::vector<FeatureId> doomed{id};
  for (FeatureId d : builtOn(id)) doomed.push_back(d);
  // And whatever would be left with no body at all to act on: a Mirror of
  // the part, a Shell, a Scale name no feature -- they act on the body as it
  // stands -- so nothing said they were built on the box being deleted, and
  // the delete was refused because the mirror then had "no base body". Only
  // what can do nothing but change a body, and only when nothing before it
  // could still be making one.
  std::vector<FeatureId> stood;         // those that had a body to change before the delete
  {
    bool maker = false;
    for (const auto& f : myFeatures) {
      if (makesNothing(f.kind)) continue;
      if (!changesOnly(f.kind)) maker = true;
      else if (maker) stood.push_back(f.id);
    }
  }
  for (bool more = !stood.empty(); more;) {
    more = false;
    for (const auto& f : myFeatures) {
      if (std::find(doomed.begin(), doomed.end(), f.id) != doomed.end() || makesNothing(f.kind)) continue;
      if (!changesOnly(f.kind)) break;            // something that may make a body: the rest have one
      if (std::find(stood.begin(), stood.end(), f.id) == stood.end()) continue;   // it had none before, either
      doomed.push_back(f.id);
      for (FeatureId d : builtOn(f.id)) if (std::find(doomed.begin(), doomed.end(), d) == doomed.end()) doomed.push_back(d);
      more = true;
      break;
    }
  }
  doomed.erase(doomed.begin());
  return doomed;
}

bool Document::removeFeature(FeatureId id, bool cascade) {
  if (indexOf(id) >= myFeatures.size()) return false;
  std::vector<FeatureId> doomed{id};
  if (cascade) for (FeatureId d : removedWith(id)) doomed.push_back(d);
  else if (!builtOn(id).empty()) return false;
  for (FeatureId d : doomed) {
    const std::size_t at = indexOf(d);
    if (at >= myFeatures.size()) continue;
    myFeatures.erase(myFeatures.begin() + std::ptrdiff_t(at));
    // The marker stays where it is in the timeline. It cannot go to before
    // the first feature (0 is the end), so when the only feature ahead of it
    // goes, it stays after the first of what is left rather than jumping to
    // the end and building everything that was rolled back.
    if (at < myMarker && myMarker > 1) --myMarker;
  }
  if (myMarker >= myFeatures.size()) myMarker = 0;
  return true;
}

std::vector<FeatureId> Document::usedBy(FeatureId id) const {
  std::vector<FeatureId> out;
  const Feature* f = feature(id);
  if (!f) return out;
  auto add = [&](FeatureId u) {
    if (u && u != id && indexOf(u) < myFeatures.size() && std::find(out.begin(), out.end(), u) == out.end()) out.push_back(u);
  };
  add(f->profileOf);
  for (FeatureId p : f->profiles) add(p);
  if (f->kind == FeatureKind::Cut || f->kind == FeatureKind::Fuse || f->kind == FeatureKind::Intersect)
    add(static_cast<FeatureId>(f->p("tool")));
  for (const auto& k : f->refs)
    if (k.kind == Kind::Face || k.prov != Provenance::Derived) add(k.feature);
  if (f->hasPlaneFace) add(f->planeFace.feature);
  for (FeatureId u : f->uses) add(u);
  for (const char* prop : {"features", "tools", "bodies"})
    if (auto it = f->props.find(prop); it != f->props.end())
      for (FeatureId u : idList(it->second)) add(u);
  if (auto it = f->props.find("target"); it != f->props.end() && !it->second.empty())
    add(FeatureId(std::strtoull(it->second.c_str(), nullptr, 10)));
  return out;
}

bool Document::moveFeature(FeatureId id, std::size_t toIndex, std::string* why) {
  const std::size_t from = indexOf(id);
  if (from >= myFeatures.size()) return false;
  toIndex = std::min(toIndex, myFeatures.size() - 1);
  if (toIndex == from) return true;
  // A feature stays after what it is built on and before what is built on
  // it. Moved past either, the timeline would be building from a sketch that
  // is not there yet -- from whatever it was at the last rebuild, in fact,
  // which made the same design come out two ways.
  auto nameOf = [&](FeatureId x) { const Feature* g = feature(x); return g ? g->name : std::string("a feature"); };
  if (toIndex < from) {
    for (FeatureId u : usedBy(id))
      if (indexOf(u) >= toIndex) {
        if (why) *why = nameOf(id) + " cannot go before " + nameOf(u) + ", which it is built on";
        return false;
      }
    // What only changes a body goes after something that makes one: a Mirror
    // of the part names no feature, and was let through to before the part
    // itself -- where the rebuild then stopped at "no base body".
    if (changesOnly(myFeatures[from].kind)) {
      auto makerBefore = [&](std::size_t end) {
        for (std::size_t i = 0; i < end; ++i)
          if (!makesNothing(myFeatures[i].kind) && !changesOnly(myFeatures[i].kind)) return true;
        return false;
      };
      if (makerBefore(from) && !makerBefore(toIndex)) {
        if (why) *why = nameOf(id) + " cannot go before the first body in the timeline: it would have nothing to act on";
        return false;
      }
    }
  } else {
    for (FeatureId dpt : dependents(id))
      if (indexOf(dpt) <= toIndex) {
        if (why) *why = nameOf(id) + " cannot go after " + nameOf(dpt) + ", which is built on it";
        return false;
      }
  }
  Feature f = myFeatures[from];
  myFeatures.erase(myFeatures.begin() + std::ptrdiff_t(from));
  myFeatures.insert(myFeatures.begin() + std::ptrdiff_t(toIndex), std::move(f));
  return true;
}

std::string Document::undoLabel() const {
  return canUndo() ? myUndo[myUndoAt - 1].label : std::string();
}
std::string Document::redoLabel() const {
  return canRedo() ? myUndo[myUndoAt].label : std::string();
}

void Document::undo() {
  if (refusedWhileBuilding("undo")) return;
  if (myInPreview) endPreview();       // a preview is not a state to step back from
  if (!canUndo() || myUndoAt < 2) return;
  myUndoAt--;
  // A step that changed the notes alone is taken back by putting the notes
  // back: the model on screen is already the right one.
  if (myUndo[myUndoAt].notesOnly) { myProps = myUndo[myUndoAt - 1].props; ++myRevision; return; }
  restore(myUndo[myUndoAt - 1]);
  recompute();
}

void Document::redo() {
  if (refusedWhileBuilding("redo")) return;
  if (myInPreview) endPreview();
  if (!canRedo()) return;
  if (myUndo[myUndoAt].notesOnly) { myProps = myUndo[myUndoAt].props; myUndoAt++; ++myRevision; return; }
  restore(myUndo[myUndoAt]);
  myUndoAt++;
  recompute();
}

}  // namespace fc
