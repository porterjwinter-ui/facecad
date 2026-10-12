// Random modelling sequences against the kernel: no crash, valid solids,
// undo/redo and save/load agree; every face of every result has a name of
// its own, no face belongs to two bodies, a refused edit changes nothing,
// and the design built a second time comes out the same, name for name.
// Seeded, so a failure repeats; the default
// range includes a sequence (run 61) that once crashed OCCT's thick-solid
// offset from under a shell -- the kernel's signal guard must turn that into
// a refused feature, not a dead process.
#include "Document.hpp"
#include "Serialize.hpp"
#include "Features.hpp"
#include "Sketch.hpp"

#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>

#include <BRepBndLib.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>

#include <filesystem>

using namespace fc;

// How far two builds of one design may be apart and still be the same: the
// kernel works free-form intersections out to a tolerance, so a face can sit
// a few thousandths of a millimetre from where the last build put it.
static const double kSamePlace = 0.02;      // of a face's centre, mm
static const double kSameSize = 1e-4;       // of a volume, as a fraction of it

static double vol(const Document& d) {
  if (d.body().isNull()) return 0;
  GProp_GProps g; BRepGProp::VolumeProperties(d.body().shape(), g); return g.Mass();
}

int main(int argc, char** argv) {
  // A runaway feature is stopped by the kernel's watchdog; here it need not
  // wait the full interactive limit.
  // (Long enough, though, that a step is not stopped just because the tests
  // beside this one have the processor: stopped in one build and not in the
  // next, the two builds differ and nothing is wrong.)
#if defined(_WIN32)
  // Windows has no setenv(): the same, set only when not already set, said its way.
  if (!std::getenv("FACECAD_KERNEL_SECONDS")) _putenv_s("FACECAD_KERNEL_SECONDS", "20");
#else
  setenv("FACECAD_KERNEL_SECONDS", "20", 0);
#endif
  const int runs = argc > 1 ? std::atoi(argv[1]) : 30;
  const int steps = argc > 2 ? std::atoi(argv[2]) : 12;
  int problems = 0, tried = 0, failed = 0, unnamed = 0;
  const int first = argc > 3 ? std::atoi(argv[3]) : 45;
  // A second set of sequences draws on more kinds of feature. (Its own set,
  // so that the first still runs the sequences it always has -- one of which
  // is there because it once crashed the kernel.)
  const int more = argc > 4 ? std::atoi(argv[4]) : 20;
  // A fifth argument: say on stderr what is being done, step by step.
  const bool trace = argc > 5;
  for (int n = 0; n < runs + more; ++n) {
    const bool wide = n >= runs;
    const int run = wide ? 5000 + first + (n - runs) : first + n;
    std::mt19937 rng(1000 + run);
    auto uni = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
    auto pick = [&](int n) { return int(rng() % unsigned(std::max(1, n))); };
    Document d;
    d.transact("box", [&] { d.addBoxAt(0, 0, 0, uni(20, 60), uni(20, 60), uni(10, 40), 0); });
    std::string log = "box";
    for (int step = 0; step < steps; ++step) {
      std::vector<ElementKey> faces, edges;
      std::vector<ElementKey> planar;
      for (const auto& k : d.body().keys()) {
        const Resolved r = d.body().resolve(k);
        if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
        if (k.kind == Kind::Face) {
          faces.push_back(k);
          try { if (BRepAdaptor_Surface(TopoDS::Face(r.one())).GetType() == GeomAbs_Plane) planar.push_back(k); } catch (...) {}
        } else if (k.kind == Kind::Edge) edges.push_back(k);
      }
      // Where each named face is now, to say afterwards which name went missing.
      std::vector<std::pair<ElementKey, gp_Pnt>> before;
      for (const auto& k : faces) {
        GProp_GProps g; BRepGProp::SurfaceProperties(d.body().resolve(k).one(), g);
        before.push_back({k, g.CentreOfMass()});
      }
      const int op = pick(wide ? 23 : 15);
      std::string what;
      const std::string textBefore = documentText(d);
      if (trace) std::fprintf(stderr, "run %d step %d: %s | next op %d\n", run, step, log.c_str(), op);
      const auto rep = d.transact("op", [&] {
        switch (op) {
          case 0: if (!edges.empty()) { what = "fillet"; d.addFilletEx({edges[pick(int(edges.size()))]}, 0, uni(0.5, 3), 0, true); } break;
          case 1: if (!edges.empty()) { what = "chamfer"; d.addChamferEx({edges[pick(int(edges.size()))]}, 0, uni(0.5, 3), 0, 0, false, true); } break;
          case 2: if (!planar.empty()) { what = "hole"; d.addHole(planar[pick(int(planar.size()))], Document::HoleType(pick(4)), uni(2, 6), 0, uni(8, 10), uni(1, 3), M_PI / 2, uni(0.2, 0.8), uni(0.2, 0.8)); } break;
          case 3: if (!planar.empty()) { what = "shell"; d.addShell({planar[pick(int(planar.size()))]}, -uni(0.8, 2)); } break;
          case 4: what = "cyl"; d.addCylinderOp(gp_Pnt(uni(0, 40), uni(0, 40), uni(0, 20)), gp_Dir(0, 0, 1), uni(2, 8), uni(5, 30), 1 + pick(3)); break;
          case 5: what = "box"; d.addBoxAt(uni(-10, 40), uni(-10, 40), uni(-5, 30), uni(5, 30), uni(5, 30), uni(5, 30), 1 + pick(3)); break;
          case 6: if (!planar.empty()) { what = "offset"; d.addOffsetFace(planar[pick(int(planar.size()))], uni(-2, 4)); } break;
          case 7: if (!planar.empty()) { what = "draft"; d.addDraft({planar[pick(int(planar.size()))]}, uni(1, 8) * M_PI / 180, gp_Dir(0, 0, 1)); } break;
          case 8: if (!faces.empty()) { what = "delete"; d.addDeleteFaces({faces[pick(int(faces.size()))]}); } break;
          case 9: { what = "pattern"; Document::PatternSpec sp; sp.type = pick(2); sp.mode = 0; sp.count = 2 + pick(3); sp.step = uni(30, 80); sp.dir1 = gp_Dir(1, 0, 0); sp.angle = 2 * M_PI; d.addPattern(sp); } break;
          case 10: if (!faces.empty()) { what = "moveface"; Document::PatternSpec sp; sp.type = 4; sp.mode = 2; sp.faces = {faces[pick(int(faces.size()))]}; sp.dir1 = gp_Dir(0, 0, 1); const auto id = d.addPattern(sp); d.feature(id)->setP("dx", uni(-5, 5)); } break;
          case 11: what = "sphere"; d.addSphere(gp_Pnt(uni(0, 40), uni(0, 40), uni(0, 30)), uni(3, 10), 1 + pick(3)); break;
          case 12: case 13:
            // A sketch on a model face, padded out or cut in.
            if (!planar.empty()) {
              what = op == 12 ? "pad-on-face" : "cut-on-face";
              const FeatureId sk = d.addSketch();
              d.setSketchPlaneOnFace(sk, planar[pick(int(planar.size()))]);
              auto* s2 = d.sketchOf(sk);
              if (pick(2)) s2->addCircle(uni(-5, 5), uni(-5, 5), uni(1, 6));
              else {
                const double x = uni(-8, 2), y = uni(-8, 2), w2 = uni(2, 10), h2 = uni(2, 10);
                const auto a = s2->addLine(x, y, x + w2, y), b = s2->addLine(x + w2, y, x + w2, y + h2);
                const auto c = s2->addLine(x + w2, y + h2, x, y + h2), e = s2->addLine(x, y + h2, x, y);
                s2->constrain(sketch::ConstraintType::Coincident, {a, b}, {1, 0});
                s2->constrain(sketch::ConstraintType::Coincident, {b, c}, {1, 0});
                s2->constrain(sketch::ConstraintType::Coincident, {c, e}, {1, 0});
                s2->constrain(sketch::ConstraintType::Coincident, {e, a}, {1, 0});
              }
              d.addPad(sk, op == 12 ? uni(2, 10) : -uni(1, 6), op == 12 ? 1 : 2);
            }
            break;
          case 14: {
            // An early dimension changes: everything after it is rebuilt on
            // the new shape, by name.
            what = "edit-first";
            Feature* first = d.feature(d.features().front().id);
            for (auto& q : first->params)
              if (q.name == "dx" || q.name == "dy" || q.name == "dz") q.value *= uni(0.8, 1.25);
            break;
          }
          case 15: what = "mirror"; d.addMirror(gp_Pnt(uni(-5, 0), uni(-5, 0), uni(-5, 0)), pick(2) ? gp_Dir(1, 0, 0) : gp_Dir(0, 1, 0)); break;
          case 16: { what = "scale"; const double s = uni(0.7, 1.5); if (pick(2)) d.addScale(s, s, s); else d.addScale(s, 1, uni(0.8, 1.2)); } break;
          case 17: if (!planar.empty()) { what = "splitface"; d.addSplitFaces({planar[pick(int(planar.size()))]}, ElementKey(), gp_Pnt(uni(5, 30), uni(5, 30), uni(2, 15)), pick(2) ? gp_Dir(1, 0, 0) : gp_Dir(0, 1, 0)); } break;
          case 18: what = "splitbody"; d.addSplitBody(gp_Pnt(uni(5, 30), uni(5, 30), uni(2, 15)), pick(3) == 0 ? gp_Dir(0, 0, 1) : pick(2) ? gp_Dir(1, 0, 0) : gp_Dir(0, 1, 0), pick(2) != 0); break;
          case 19: what = "thicken"; d.addThicken(pick(2) ? uni(0.3, 1.5) : -uni(0.3, 1.5)); break;
          case 20: if (!faces.empty()) { what = "offset-any"; d.addOffsetFace(faces[pick(int(faces.size()))], uni(-2, 3)); } break;
          case 21: if (edges.size() >= 3) { what = "fillet-many"; d.addFilletEx({edges[pick(int(edges.size()))], edges[pick(int(edges.size()))], edges[pick(int(edges.size()))]}, 0, uni(0.5, 2), 0, true); } break;
          case 22: what = "move"; d.addMove(uni(-20, 20), uni(-20, 20), uni(-10, 10), pick(3) == 0); break;
        }
      });
      if (rep.ok && !d.features().empty() && (what == "box" || what == "cyl" || what == "sphere")) {
        const FeatureKind k = d.features().back().kind;
        what += k == FeatureKind::Cut ? "-cut" : k == FeatureKind::Fuse ? "-join" : k == FeatureKind::Intersect ? "-intersect" : "";
      }
      log += " " + what + (rep.ok ? "" : "(x)");
      if (trace) std::fprintf(stderr, "  done: %s %s %s\n", what.c_str(), rep.ok ? "ok" : "refused:", rep.error.c_str());
      // An edit that is refused leaves the design exactly as it was.
      if (!rep.ok) {
        const std::string textAfter = documentText(d);
        if (textAfter != textBefore) {
          std::size_t at = 0;
          while (at < textAfter.size() && at < textBefore.size() && textAfter[at] == textBefore[at]) ++at;
          const std::size_t from = at > 160 ? at - 160 : 0;
          std::printf("run %d: the refused %s changed the design:\n  was: ...%s\n  now: ...%s\n  %s\n", run, what.c_str(),
                      textBefore.substr(from, 320).c_str(), textAfter.substr(from, 320).c_str(), log.c_str());
          ++problems;
        }
      }
      // Built again from nothing, the design comes out the same, name for
      // name: that is what opening its file does.
      if (rep.ok && !d.body().isNull()) {
        if (trace) std::fprintf(stderr, "  building it again\n");
        Document again = d;
        const auto rebuilt = again.recompute();
        if (trace) std::fprintf(stderr, "  built\n");
        auto namesOf = [](const Document& x) {
          std::vector<std::pair<std::string, gp_Pnt>> out;
          if (x.body().isNull()) return out;
          for (TopExp_Explorer f(x.body().shape(), TopAbs_FACE); f.More(); f.Next()) {
            ElementKey k;
            GProp_GProps g; BRepGProp::SurfaceProperties(f.Current(), g);
            out.push_back({x.body().keyOf(f.Current(), k) ? k.str() : std::string("-"), g.CentreOfMass()});
          }
          std::sort(out.begin(), out.end(), [](const auto& l, const auto& r) { return l.first < r.first; });
          return out;
        };
        const auto a = namesOf(d), b = namesOf(again);
        bool same = rebuilt.ok && a.size() == b.size();
        // (Name for name exactly; place for place to a fiftieth of a
        // millimetre. Where the kernel trims an offset surface comes out a
        // hundred-thousandth of a millimetre apart between builds, and a cut
        // through free-form faces -- a body scaled unevenly, then rounded --
        // several thousandths: it works those out to a tolerance, not exactly.)
        for (std::size_t i = 0; same && i < a.size(); ++i) same = a[i].first == b[i].first && a[i].second.Distance(b[i].second) < kSamePlace;
        if (!same) {
          std::printf("run %d: built again, the design after %s is not the same (%s)\n", run, what.c_str(), rebuilt.ok ? "names differ" : rebuilt.error.c_str());
          for (std::size_t i = 0; i < a.size() && i < b.size(); ++i)
            if (a[i].first != b[i].first || a[i].second.Distance(b[i].second) > kSamePlace)
              std::printf("    %s at (%.2f %.2f %.2f)  /  %s at (%.2f %.2f %.2f), %.2g apart\n", a[i].first.c_str(), a[i].second.X(), a[i].second.Y(), a[i].second.Z(),
                          b[i].first.c_str(), b[i].second.X(), b[i].second.Y(), b[i].second.Z(), a[i].second.Distance(b[i].second));
          std::printf("  %s\n", log.c_str());
          // Which feature it is that comes out two ways: the first one after
          // which two builds of the timeline so far differ.
          std::size_t firstOff = 0;
          for (int tries = 0; tries < 4; ++tries)
            for (std::size_t m = 1; m <= d.features().size(); ++m) {
              if (firstOff && m >= firstOff) break;
              Document one = d, two = d;
              one.setMarker(m); one.recompute();
              two.setMarker(m); two.recompute();
              const auto x = namesOf(one), y = namesOf(two);
              bool eq = x.size() == y.size();
              for (std::size_t i = 0; eq && i < x.size(); ++i) eq = x[i].first == y[i].first && x[i].second.Distance(y[i].second) < kSamePlace;
              if (!eq) { firstOff = m; break; }
            }
          if (firstOff) {
            std::printf("    two builds first differ after feature %zu of %zu, %s\n", firstOff, d.features().size(), d.features()[firstOff - 1].name.c_str());
            auto solidsOf = [](const Document& x) {
              std::string out;
              if (x.body().isNull()) return std::string("nothing");
              for (TopExp_Explorer s(x.body().shape(), TopAbs_SOLID); s.More(); s.Next()) {
                GProp_GProps g; BRepGProp::VolumeProperties(s.Current(), g);
                int nf = 0;
                for (TopExp_Explorer f(s.Current(), TopAbs_FACE); f.More(); f.Next()) ++nf;
                char buf[96]; std::snprintf(buf, sizeof buf, " [%.3f, %d faces]", g.Mass(), nf);
                out += buf;
              }
              return out;
            };
            std::string seen;
            for (int tries = 0; tries < 8; ++tries) {
              Document one = d;
              one.setMarker(firstOff);
              const auto built = one.recompute();
              const std::string s = (built.ok ? std::string() : " NOT BUILT (" + built.error + "), left with") + solidsOf(one);
              if (seen.find(s + "\n") != std::string::npos) continue;
              seen += s + "\n";
              std::printf("      one build:%s\n", s.c_str());
              if (!one.body().isNull())
                for (TopExp_Explorer f(one.body().shape(), TopAbs_FACE); f.More(); f.Next()) {
                  ElementKey k;
                  if (!one.body().keyOf(f.Current(), k) || k.feature != d.features()[firstOff - 1].id) continue;
                  Bnd_Box fb; BRepBndLib::Add(f.Current(), fb);
                  double x0, y0, z0, x1, y1, z1; fb.Get(x0, y0, z0, x1, y1, z1);
                  GProp_GProps g; BRepGProp::SurfaceProperties(f.Current(), g);
                  std::printf("        its face type %d %s (%.3f %.3f %.3f)-(%.3f %.3f %.3f) area %.3f %s\n", int(BRepAdaptor_Surface(TopoDS::Face(f.Current())).GetType()),
                              k.str().c_str(), x0, y0, z0, x1, y1, z1, g.Mass(), f.Current().Orientation() == TopAbs_REVERSED ? "reversed" : "forward");
                }
            }
            Document base = d;
            base.setMarker(firstOff - 1); base.recompute();
            std::printf("      before it:%s\n", solidsOf(base).c_str());
            const Feature& ff = d.features()[firstOff - 1];
            std::string ps;
            for (const auto& q : ff.params) { char buf[64]; std::snprintf(buf, sizeof buf, " %s=%.6f", q.name.c_str(), q.value); ps += buf; }
            std::printf("      it is:%s\n", ps.c_str());
            for (int again2 = 0; again2 < 5; ++again2)
              for (const auto& rk : ff.refs) {
                Document b2 = d;
                b2.setMarker(firstOff - 1); b2.recompute();
                const Resolved rr = b2.body().resolve(rk);
                if (rr.shapes.empty() || rr.one().ShapeType() != TopAbs_FACE) continue;
                BRepAdaptor_Surface su(TopoDS::Face(rr.one()));
                if (su.GetType() != GeomAbs_Plane) continue;
                const gp_Pln pl = su.Plane();
                int inBody = -1;
                for (TopExp_Explorer fx(b2.body().shape(), TopAbs_FACE); fx.More(); fx.Next())
                  if (fx.Current().IsSame(rr.one())) inBody = int(fx.Current().Orientation());
                std::printf("      the face: plane axis (%.4f %.4f %.4f) %s, named copy orientation %d, in the body %d\n", pl.Axis().Direction().X(), pl.Axis().Direction().Y(),
                            pl.Axis().Direction().Z(), pl.Direct() ? "right-handed" : "LEFT-HANDED", int(rr.one().Orientation()), inBody);
              }
            for (const auto& rk : ff.refs) {
              const Resolved rr = base.body().resolve(rk);
              if (rr.shapes.empty()) continue;
              Bnd_Box bb; BRepBndLib::Add(rr.one(), bb);
              double x0, y0, z0, x1, y1, z1; bb.Get(x0, y0, z0, x1, y1, z1);
              std::printf("      on %s, which spans (%.3f %.3f %.3f)-(%.3f %.3f %.3f)\n", rk.str().c_str(), x0, y0, z0, x1, y1, z1);
            }
            for (TopExp_Explorer s(base.body().shape(), TopAbs_SOLID); s.More(); s.Next()) {
              Bnd_Box bb; BRepBndLib::Add(s.Current(), bb);
              double x0, y0, z0, x1, y1, z1; bb.Get(x0, y0, z0, x1, y1, z1);
              std::printf("      a body spans (%.3f %.3f %.3f)-(%.3f %.3f %.3f)\n", x0, y0, z0, x1, y1, z1);
              for (TopExp_Explorer f(s.Current(), TopAbs_FACE); f.More(); f.Next()) {
                Bnd_Box fb; BRepBndLib::Add(f.Current(), fb);
                fb.Get(x0, y0, z0, x1, y1, z1);
                ElementKey k;
                std::printf("        face type %d %s (%.3f %.3f %.3f)-(%.3f %.3f %.3f) tol %.2e\n", int(BRepAdaptor_Surface(TopoDS::Face(f.Current())).GetType()),
                            base.body().keyOf(f.Current(), k) ? k.str().c_str() : "-", x0, y0, z0, x1, y1, z1, BRep_Tool::Tolerance(TopoDS::Face(f.Current())));
              }
            }
          }
          ++problems;
        }
      }
      // No face belongs to two bodies: bodies that touch are still separate
      // things, each with faces of its own.
      if (rep.ok && !d.body().isNull()) {
        TopTools_IndexedDataMapOfShapeListOfShape solidsOf;
        TopExp::MapShapesAndAncestors(d.body().shape(), TopAbs_FACE, TopAbs_SOLID, solidsOf);
        int sharedFaces = 0;
        for (int i = 1; i <= solidsOf.Extent(); ++i) {
          TopTools_IndexedMapOfShape owners;
          for (TopTools_ListOfShape::Iterator it(solidsOf(i)); it.More(); it.Next()) owners.Add(it.Value());
          if (owners.Extent() > 1) ++sharedFaces;
        }
        if (sharedFaces) {
          std::printf("run %d: %d faces shared between two bodies after %s\n  %s\n", run, sharedFaces, what.c_str(), log.c_str());
          ++unnamed;
        }
      }
      // No body is inside out (it measures as less than nothing, and the next
      // cut into it adds where it should take away).
      if (rep.ok && !d.body().isNull()) {
        int insideOut = 0;
        std::string sizes;
        for (TopExp_Explorer s(d.body().shape(), TopAbs_SOLID); s.More(); s.Next()) {
          GProp_GProps g; BRepGProp::VolumeProperties(s.Current(), g);
          if (g.Mass() <= 0) ++insideOut;
          int shells = 0;
          for (TopExp_Explorer sh(s.Current(), TopAbs_SHELL); sh.More(); sh.Next()) ++shells;
          char buf[160]; std::snprintf(buf, sizeof buf, " [%.4g, %d shells, orientation %d]", g.Mass(), shells, int(s.Current().Orientation()));
          sizes += buf;
          if (g.Mass() <= 0)
            for (TopExp_Explorer f(s.Current(), TopAbs_FACE); f.More(); f.Next()) {
              GProp_GProps fg; BRepGProp::SurfaceProperties(f.Current(), fg);
              Bnd_Box fb; BRepBndLib::Add(f.Current(), fb);
              double x0, y0, z0, x1, y1, z1; fb.Get(x0, y0, z0, x1, y1, z1);
              ElementKey fk;
              std::snprintf(buf, sizeof buf, "\n      face type %d area %.4g (%.3g %.3g %.3g)-(%.3g %.3g %.3g) %s", int(BRepAdaptor_Surface(TopoDS::Face(f.Current())).GetType()), fg.Mass(),
                            x0, y0, z0, x1, y1, z1, d.body().keyOf(f.Current(), fk) ? fk.str().c_str() : "-");
              sizes += buf;
            }
        }
        if (insideOut) {
          std::printf("run %d: %d bodies inside out after %s:%s\n  %s\n", run, insideOut, what.c_str(), sizes.c_str(), log.c_str());
          ++problems;
        }
      }
      if (!what.empty()) { ++tried; if (!rep.ok) ++failed; }
      if (d.body().isNull()) continue;
      if (!BRepCheck_Analyzer(d.body().shape()).IsValid()) {
        std::printf("run %d: INVALID after %s\n  %s\n", run, what.c_str(), log.c_str());
        ++problems;
        break;
      }
      // Every face of what is left has a name, and the name is its own.
      if (rep.ok) {
        int bare = 0, astray = 0;
        for (TopExp_Explorer f(d.body().shape(), TopAbs_FACE); f.More(); f.Next()) {
          ElementKey k;
          if (!d.body().keyOf(f.Current(), k)) {
            ++bare;
            GProp_GProps g; BRepGProp::SurfaceProperties(f.Current(), g);
            std::printf("    bare: type %d at (%.2f %.2f %.2f) area %.3f\n", int(BRepAdaptor_Surface(TopoDS::Face(f.Current())).GetType()), g.CentreOfMass().X(), g.CentreOfMass().Y(), g.CentreOfMass().Z(), g.Mass());
            continue;
          }
          const Resolved r = d.body().resolve(k);
          if (r.conf != Confidence::Exact || r.shapes.size() != 1 || !r.one().IsSame(f.Current())) {
            ++astray;
            GProp_GProps g, h;
            BRepGProp::SurfaceProperties(f.Current(), g);
            if (!r.shapes.empty()) BRepGProp::SurfaceProperties(r.one(), h);
            std::printf("    astray: %s on the face at (%.2f %.2f %.2f) area %.2f leads (%d, %zu) to one at (%.2f %.2f %.2f) area %.2f\n", k.str().c_str(),
                        g.CentreOfMass().X(), g.CentreOfMass().Y(), g.CentreOfMass().Z(), g.Mass(), int(r.conf), r.shapes.size(),
                        r.shapes.empty() ? 0 : h.CentreOfMass().X(), r.shapes.empty() ? 0 : h.CentreOfMass().Y(), r.shapes.empty() ? 0 : h.CentreOfMass().Z(), r.shapes.empty() ? 0 : h.Mass());
          }
        }
        if (bare || astray) {
          for (const auto& [k, c] : before)
            if (d.body().resolve(k).conf != Confidence::Exact)
              std::printf("    lost: %s, which was at (%.2f %.2f %.2f); now %d\n", k.str().c_str(), c.X(), c.Y(), c.Z(), int(d.body().resolve(k).conf));
          std::printf("run %d: %d faces without a name, %d whose name leads elsewhere, after %s\n  %s\n", run, bare, astray, what.c_str(), log.c_str());
          ++unnamed;
        }
      }
      // Undo then redo comes back to the same volume.
      if (rep.ok && step % 3 == 0) {
        const double v = vol(d);
        const std::string was = documentText(d);
        if (trace) std::fprintf(stderr, "  undo and redo\n");
        d.undo();
        d.redo();
        if (trace) std::fprintf(stderr, "  redone\n");
        if (std::fabs(vol(d) - v) > kSameSize * std::max(1.0, v)) {
          std::printf("run %d: undo/redo changed volume %g -> %g after %s\n  %s\n", run, v, vol(d), what.c_str(), log.c_str());
          const std::string now = documentText(d);
          std::size_t at = 0;
          while (at < now.size() && at < was.size() && now[at] == was[at]) ++at;
          if (at < now.size() || at < was.size()) {
            const std::size_t from = at > 200 ? at - 200 : 0;
            std::printf("    the design itself differs:\n    was: ...%s\n    now: ...%s\n", was.substr(from, 400).c_str(), now.substr(from, 400).c_str());
          }
          for (const auto& f : d.features()) if (!f.error.empty()) std::printf("    %s: %s\n", f.name.c_str(), f.error.c_str());
          ++problems;
        }
      }
    }
    // Save and load rebuild the same thing.
    const auto dir = std::filesystem::temp_directory_path() / "facecad-test-stress";
    std::filesystem::create_directories(dir);
    const std::string path = (dir / "stress.fcad").string();
    Document e;
    const auto saved = saveDocument(d, path);
    const auto loaded = saved.ok ? loadDocument(path, e) : saved;
    if (!saved.ok || !loaded.ok) { std::printf("run %d: save/load failed: %s\n  %s\n", run, (saved.ok ? loaded.error : saved.error).c_str(), log.c_str()); ++problems; continue; }
    if (std::fabs(vol(e) - vol(d)) > kSameSize * std::max(1.0, vol(d))) {
      std::printf("run %d: reload volume %g vs %g\n  %s\n", run, vol(e), vol(d), log.c_str());
      ++problems;
    }
  }
  std::printf("%d runs, %d problems, %d results with a face not properly named; %d operations, %d refused\n", runs + more, problems, unnamed, tried, failed);
  return problems || unnamed ? 1 : 0;
}
