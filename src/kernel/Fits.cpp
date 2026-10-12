// Parts and fits: placement as a layer over the model, not history.
//
// These are Document's members declared under "parts and fits" in
// Document.hpp. A Part step and a Fit step are ordinary features -- in the
// timeline, switched off, rolled back before, reordered, saved -- that the
// rebuild passes the body straight through. What they come to is worked out
// here, after every rebuild, from the steps that are on up to the marker and
// the body as it then is (evaluateFits), and kept beside the body.
//
// What a step carries:
//
//   Part   props  "bodies"   the ids of its bodies, "3,7"
//
//   Fit    props  "a", "b"   the two parts' ids ("0": the world)
//                 "motion"   fixed | slide | turn | both
//                 "flip"     "1": b turned over onto a (face to face)
//                 "frameA", "frameB"   the picked references as they were
//                            picked: origin, Z, X, what of the geometry it is,
//                            and whether it follows a face, edge or corner
//          refs   the keys of the references that follow geometry, a's first
//          params offset (mm), angle; value, value2 (the motion); min, max,
//                 min2, max2 and the switches hasMin, hasMax, hasMin2, hasMax2
#include "Document.hpp"

#include "Numbers.hpp"

#include <BRep_Builder.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Compound.hxx>

#include <algorithm>
#include <cmath>

namespace fc {
namespace {

using Motion = Document::FitMotion;

const char* const kMotionName[] = {"fixed", "slide", "turn", "both"};
const char* const kValue[2] = {"value", "value2"};
const char* const kMin[2] = {"min", "min2"};
const char* const kMax[2] = {"max", "max2"};
const char* const kHasMin[2] = {"hasMin", "hasMin2"};
const char* const kHasMax[2] = {"hasMax", "hasMax2"};

Motion motionOf(const std::string& text) {
  for (int i = 0; i < 4; ++i)
    if (text == kMotionName[i]) return Motion(i);
  return Motion::Fixed;
}

parts::JointKind kindOf(Motion m) {
  switch (m) {
    case Motion::Fixed: return parts::JointKind::Rigid;
    case Motion::Slide: return parts::JointKind::Slider;
    case Motion::Turn:  return parts::JointKind::Revolute;
    case Motion::Both:  return parts::JointKind::Cylindrical;
  }
  return parts::JointKind::Rigid;
}

// Whether a fit's value `which` is an angle (radians) and not a length.
bool turns(Motion m, int which) { return which == 0 && (m == Motion::Turn || m == Motion::Both); }

std::string propOf(const Feature& f, const char* key) {
  const auto it = f.props.find(key);
  return it == f.props.end() ? std::string() : it->second;
}

FeatureId idOf(const std::string& text) { return FeatureId(std::strtoull(text.c_str(), nullptr, 10)); }

// A reference as text: where it is, its Z and X, what of the geometry it is
// taken from, and whether it follows a face, edge or corner (whose key is
// then among the step's refs).
std::string frameText(const parts::Frame& f, bool follows) {
  const double v[9] = {f.origin.X(), f.origin.Y(), f.origin.Z(), f.z.X(), f.z.Y(), f.z.Z(), f.x.X(), f.x.Y(), f.x.Z()};
  std::string s;
  for (double x : v) s += numberText(x) + " ";
  s += std::to_string(int(f.from)) + " " + (follows ? "1" : "0");
  return s;
}

bool frameFrom(const std::string& text, parts::Frame& out) {
  double v[11];
  std::size_t at = 0;
  for (double& x : v) {
    while (at < text.size() && text[at] == ' ') ++at;
    const std::size_t n = readNumber(text, at, x);
    if (n == 0 || !std::isfinite(x)) return false;
    at += n;
  }
  if (std::hypot(v[3], v[4], v[5]) < 1e-9 || std::hypot(v[6], v[7], v[8]) < 1e-9) return false;
  if (v[9] < 0 || v[9] > double(int(parts::Frame::From::SphereCentre))) return false;
  out = parts::Frame();
  out.origin = gp_Pnt(v[0], v[1], v[2]);
  out.z = gp_Dir(v[3], v[4], v[5]);
  out.x = gp_Dir(v[6], v[7], v[8]);
  out.from = parts::Frame::From(int(v[9]));
  out.keyed = v[10] != 0;
  return true;
}

// A fit step as what it says.
struct FitRead {
  FeatureId a = 0, b = 0;
  Motion    motion = Motion::Fixed;
  bool      flip = false;
  parts::Frame onA, onB;
};

// False when the step's references cannot be read at all.
bool readFit(const Feature& f, FitRead& out) {
  out.a = idOf(propOf(f, "a"));
  out.b = idOf(propOf(f, "b"));
  out.motion = motionOf(propOf(f, "motion"));
  out.flip = propOf(f, "flip") == "1";
  if (!frameFrom(propOf(f, "frameA"), out.onA) || !frameFrom(propOf(f, "frameB"), out.onB)) return false;
  // The keys are the step's refs, a's first.
  std::size_t next = 0;
  for (parts::Frame* frame : {&out.onA, &out.onB}) {
    if (!frame->keyed) continue;
    if (next >= f.refs.size()) return false;
    frame->key = f.refs[next++];
  }
  return true;
}

void setParam(Feature& f, const char* name, double value, bool isAngle, bool plain) {
  for (Parameter& q : f.params)
    if (q.name == name) {
      q.value = value;
      q.expression.clear();
      q.isAngle = isAngle;
      q.plain = plain;
      return;
    }
  Parameter q;
  q.name = name;
  q.value = value;
  q.isAngle = isAngle;
  q.plain = plain;
  f.params.push_back(q);
}

std::size_t countOf(const std::vector<Feature>& features, FeatureKind kind) {
  std::size_t n = 0;
  for (const Feature& f : features) n += f.kind == kind;
  return n;
}

// A name not yet taken: "Part1", "Fit2".
std::string freshName(const std::vector<Feature>& features, FeatureKind kind, const char* base) {
  for (std::size_t n = countOf(features, kind) + 1;; ++n) {
    const std::string name = base + std::to_string(n);
    bool taken = false;
    for (const Feature& f : features) taken = taken || f.name == name;
    if (!taken) return name;
  }
}

// An edit to a fit: one step for Undo -- or, while a preview is up (a value
// being dragged), part of that preview, which rebuilds when the edit is done.
RecomputeReport editStep(Document& d, const std::string& label, const std::function<void()>& edit) {
  if (d.previewing()) {
    edit();
    RecomputeReport inside;
    inside.ok = true;
    return inside;
  }
  return d.transact(label, edit);
}

RecomputeReport refused(const std::string& why) {
  RecomputeReport r;
  r.ok = false;
  r.error = why;
  return r;
}

}  // namespace

// ----------------------------------------------------------------- making

FeatureId Document::addPart(const std::string& name, const std::vector<FeatureId>& bodies, std::string* why) {
  auto no = [&](const std::string& what) {
    if (why) *why = what;
    return FeatureId(0);
  };
  std::vector<FeatureId> mine;
  for (FeatureId b : bodies)
    if (b && std::find(mine.begin(), mine.end(), b) == mine.end()) mine.push_back(b);
  if (mine.empty()) return no("Pick the part's bodies");
  // A body is the step that made it. (The step, not the solid: a part may be
  // made in the same edit as the bodies it holds, before they are built.)
  for (FeatureId b : mine)
    if (!feature(b)) return no("A body is not there");
  // In one part only: a body cannot stand in two places.
  for (const Feature& f : myFeatures) {
    if (f.kind != FeatureKind::Part) continue;
    for (FeatureId taken : idList(propOf(f, "bodies")))
      if (std::find(mine.begin(), mine.end(), taken) != mine.end()) {
        const std::string body = prop("body." + std::to_string(taken), "A body");
        return no(body + " is already in " + f.name);
      }
  }
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::Part;
  f.name = name.empty() ? freshName(myFeatures, FeatureKind::Part, "Part") : name;
  f.props["bodies"] = idList(mine);
  myFeatures.push_back(f);
  return f.id;
}

FeatureId Document::addFit(FeatureId a, const parts::Frame& onA, FeatureId b, const parts::Frame& onB, FitMotion motion,
                           bool flip, double offset, double angleRad) {
  if (a == b || !std::isfinite(offset) || !std::isfinite(angleRad)) return 0;
  for (FeatureId p : {a, b}) {
    if (p == 0) continue;               // the world
    const Feature* part = feature(p);
    if (!part || part->kind != FeatureKind::Part) return 0;
  }
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::Fit;
  f.name = freshName(myFeatures, FeatureKind::Fit, "Fit");
  f.props["a"] = std::to_string(a);
  f.props["b"] = std::to_string(b);
  f.props["motion"] = kMotionName[int(motion)];
  if (flip) f.props["flip"] = "1";
  const bool followsA = onA.keyed && onA.from != parts::Frame::From::Given;
  const bool followsB = onB.keyed && onB.from != parts::Frame::From::Given;
  f.props["frameA"] = frameText(onA, followsA);
  f.props["frameB"] = frameText(onB, followsB);
  if (followsA) f.refs.push_back(onA.key);
  if (followsB) f.refs.push_back(onB.key);
  setParam(f, "offset", offset, false, false);
  setParam(f, "angle", angleRad, true, false);
  for (int k = 0; k < 2; ++k) {
    const bool angle = turns(motion, k);
    setParam(f, kValue[k], 0, angle, false);
    setParam(f, kMin[k], 0, angle, false);
    setParam(f, kMax[k], 0, angle, false);
    setParam(f, kHasMin[k], 0, false, true);
    setParam(f, kHasMax[k], 0, false, true);
  }
  myFeatures.push_back(f);
  return f.id;
}

// ---------------------------------------------------------------- reading

std::vector<Document::PartInfo> Document::parts() const {
  std::vector<PartInfo> out;
  const std::size_t upTo = myMarker ? std::min(myMarker, myFeatures.size()) : myFeatures.size();
  for (std::size_t i = 0; i < myFeatures.size(); ++i) {
    const Feature& f = myFeatures[i];
    if (f.kind != FeatureKind::Part) continue;
    PartInfo p;
    p.id = f.id;
    p.name = f.name;
    p.bodies = idList(propOf(f, "bodies"));
    p.on = i < upTo && !f.suppressed;
    if (const auto note = myFits.notes.find(f.id); note != myFits.notes.end()) p.note = note->second;
    out.push_back(p);
  }
  return out;
}

std::vector<Document::FitInfo> Document::fits() const {
  std::vector<FitInfo> out;
  const std::size_t upTo = myMarker ? std::min(myMarker, myFeatures.size()) : myFeatures.size();
  for (std::size_t i = 0; i < myFeatures.size(); ++i) {
    const Feature& f = myFeatures[i];
    if (f.kind != FeatureKind::Fit) continue;
    FitInfo info;
    FitRead r;
    const bool read = readFit(f, r);
    info.id = f.id;
    info.name = f.name;
    info.a = r.a;
    info.b = r.b;
    info.motion = r.motion;
    info.flip = r.flip;
    info.offset = f.p("offset");
    info.angle = f.p("angle");
    info.onA = r.onA;
    info.onB = r.onB;
    if (const auto followed = myFits.frames.find(f.id); followed != myFits.frames.end()) {
      info.onA = followed->second.first;
      info.onB = followed->second.second;
    }
    const auto used = myFits.used.find(f.id);
    for (int k = 0; k < 2; ++k) {
      info.value[k] = f.p(kValue[k]);
      info.used[k] = used == myFits.used.end() ? info.value[k] : used->second[std::size_t(k)];
      info.held[k] = myFits.held.count({f.id, k}) != 0;
      info.hasMin[k] = f.p(kHasMin[k]) != 0;
      info.hasMax[k] = f.p(kHasMax[k]) != 0;
      info.min[k] = f.p(kMin[k]);
      info.max[k] = f.p(kMax[k]);
    }
    info.on = i < upTo && !f.suppressed;
    info.placed = myFits.placed.count(f.id) != 0;
    if (const auto note = myFits.notes.find(f.id); note != myFits.notes.end()) info.note = note->second;
    else if (!read) info.note = "Not readable";
    out.push_back(info);
  }
  return out;
}

const parts::Placements& Document::placements(bool assembled) const {
  static const parts::Placements asModelled;
  return assembled ? myFits.placements : asModelled;
}

FeatureId Document::partOf(FeatureId body) const {
  for (const auto& part : myFits.parts)
    if (std::find(part.second.begin(), part.second.end(), body) != part.second.end()) return part.first;
  return 0;
}

gp_Trsf Document::bodyPlacement(FeatureId body, bool assembled) const {
  if (!assembled) return gp_Trsf();
  const auto at = myFits.placements.find(partOf(body));
  return at == myFits.placements.end() ? gp_Trsf() : at->second;
}

void Document::setAssembled(bool on) {
  transactNotes(on ? "Assembled" : "As modelled", [&] { setProp("assembled", on ? "" : "0"); });
}

// ---------------------------------------------------------------- editing

RecomputeReport Document::setFitValue(FeatureId fit, int which, double value) {
  const Feature* f = feature(fit);
  if (!f || f->kind != FeatureKind::Fit || which < 0 || which > 1) return refused("No such fit");
  if (!std::isfinite(value)) return refused("Not a number");
  return editStep(*this, "Move fit", [&] {
    Feature* g = feature(fit);
    if (!g) return;
    setParam(*g, kValue[which], value, turns(motionOf(propOf(*g, "motion")), which), false);
  });
}

RecomputeReport Document::setFitLimits(FeatureId fit, int which, bool hasMin, double min, bool hasMax, double max) {
  const Feature* f = feature(fit);
  if (!f || f->kind != FeatureKind::Fit || which < 0 || which > 1) return refused("No such fit");
  if (!std::isfinite(min) || !std::isfinite(max)) return refused("Not a number");
  if (hasMin && hasMax && min > max) return refused("Least is over most");
  return editStep(*this, "Fit limits", [&] {
    Feature* g = feature(fit);
    if (!g) return;
    const bool angle = turns(motionOf(propOf(*g, "motion")), which);
    setParam(*g, kHasMin[which], hasMin ? 1 : 0, false, true);
    setParam(*g, kHasMax[which], hasMax ? 1 : 0, false, true);
    setParam(*g, kMin[which], min, angle, false);
    setParam(*g, kMax[which], max, angle, false);
  });
}

RecomputeReport Document::setFitMotion(FeatureId fit, FitMotion motion) {
  const Feature* f = feature(fit);
  if (!f || f->kind != FeatureKind::Fit) return refused("No such fit");
  return editStep(*this, "Fit motion", [&] {
    Feature* g = feature(fit);
    if (!g) return;
    const Motion before = motionOf(propOf(*g, "motion"));
    g->props["motion"] = kMotionName[int(motion)];
    // A value that was a turn is not a slide of as many millimetres: where
    // what a number means changes, it starts again from nothing, unlimited.
    for (int k = 0; k < 2; ++k) {
      const bool angle = turns(motion, k);
      const bool same = angle == turns(before, k) && parts::freedomCount(kindOf(before)) > k &&
                        parts::freedomCount(kindOf(motion)) > k;
      if (same) continue;
      setParam(*g, kValue[k], 0, angle, false);
      setParam(*g, kMin[k], 0, angle, false);
      setParam(*g, kMax[k], 0, angle, false);
      setParam(*g, kHasMin[k], 0, false, true);
      setParam(*g, kHasMax[k], 0, false, true);
    }
  });
}

// ---------------------------------------------------------------- clashes

std::vector<parts::Overlap> Document::clashes(bool assembled, std::string* why) const {
  if (why) why->clear();
  parts::Shapes shapes;
  try {
    // Each part as one shape of all its bodies, as modelled; the bodies in
    // no part together as part 0, which stands still.
    BRep_Builder build;
    std::map<FeatureId, TopoDS_Compound> whole;
    for (const auto& [body, shape] : bodyParts(myBody)) {
      const FeatureId part = partOf(body);
      auto at = whole.find(part);
      if (at == whole.end()) {
        TopoDS_Compound c;
        build.MakeCompound(c);
        at = whole.emplace(part, c).first;
      }
      build.Add(at->second, shape);
    }
    for (const auto& [part, compound] : whole) shapes[part] = compound;
  } catch (const Standard_Failure&) {
    if (why) *why = "The parts could not be measured";
    return {};
  }
  return parts::overlaps(shapes, placements(assembled), why);
}

// --------------------------------------------------------------- placing

void Document::evaluateFits() {
  FitState out;
  const std::size_t upTo = myMarker ? std::min(myMarker, myFeatures.size()) : myFeatures.size();
  auto note = [&](FeatureId id, const std::string& what) {
    if (!out.notes.count(id)) out.notes[id] = what;
  };

  try {
    parts::Assembly all;

    // The parts that are on. A body claimed twice (a file edited by hand;
    // addPart refuses it) stays in the part that comes first.
    bool anyPart = false;
    for (std::size_t i = 0; i < upTo && !anyPart; ++i) anyPart = myFeatures[i].kind == FeatureKind::Part;
    if (anyPart) {
      std::set<FeatureId> there, taken;
      for (const auto& made : bodyParts(myBody)) there.insert(made.first);
      for (std::size_t i = 0; i < upTo; ++i) {
        const Feature& f = myFeatures[i];
        if (f.kind != FeatureKind::Part || f.suppressed) continue;
        std::vector<FeatureId> mine;
        for (FeatureId b : idList(propOf(f, "bodies"))) {
          if (!there.count(b)) note(f.id, "A body is gone");
          else if (!taken.insert(b).second) note(f.id, "A body is in another part");
          else mine.push_back(b);
        }
        out.parts.emplace_back(f.id, mine);
        parts::Part p;
        p.id = f.id;
        p.name = f.name;
        p.bodies = mine;
        all.parts.push_back(p);
      }
    }

    for (std::size_t i = 0; i < myFeatures.size(); ++i) {
      Feature& f = myFeatures[i];
      if (f.kind != FeatureKind::Fit) continue;
      FitRead r;
      const bool read = readFit(f, r);
      // What it stands on, for every fit there is -- on or off, before the
      // marker or after: its two parts and the makers of what it refers to.
      // That is what keeps it after them in the timeline, and takes it with
      // them when one is deleted.
      f.uses.clear();
      auto stands = [&](FeatureId id) {
        if (id && id != f.id && std::find(f.uses.begin(), f.uses.end(), id) == f.uses.end()) f.uses.push_back(id);
      };
      for (const ElementKey& k : f.refs) stands(makerOf(k));
      stands(r.a);
      stands(r.b);
      f.lastResolve = Confidence::Exact;
      if (i >= upTo || f.suppressed) continue;
      if (!read) {
        note(f.id, "Not readable");
        continue;
      }

      // Its numbers, as the names stand at its place in the timeline. (The
      // rebuild does this for the steps it builds; a fit is never one.)
      const std::map<std::string, double>& vars = i < myCache.before.size() ? myCache.before[i].vars : myVars;
      bool numbers = true;
      for (Parameter& q : f.params) {
        if (!q.expression.empty()) {
          double v = 0;
          std::string err;
          if (!sketch::evalExpression(q.expression, vars, v, &err, !q.isAngle && !q.plain, &myAngleVars)) {
            note(f.id, q.name + ": " + err);
            numbers = false;
            break;
          }
          q.value = q.isAngle ? v * M_PI / 180.0 : v;
        }
        if (!std::isfinite(q.value)) {
          note(f.id, "Not a number");
          numbers = false;
          break;
        }
      }
      if (!numbers) continue;

      if ((r.a != 0 && !all.part(r.a)) || (r.b != 0 && !all.part(r.b))) {
        note(f.id, "Part is off");
        continue;
      }
      if (r.a == r.b) {
        note(f.id, "Needs two parts");
        continue;
      }

      // The references, found again on the body as it is now. One that is
      // gone is said, and the fit then places nothing: its part stays where
      // the other fits, or the model, have it.
      bool lost = false;
      for (parts::Frame* frame : {&r.onA, &r.onB}) {
        if (!frame->keyed) continue;
        if (myBody.isNull() || !parts::followFrame(myBody, *frame)) lost = true;
      }
      if (lost) {
        f.lastResolve = Confidence::Lost;
        note(f.id, "Reference lost");
        continue;
      }

      parts::Joint j;
      j.id = f.id;
      j.name = f.name;
      j.kind = kindOf(r.motion);
      j.a = r.a;
      j.b = r.b;
      j.frameA = r.onA;
      j.frameB = r.onB;
      j.axis = parts::Axis::Z;
      j.offset = gp_Vec(0, 0, f.p("offset"));
      j.angle = f.p("angle");
      j.flip = r.flip;
      for (int k = 0; k < parts::freedomCount(j.kind) && k < 2; ++k) {
        parts::Freedom& way = j.freedom[k];
        way.value = f.p(kValue[k]);
        way.hasMin = f.p(kHasMin[k]) != 0;
        way.hasMax = f.p(kHasMax[k]) != 0;
        way.min = f.p(kMin[k]);
        way.max = f.p(kMax[k]);
      }
      all.joints.push_back(j);
      out.frames[f.id] = {r.onA, r.onB};
    }

    if (!all.parts.empty()) {
      const parts::Solved solved = parts::solve(all);
      out.placements = solved.placements;
      out.error = solved.error;
      for (const auto& [id, v] : solved.values) out.used[id] = {v[0], v[1]};
      for (const parts::Held& h : solved.held)
        if (h.freedom < 2) out.held.insert({h.joint, h.freedom});
      for (parts::JointId wrong : solved.misfits) note(wrong, "Does not fit");
      for (const parts::Joint& j : all.joints)
        if (std::find(solved.misfits.begin(), solved.misfits.end(), j.id) == solved.misfits.end()) out.placed.insert(j.id);
    }
  } catch (const Standard_Failure&) {
    // As modelled, and said: never a rebuild that fails because of a fit.
    out.placements.clear();
    out.placed.clear();
    out.error = "The fits could not be placed";
  }
  myFits = std::move(out);
}

}  // namespace fc
