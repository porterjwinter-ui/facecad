// SOLID/PARTS: parts, and the fits that place them.
//
// Placement is a layer over the model, not history (Document's "parts and
// fits"). A Part names bodies; a Fit sets one part against another by two
// picked references, with a typed offset and angle and the motion it allows.
// Neither changes the model, so neither has a ghost: the card's preview is
// the parts themselves, standing where the fit would put them.
//
// Both are ordinary commands -- a card, a preview, one step in the timeline,
// reopened by editing the step -- and can be typed: "part", "fit turn 0 90".
#include "PartPicks.hpp"

#include "../MainWindow.hpp"
#include "../Refs.hpp"
#include "CommandInputs.hpp"
#include "Frames.hpp"

#include "Document.hpp"

#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace cmd {
namespace parts {

namespace {
std::vector<std::pair<fc::ElementKey, gp_Pnt>>& clicks() {
  static std::vector<std::pair<fc::ElementKey, gp_Pnt>> all;
  return all;
}
const gp_Pnt* clickOn(const fc::ElementKey& k) {
  for (const auto& c : clicks())
    if (c.first == k) return &c.second;
  return nullptr;
}
}  // namespace

void notePick(const fc::ElementKey& k, const gp_Pnt& onModel) {
  for (auto& c : clicks())
    if (c.first == k) { c.second = onModel; return; }
  clicks().emplace_back(k, onModel);
}
void forgetPicks() { clicks().clear(); }

}  // namespace parts

namespace {

using Motion = fc::Document::FitMotion;

void setParam(fc::Feature& f, const char* name, double value) {
  for (auto& q : f.params)
    if (q.name == name) q.value = value;
}

// One side of a fit: the place on what was picked, and the part it is on (0:
// on a body that is in no part -- the world, which stands still).
bool sideOf(BuildCtx& c, const char* row, const fc::Document::FitInfo* was, fc::parts::Frame& frame, fc::FeatureId& part) {
  const QString id = QString::fromLatin1(row);
  if (!c.args.hasPick(id)) { c.why = QString("Pick %1").arg(id.toUpper()); return false; }
  const fc::ElementKey key = c.args.pick(id);
  const gp_Pnt* clicked = parts::clickOn(key);
  // A fit being changed, and this side of it left as it was: the reference
  // it has, as it has followed the model since.
  if (was && !clicked)
    if (const fc::Feature* f = c.doc.feature(c.editing)) {
      const auto kept = f->props.find(std::string("pick.") + row);
      const std::vector<fc::ElementKey> keys = kept == f->props.end() ? std::vector<fc::ElementKey>() : fc::decodeKeys(kept->second);
      if (keys.size() == 1 && keys.front() == key) {
        const bool a = row[0] == 'a';
        frame = a ? was->onA : was->onB;
        part = a ? was->a : was->b;
        return true;
      }
    }
  const fc::Resolved r = c.body().resolve(key);
  if (r.conf == fc::Confidence::Lost || r.shapes.empty()) { c.why = "Reference lost"; return false; }
  const TopoDS_Shape sub = r.one();
  fc::FeatureId body = 0;
  for (const auto& [bid, shape] : c.bodies()) {
    TopTools_IndexedMapOfShape cells;
    TopExp::MapShapes(shape, sub.ShapeType(), cells);
    if (cells.Contains(sub)) { body = bid; break; }
  }
  part = body ? c.doc.partOf(body) : 0;
  if (clicked) {
    if (fc::parts::frameAt(c.body(), sub, *clicked, frame)) return true;
  } else {
    // Not clicked (typed, or handed over selected): the middle of it.
    using From = fc::parts::Frame::From;
    const std::vector<fc::parts::Frame> all = fc::parts::framesOf(c.body(), sub);
    for (const auto& f : all)
      if (f.from != From::CylinderStart && f.from != From::CylinderEnd && f.from != From::EdgeStart && f.from != From::EdgeEnd) {
        frame = f;
        return true;
      }
    if (!all.empty()) { frame = all.front(); return true; }
  }
  c.why = "No reference there";
  return false;
}

std::function<bool(const Args&)> limited(std::initializer_list<int> motions) {
  std::vector<int> m(motions);
  return [m](const Args& a) { return a.flag("limits") && std::find(m.begin(), m.end(), a.choice("motion")) != m.end(); };
}

}  // namespace

void registerPartsCommands() {
  using A = Accepts;

  reg({
      "parts.part", "Part", "Part", "",
      "Bodies that move as one. A part changes nothing in the model.",
      {"SOLID", "PARTS", "", true},
      {sel("bodies", "Bodies", A::Body, 1, -1), text("name", "Name")},
      [](BuildCtx& c) {
        const auto ids = frames::bodyIds(c.args.picks("bodies"));
        if (ids.empty()) { c.why = "Pick bodies"; return false; }
        const std::string name = c.args.text("name").trimmed().toStdString();
        // A part being changed gives up its bodies first, to be given them
        // (or others) again: a body is in one part only.
        fc::Feature* old = c.editing ? c.doc.feature(c.editing) : nullptr;
        if (old && old->kind != fc::FeatureKind::Part) old = nullptr;
        std::string kept;
        if (old) { kept = old->props["bodies"]; old->props["bodies"].clear(); }
        std::string why;
        const fc::FeatureId made = c.doc.addPart(name, ids, &why);
        old = old ? c.doc.feature(c.editing) : nullptr;      // (adding one may have moved it)
        if (!made) {
          if (old) old->props["bodies"] = kept;
          c.why = QString::fromStdString(why);
          return false;
        }
        if (old && !name.empty()) old->name = name;
        return true;
      },
      {},
  });

  reg({
      "parts.fit", "Part Fit", "Part Fit", "",
      "Set one part against another by two picked references: face to face, axis to axis, point to point.",
      {"SOLID", "PARTS", "", true},
      {sel("a", "A", A::Face | A::Edge | A::Vertex),
       sel("b", "B", A::Face | A::Edge | A::Vertex),
       shown(choice("motion", "Motion", {"Fixed", "Slide", "Turn", "Both"}, "Fixed")),
       shown(pos("offset", "Offset", 0)),
       shown(ang("angle", "Angle", 0)),
       shown(yesno("flip", "Flip", true)),
       shown(when(yesno("limits", "Limits", false), choiceIs("motion", {1, 2, 3}))),
       shown(when(ang("tmin", "Min", 0), limited({2, 3}))),
       shown(when(ang("tmax", "Max", 90), limited({2, 3}))),
       shown(when(pos("smin", "Min", 0), limited({1}))),
       shown(when(pos("smax", "Max", 10), limited({1}))),
       shown(when(pos("smin2", "Slide min", 0), limited({3}))),
       shown(when(pos("smax2", "Slide max", 10), limited({3})))},
      [](BuildCtx& c) {
        // The fit as it is, when one is being changed.
        std::vector<fc::Document::FitInfo> all;
        const fc::Document::FitInfo* was = nullptr;
        if (c.editing) {
          all = c.doc.fits();
          for (const auto& f : all)
            if (f.id == c.editing) was = &f;
        }
        fc::parts::Frame onA, onB;
        fc::FeatureId a = 0, b = 0;
        if (!sideOf(c, "a", was, onA, a) || !sideOf(c, "b", was, onB, b)) return false;
        if (a == b) { c.why = a ? "One part" : "No part"; return false; }
        const Motion motion = Motion(std::clamp(c.args.choice("motion"), 0, 3));
        const bool turns = motion == Motion::Turn || motion == Motion::Both;
        // The limits, each pair in the unit of what it limits.
        struct Limit { bool on = false; double min = 0, max = 0; } limit[2];
        if (c.args.flag("limits") && motion != Motion::Fixed) {
          limit[0] = turns ? Limit{true, c.args.number("tmin"), c.args.number("tmax")}
                           : Limit{true, c.args.number("smin"), c.args.number("smax")};
          if (motion == Motion::Both) limit[1] = Limit{true, c.args.number("smin2"), c.args.number("smax2")};
          for (const Limit& l : limit)
            if (l.on && l.min > l.max) { c.why = "Min over Max"; return false; }
        }
        const fc::FeatureId made = c.doc.addFit(a, onA, b, onB, motion, c.args.flag("flip"), c.args.number("offset"),
                                                c.args.number("angle"));
        if (!made) { c.why = "No fit"; return false; }
        fc::Feature* f = c.doc.feature(made);
        static const char* const kHasMin[2] = {"hasMin", "hasMin2"};
        static const char* const kHasMax[2] = {"hasMax", "hasMax2"};
        static const char* const kMin[2] = {"min", "min2"};
        static const char* const kMax[2] = {"max", "max2"};
        for (int k = 0; k < 2; ++k) {
          if (!limit[k].on) continue;
          setParam(*f, kHasMin[k], 1);
          setParam(*f, kHasMax[k], 1);
          setParam(*f, kMin[k], limit[k].min);
          setParam(*f, kMax[k], limit[k].max);
        }
        // Where it has been moved to stays, where the number still means
        // what it meant: a turn is a turn, a slide a slide.
        if (was) {
          const bool turned = was->motion == Motion::Turn || was->motion == Motion::Both;
          if (was->motion == motion) {
            setParam(*f, "value", was->value[0]);
            setParam(*f, "value2", was->value[1]);
          } else if (turned && turns) {
            setParam(*f, "value", was->value[0]);
          }
        }
        return true;
      },
      {},
  });

  reg({
      "parts.assembled", "Assembled", "Assembled", "",
      "Show the parts where the fits put them, or as modelled.",
      {"SOLID", "PARTS", "", true},
      {},
      {},
      [](MainWindow& w) { w.setAssembled(!w.document().assembled()); },
  });

  reg({
      "parts.clash", "Clash", "Clash", "",
      "Light the parts that run into each other.",
      {"SOLID", "PARTS", "", false},
      {},
      {},
      [](MainWindow& w) { w.showClash(!w.clashShown()); },
  });

  reg({
      "parts.insert", "Insert Part", "Insert Part", "",
      "A model or another design from a file, as a part of this one.",
      {"SOLID", "PARTS", "", false},
      {},
      {},
      [](MainWindow& w) { w.insertPart(); },
  });
}

}  // namespace cmd
