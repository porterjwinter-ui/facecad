// SOLID/MODIFY, as declarations.
//
// Each is a cmd::Def and nothing else: the ribbon button, the dropdown entry,
// the generated dialog, live preview, the transaction and the undo entry all
// follow from it.
#include "../CommandRegistry.hpp"
#include "CommandInputs.hpp"
#include <QRegularExpression>
#include "Frames.hpp"
#include "Features.hpp"
#include <TopoDS.hxx>
#include <BRepAdaptor_Surface.hxx>
#include "IsoMetric.hpp"
#include "../Refs.hpp"
#include "../Icons.hpp"
#include "../IconKit.hpp"

#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>

#include "Document.hpp"

#include <gp_Dir.hxx>
#include <TopTools_ListOfShape.hxx>   // the list and its iterator (OCCT 8 dropped the iterator's own header)
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopExp.hxx>
#include <gp_Pln.hxx>
#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>

namespace cmd {
namespace {

// The three global directions, offered wherever an axis is needed and no edge
// has been picked. Declared once so no command re-derives them.
const gp_Dir kAxis[3] = {gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Dir(0, 0, 1)};
Input axisChoice(const QString& id = "axis", const QString& label = "Axis",
                 const QString& dflt = "Z") {
  return choice(id, label, {"X", "Y", "Z"}, dflt);
}

// A round or a bevel that starts at a size the picked edges have room for:
// a tenth of the room there, as a round number, times `times`. `own` is the
// selection it is the size of; with nothing in it there is nothing to go by,
// and the size is not in play.
Input fitsEdges(Input in, const QString& own, double times = 1) {
  return fitted(std::move(in), [own, times](const fc::Document&, const fc::Body& base, const Args& a, double& out) {
    double size = 0;
    if (!frames::blendSize(base, a.picks(own), size)) return false;
    out = size * times;
    return true;
  });
}

// A wall that suits the body being hollowed: a twentieth of the smallest way
// across the body the first picked face is on, as a round number.
bool wallFor(const fc::Document& doc, const fc::Body& base, const Args& a, double& out) {
  if (!a.hasPick("faces") || base.isNull()) return false;
  const fc::Resolved r = base.resolve(a.pick("faces"));
  if (r.conf == fc::Confidence::Lost || r.shapes.empty()) return false;
  double least = 0;
  try {
    for (const auto& [id, shape] : doc.bodyParts(base)) {
      bool here = false;
      for (TopExp_Explorer e(shape, TopAbs_FACE); e.More() && !here; e.Next()) here = e.Current().IsSame(r.one());
      if (here) { least = frames::leastExtent(shape); break; }
    }
    if (!(least > 0)) least = frames::leastExtent(base.shape());
  } catch (const Standard_Failure&) { return false; }
  if (!(least > 0)) return false;
  out = frames::roundNumber(least / 20);
  return out > 0;
}
gp_Dir axisOf(const Args& a, const QString& id = "axis") {
  return kAxis[std::clamp(a.choice(id), 0, 2)];
}

}  // namespace

void registerModifyCommands() {
  // ---- draft -------------------------------------------------------------
  reg({
      "modify.draft", "Draft", "Draft", "",
      "Taper faces so a moulded part can leave its tool.",
      {"SOLID", "MODIFY", "", false},
      {sel("faces", "Faces", Accepts::Face, 1, -1),
       sel("plane", "Plane", Accepts::PlanarFace | Accepts::Plane, 0, 1),
       ang("angle", "Angle", 3),
       when(axisChoice("pull", "Pull", "Z"), [](const Args& a) { return !a.hasPick("plane"); }),
       yesno("flip", "Flip", false),
       yesno("parting", "Parting", false),
       when(choice("sides", "Sides", {"Symmetric", "Two Sides"}, "Symmetric"), flagIs("parting")),
       when(ang("angle2", "Angle 2", 3), [](const Args& a) { return a.flag("parting") && a.choice("sides") == 1; })},
      [](BuildCtx& c) {
        auto picks = c.args.picks("faces");
        if (picks.empty()) { c.why = "Select the faces to taper."; return false; }
        // The fixed plane sets the pull direction too, as in Fusion; it
        // stays its size while the faces lean away from it.
        gp_Dir pull = axisOf(c.args, "pull");
        gp_Pln fixed;
        const bool hasPlane = c.args.hasPick("plane") && frames::planeOf(c.doc, c.body(), c.args.pick("plane"), fixed);
        if (hasPlane) pull = fixed.Axis().Direction();
        if (c.args.flag("flip")) pull.Reverse();
        const fc::FeatureId id = c.doc.addDraft(picks, c.args.number("angle"), pull);
        if (hasPlane) {
          fc::Feature* f = c.doc.feature(id);
          f->setP("fixed", 1);
          f->setP("parting", c.args.flag("parting") ? 1 : 0);
          if (c.args.choice("sides") == 1) f->setP("angle2", c.args.number("angle2"));
          f->planeOrigin = fixed.Location();
          f->planeNormal = pull;
        } else if (c.args.flag("parting")) {
          c.why = "A parting line draft needs the fixed plane it parts at.";
          return false;
        }
        return true;
      },
      {},
  });

  // ---- scale -------------------------------------------------------------
  reg({
      "modify.scale", "Scale", "Scale", "",
      "Resize the body, uniformly or per axis.",
      {"SOLID", "MODIFY", "", false},
      {sel("bodies", "Bodies", Accepts::Body, 0, -1),
       sel("point", "Point", Accepts::Vertex | Accepts::Point | Accepts::SketchCurve, 0, 1),
       choice("mode", "Type", {"Uniform", "Non Uniform"}, "Uniform"),
       when(ratio("s", "Factor", 1.5), choiceIs("mode", {0})),
       when(ratio("sx", "X", 1), choiceIs("mode", {1})), when(ratio("sy", "Y", 1), choiceIs("mode", {1})),
       when(ratio("sz", "Z", 1), choiceIs("mode", {1}))},
      [](BuildCtx& c) {
        gp_Pnt about(0, 0, 0);
        if (c.args.hasPick("point") && !frames::pointOf(c.doc, c.body(), c.args.pick("point"), about)) {
          c.why = "No point there to scale about.";
          return false;
        }
        fc::FeatureId id = 0;
        if (c.args.choice("mode") == 0) {
          const double s = c.args.number("s");
          id = c.doc.addScale(s, s, s);
        } else {
          id = c.doc.addScale(c.args.number("sx"), c.args.number("sy"),
                              c.args.number("sz"));
        }
        c.doc.feature(id)->axisOrigin = about;
        c.doc.setTargetBodies(id, frames::bodyIds(c.args.picks("bodies")));
        return true;
      },
      {},
  });

  // ---- split body --------------------------------------------------------
  reg({
      "modify.splitbody", "Split Body", "Split Body", "",
      "Cut the body with a plane.",
      {"SOLID", "MODIFY", "", false},
      {sel("tool", "Tool", Accepts::Face | Accepts::Plane, 0, 1),
       axisChoice("normal", "Normal", "Z"),
       pos("at", "Offset", 0),
       yesno("both", "Both", true)},
      [](BuildCtx& c) {
        if (c.args.hasPick("tool")) {
          const auto& k = c.args.pick("tool");
          if (refs::isCell(k)) { c.doc.addSplitBodyByFace(k, c.args.flag("both")); return true; }
          gp_Pln pl;
          if (!frames::planeOf(c.doc, c.body(), k, pl)) { c.why = "That plane cannot be used."; return false; }
          c.doc.addSplitBody(pl.Location(), pl.Axis().Direction(), c.args.flag("both"));
          return true;
        }
        const gp_Dir n = axisOf(c.args, "normal");
        const double d = c.args.number("at");
        c.doc.addSplitBody(gp_Pnt(n.X() * d, n.Y() * d, n.Z() * d), n,
                           c.args.flag("both"));
        return true;
      },
      {},
  });

  // ---- thicken -----------------------------------------------------------
  reg({
      "modify.thicken", "Thicken", "Thicken", "",
      "Offset every face outward, giving a thicker solid.",
      {"SOLID", "MODIFY", "", false},
      {sel("bodies", "Bodies", Accepts::Body, 0, -1), dist("t", "Thickness", 2)},
      [](BuildCtx& c) {
        const fc::FeatureId id = c.doc.addThicken(c.args.number("t"));
        c.doc.setTargetBodies(id, frames::bodyIds(c.args.picks("bodies")));
        return true;
      },
      {},
  });

  // ---- offset face -------------------------------------------------------
  {
    Def d{
      "modify.offsetface", "Press Pull", "Press Pull", "Q",
      "Pull a face to move it, an edge to round it, a profile to extrude it.",
      {"SOLID", "MODIFY", "", true},
      {sel("faces", "Pick", Accepts::Face | Accepts::Edge | Accepts::Profile | Accepts::Text, 1, -1),
       // Pulled on an edge it is a round, and starts at one that fits there.
       fitted(dist("d", "Distance", 2), [](const fc::Document&, const fc::Body& base, const Args& a, double& out) {
         std::vector<fc::ElementKey> edges;
         for (const auto& k : a.picks("faces")) if (refs::isCell(k) && k.kind == fc::Kind::Edge) edges.push_back(k);
         return !edges.empty() && frames::blendSize(base, edges, out);
       })},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("faces");
        if (picks.empty()) { c.why = "Select a face, an edge or a profile."; return false; }
        const double d = c.args.number("d");
        // What was picked decides what Press Pull does, as in Fusion: one
        // tool, three behaviours.
        std::vector<fc::ElementKey> edges;
        for (const auto& k : picks) {
          if (refs::isProfile(k) || refs::isText(k)) continue;       // below, together
          else if (k.kind == fc::Kind::Edge) edges.push_back(k);
          // Each face is its own feature, so any one of them can be edited or
          // rolled back later without disturbing the others.
          else c.doc.addOffsetFace(k, d);
        }
        if (!edges.empty()) {
          if (d <= 0) { c.why = "A fillet needs a positive radius."; return false; }
          c.doc.addFilletEx(edges, 0, d, d, true);
        }
        if (const frames::Regions regions = frames::regionsOf(picks); regions.any()) {
          const fc::FeatureId pad = c.doc.addPad(regions.sketch, d, c.body().isNull() ? 0 : 1);
          frames::keepRegions(*c.doc.feature(pad), regions);
        }
        return true;
      },
      {},
  };
    // The arrow on the face: drag it out to pull, in to push.
    Manipulator m;
    m.input = "d";
    m.frame = [](const fc::Document& doc, const fc::Body& base, const Args& a, Frame& f) {
      if (!a.hasPick("faces")) return false;
      const auto& k = a.pick("faces");
      if (k.kind == fc::Kind::Edge && refs::isCell(k)) return frames::edgeFrame(base, k, f.origin, f.dir);
      return frames::pickFrame(doc, base, {k}, f.origin, f.dir);
    };
    d.manips = {m};
    reg(std::move(d));
  }

  // ---- fillet and chamfer ------------------------------------------------
  {
    Def d{
      "modify.fillet", "Fillet", "Fillet", "F",
      "Fillet edges: a constant radius, a chord length, or a radius that runs from one size to another; up to three sets of edges, each with its own radius.",
      {"SOLID", "MODIFY", "", true},
      {sel("edges", "Edges", Accepts::Edge | Accepts::Face, 1, -1),
       choice("type", "Type", {"Constant", "Chord Length", "Variable", "Full Round"}, "Constant"),
       when(fitsEdges(len("r", "Radius", 3), "edges"), choiceIs("type", {0, 1, 2})),
       when(fitsEdges(len("r2", "End Radius", 6), "edges", 2), choiceIs("type", {2})),
       when(yesno("chain", "Chain", true), choiceIs("type", {0, 1, 2})),
       when(sel("set2", "Edges 2", Accepts::Edge | Accepts::Face, 0, -1), choiceIs("type", {0})),
       when(fitsEdges(len("size2", "Radius 2", 5), "set2"), choiceIs("type", {0})),
       when(sel("set3", "Edges 3", Accepts::Edge | Accepts::Face, 0, -1), choiceIs("type", {0})),
       when(fitsEdges(len("size3", "Radius 3", 8), "set3"), choiceIs("type", {0}))},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("edges");
        if (picks.empty()) { c.why = "Select edges or a face to round."; return false; }
        std::vector<fc::ElementKey> all = picks;
        std::string sizes;
        const bool sets = c.args.choice("type") == 0 && (!c.args.picks("set2").empty() || !c.args.picks("set3").empty());
        if (sets) {
          auto add = [&](const QString& id, double size) {
            const auto& ps = id.isEmpty() ? picks : c.args.picks(id);
            if (!id.isEmpty()) all.insert(all.end(), ps.begin(), ps.end());
            for (std::size_t i = 0; i < ps.size(); ++i) sizes += (sizes.empty() ? "" : ",") + std::to_string(size);
          };
          add({}, c.args.number("r"));
          add("set2", c.args.number("size2"));
          add("set3", c.args.number("size3"));
        }
        const fc::FeatureId id = c.doc.addFilletEx(all, c.args.choice("type"), c.args.number("r"), c.args.number("r2"),
                                                   c.args.flag("chain"));
        if (sets) c.doc.feature(id)->props["pickSizes"] = sizes;
        return true;
      },
      {},
  };
    // An arrow off the edge, into the material: the round grows as it is
    // pulled in. For a picked face it stands on the longest edge round it.
    Manipulator m;
    m.input = "r";
    m.frame = [](const fc::Document&, const fc::Body& base, const Args& a, Frame& f) {
      if (a.choice("type") == 3) return false;          // a full round has no radius to pull
      return frames::blendFrame(base, a.picks("edges"), f.origin, f.dir);
    };
    d.manips = {m};
    reg(std::move(d));
  }

  reg({
      "modify.rulefillet", "Rule Fillet", "Rule Fillet", "",
      "Fillet by rule: every edge of the chosen faces, or only the edges between two sets of faces.",
      {"SOLID", "MODIFY", "", false},
      {sel("faces", "Faces", Accepts::Face, 1, -1),
       sel("between", "Between", Accepts::Face, 0, -1),
       fitsEdges(len("r", "Radius", 2), "faces")},
      [](BuildCtx& c) {
        const fc::Body& body = c.body();
        std::vector<TopoDS_Shape> setA, setB;
        for (const auto& k : c.args.picks("faces")) { const auto r = body.resolve(k); for (const auto& f : r.shapes) setA.push_back(f); }
        for (const auto& k : c.args.picks("between")) { const auto r = body.resolve(k); for (const auto& f : r.shapes) setB.push_back(f); }
        if (setA.empty()) { c.why = "Pick the faces."; return false; }
        TopTools_IndexedDataMapOfShapeListOfShape ef;
        TopExp::MapShapesAndAncestors(body.shape(), TopAbs_EDGE, TopAbs_FACE, ef);
        auto in = [](const std::vector<TopoDS_Shape>& set, const TopoDS_Shape& f) {
          for (const auto& g : set) if (g.IsSame(f)) return true;
          return false;
        };
        std::vector<fc::ElementKey> edges;
        for (int i = 1; i <= ef.Extent(); ++i) {
          bool a = false, b = false, other = false;
          for (TopTools_ListIteratorOfListOfShape it(ef(i)); it.More(); it.Next()) {
            if (in(setA, it.Value())) a = true;
            else if (in(setB, it.Value())) b = true;
            else other = true;
          }
          // Between the sets; or, with no second set, any edge of the first.
          const bool take = setB.empty() ? a : (a && b);
          (void)other;
          fc::ElementKey k;
          if (take && body.keyOf(ef.FindKey(i), k)) edges.push_back(k);
        }
        if (edges.empty()) { c.why = "No edges match that rule."; return false; }
        c.doc.addFilletEx(edges, 0, c.args.number("r"), c.args.number("r"), false);
        return true;
      },
      {},
  });

  {
    Def d{
      "modify.offsetfaces", "Offset Face", "Offset Face", "",
      "Move faces along their normals by a distance.",
      {"SOLID", "MODIFY", "", false},
      {sel("faces", "Faces", Accepts::Face, 1, -1), dist("d", "Distance", 2)},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("faces");
        if (picks.empty()) { c.why = "Pick the faces."; return false; }
        for (const auto& k : picks) c.doc.addOffsetFace(k, c.args.number("d"));
        return true;
      },
      {},
    };
    Manipulator m;
    m.input = "d";
    m.frame = [](const fc::Document&, const fc::Body& base, const Args& a, Frame& f) {
      return a.hasPick("faces") && frames::faceFrame(base, a.pick("faces"), f.origin, f.dir);
    };
    d.manips = {m};
    reg(std::move(d));
  }

  {
    Def d{
      "modify.chamfer", "Chamfer", "Chamfer", "",
      "Chamfer edges: an equal distance, two distances, or a distance and an angle; up to three sets of edges, each with its own distance.",
      {"SOLID", "MODIFY", "", true},
      {sel("edges", "Edges", Accepts::Edge | Accepts::Face, 1, -1),
       choice("type", "Type", {"Equal Distance", "Two Distances", "Distance and Angle"}, "Equal Distance"),
       fitsEdges(len("d", "Distance", 2), "edges"),
       when(fitsEdges(len("d2", "Distance 2", 3), "edges"), choiceIs("type", {1})),
       when(ang("angle", "Angle", 45), choiceIs("type", {2})),
       when(yesno("flip", "Flip", false), choiceIs("type", {1, 2})),
       yesno("chain", "Chain", true),
       when(sel("set2", "Edges 2", Accepts::Edge | Accepts::Face, 0, -1), choiceIs("type", {0})),
       when(fitsEdges(len("size2", "Set 2", 3), "set2"), choiceIs("type", {0})),
       when(sel("set3", "Edges 3", Accepts::Edge | Accepts::Face, 0, -1), choiceIs("type", {0})),
       when(fitsEdges(len("size3", "Set 3", 4), "set3"), choiceIs("type", {0}))},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("edges");
        if (picks.empty()) { c.why = "Select edges or a face to bevel."; return false; }
        std::vector<fc::ElementKey> all = picks;
        std::string sizes;
        const bool sets = c.args.choice("type") == 0 && (!c.args.picks("set2").empty() || !c.args.picks("set3").empty());
        if (sets) {
          auto add = [&](const QString& id, double size) {
            const auto& ps = id.isEmpty() ? picks : c.args.picks(id);
            if (!id.isEmpty()) all.insert(all.end(), ps.begin(), ps.end());
            for (std::size_t i = 0; i < ps.size(); ++i) sizes += (sizes.empty() ? "" : ",") + std::to_string(size);
          };
          add({}, c.args.number("d"));
          add("set2", c.args.number("size2"));
          add("set3", c.args.number("size3"));
        }
        const fc::FeatureId id = c.doc.addChamferEx(all, c.args.choice("type"), c.args.number("d"), c.args.number("d2"),
                                                    c.args.number("angle"), c.args.flag("flip"), c.args.flag("chain"));
        if (sets) c.doc.feature(id)->props["pickSizes"] = sizes;
        return true;
      },
      {},
  };
    Manipulator m;
    m.input = "d";
    m.frame = [](const fc::Document&, const fc::Body& base, const Args& a, Frame& f) {
      return frames::blendFrame(base, a.picks("edges"), f.origin, f.dir);
    };
    d.manips = {m};
    reg(std::move(d));
  }

  // ---- shell -------------------------------------------------------------
  {
    Def d{
      "modify.shell", "Shell", "Shell", "",
      "Shell the body, opening the selected faces.",
      {"SOLID", "MODIFY", "", true},
      {sel("faces", "Faces", Accepts::Face, 1, -1),
       fitted(len("t", "Thickness", 2), wallFor),
       choice("side", "Direction", {"Inside", "Outside", "Both"}, "Inside"),
       when(fitted(len("t2", "Outer Wall", 2), wallFor), choiceIs("side", {2})),
       choice("join", "Type", {"Sharp Offset", "Rounded Offset"}, "Sharp Offset")},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("faces");
        if (picks.empty()) { c.why = "Select the faces to open."; return false; }
        // Thickness is SIGNED in the kernel: negative hollows inward, which is
        // what "shell to 2mm" means. The dialog asks the question the user
        // actually has rather than making them know that.
        const double t = c.args.number("t");
        const int side = c.args.choice("side");
        // The thickness as typed, and which side: kept as typed it can stay
        // tied to a parameter ("wall"), where negated to mean "inside" it
        // could not.
        const fc::FeatureId id = c.doc.addShell(picks, t);
        fc::Feature* f = c.doc.feature(id);
        f->setP("side", side);
        if (side == 2) f->setP("t2", c.args.number("t2"));
        f->setP("rounded", c.args.choice("join") == 1 ? 1 : 0);
        return true;
      },
      {},
  };
    // The wall thickness, as an arrow into the part from the opened face.
    Manipulator m;
    m.input = "t";
    m.frame = [](const fc::Document&, const fc::Body& base, const Args& a, Frame& f) {
      if (!a.hasPick("faces") || !frames::faceFrame(base, a.pick("faces"), f.origin, f.dir)) return false;
      if (a.choice("side") == 0) f.dir.Reverse();
      return true;
    };
    d.manips = {m};
    reg(std::move(d));
  }

  // ---- move / copy -------------------------------------------------------
  {
    Def d{
      "modify.move", "Move/Copy", "Move/Copy", "M",
      "Move or turn bodies, optionally as a copy. With no bodies picked, everything moves.",
      {"SOLID", "MODIFY", "", false},
      {sel("bodies", "Bodies", Accepts::Body, 0, -1),
       choice("mtype", "Type", {"Free Move", "Translate", "Rotate", "Point to Point"}, "Free Move"),
       when(dist("dx", "X", 0), choiceIs("mtype", {0, 1})),
       when(dist("dy", "Y", 0), choiceIs("mtype", {0, 1})),
       when(dist("dz", "Z", 10), choiceIs("mtype", {0, 1})),
       when(axisChoice("axis", "About", "Z"), choiceIs("mtype", {0, 2})),
       when(ang("angle", "Angle", 0), choiceIs("mtype", {0, 2})),
       when(pos("ox", "Pivot X", 0), choiceIs("mtype", {0, 2})),
       when(pos("oy", "Pivot Y", 0), choiceIs("mtype", {0, 2})),
       when(pos("oz", "Pivot Z", 0), choiceIs("mtype", {0, 2})),
       when(sel("from", "From", Accepts::Vertex | Accepts::Point | Accepts::SketchCurve | Accepts::Edge, 0, 1), choiceIs("mtype", {0, 3})),
       when(sel("to", "To", Accepts::Vertex | Accepts::Point | Accepts::SketchCurve | Accepts::Edge, 0, 1), choiceIs("mtype", {0, 3})),
       yesno("copy", "Copy", false)},
      [](BuildCtx& c) {
        const int type = c.args.choice("mtype");
        gp_Vec v(c.args.number("dx"), c.args.number("dy"), c.args.number("dz"));
        if (type == 2 || type == 3) v = gp_Vec(0, 0, 0);
        if (type == 3 && !(c.args.hasPick("from") && c.args.hasPick("to"))) { c.why = "Pick the point to move from, then where to."; return false; }
        if ((type == 0 || type == 3) && c.args.hasPick("from") && c.args.hasPick("to")) {
          // Point to point: the move is from one picked point to the other.
          gp_Pnt a, b;
          if (!frames::pointOf(c.doc, c.body(), c.args.pick("from"), a) ||
              !frames::pointOf(c.doc, c.body(), c.args.pick("to"), b)) { c.why = "Pick two points."; return false; }
          v = gp_Vec(a, b);
        }
        const double a = type == 1 || type == 3 ? 0.0 : c.args.number("angle");
        if (v.Magnitude() < 1e-9 && std::fabs(a) < 1e-12) {
          c.why = "Nothing would move: give a distance or an angle.";
          return false;
        }
        c.doc.addMoveEx(v, axisOf(c.args, "axis"),
                        gp_Pnt(c.args.number("ox"), c.args.number("oy"), c.args.number("oz")), a,
                        c.args.flag("copy"), frames::bodyIds(c.args.picks("bodies")));
        return true;
      },
      {},
  };
    // The rotation ring: about the chosen axis, through the pivot.
    {
      Manipulator ring;
      ring.type = Manipulator::Type::Angular;
      ring.input = "angle";
      ring.frame = [](const fc::Document& doc, const fc::Body& base, const Args& a, Frame& f) {
        if (a.choice("mtype") == 1 || a.choice("mtype") == 3) return false;
        Bnd_Box bb;
        const auto ids = frames::bodyIds(a.picks("bodies"));
        for (const auto& b : doc.bodies())
          if (ids.empty() || std::find(ids.begin(), ids.end(), b.id) != ids.end()) BRepBndLib::Add(b.shape, bb);
        if (bb.IsVoid() && !base.isNull()) BRepBndLib::Add(base.shape(), bb);
        if (bb.IsVoid()) return false;
        f.origin = gp_Pnt(a.number("ox"), a.number("oy"), a.number("oz"));
        f.dir = axisOf(a, "axis");
        f.ref = std::fabs(f.dir.X()) < 0.9 ? gp_Dir(gp_Vec(f.dir).Crossed(gp_Vec(1, 0, 0))) : gp_Dir(gp_Vec(f.dir).Crossed(gp_Vec(0, 1, 0)));
        f.radius = 0.6 * std::sqrt(bb.SquareExtent()) / 2 + 1;
        return true;
      };
      d.manips.push_back(ring);
    }
    // Three arrows, one per axis, from the middle of what moves.
    for (int k = 0; k < 3; ++k) {
      Manipulator m;
      m.input = k == 0 ? "dx" : k == 1 ? "dy" : "dz";
      m.frame = [k](const fc::Document& doc, const fc::Body& base, const Args& a, Frame& f) {
        if (a.choice("mtype") == 2 || a.choice("mtype") == 3) return false;
        Bnd_Box bb;
        const auto ids = frames::bodyIds(a.picks("bodies"));
        for (const auto& b : doc.bodies())
          if (ids.empty() || std::find(ids.begin(), ids.end(), b.id) != ids.end()) BRepBndLib::Add(b.shape, bb);
        if (bb.IsVoid() && !base.isNull()) BRepBndLib::Add(base.shape(), bb);
        if (bb.IsVoid()) return false;
        double x0, y0, z0, x1, y1, z1;
        bb.Get(x0, y0, z0, x1, y1, z1);
        f.origin = gp_Pnt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
        f.dir = kAxis[k];
        return true;
      };
      d.manips.push_back(m);
    }
    reg(std::move(d));
  }

  // ---- align -------------------------------------------------------------
  reg({
      "modify.align", "Align", "Align", "",
      "Move bodies so a face, edge or point of theirs meets one elsewhere.",
      {"SOLID", "MODIFY", "", false},
      {sel("bodies", "Bodies", Accepts::Body, 1, -1),
       sel("from", "From", Accepts::Face | Accepts::Edge | Accepts::Vertex | Accepts::Point, 1, 1),
       sel("to", "To", Accepts::Face | Accepts::Edge | Accepts::Vertex | Accepts::Point | Accepts::Plane, 1, 1),
       yesno("flip", "Flip", false),
       yesno("copy", "Copy", false)},
      [](BuildCtx& c) {
        if (!c.args.hasPick("from") || !c.args.hasPick("to")) { c.why = "Pick what to align, then what to align it to."; return false; }
        const auto& from = c.args.pick("from");
        const auto& to = c.args.pick("to");
        gp_Pnt a, b;
        gp_Vec rotAxis;
        double angle = 0;
        gp_Pln pa, pb;
        gp_Ax1 la, lb;
        const fc::Body& body = c.body();
        if (frames::planeOf(c.doc, body, from, pa) && frames::planeOf(c.doc, body, to, pb)) {
          // Face to face: the faces meet, normals opposed, middles together.
          gp_Dir na = pa.Axis().Direction(), nb = pb.Axis().Direction().Reversed();
          if (c.args.flag("flip")) nb.Reverse();
          frames::pointOf(c.doc, body, from, a);
          b = pb.Location();
          if (refs::isCell(to)) frames::pointOf(c.doc, body, to, b);
          const double cosA = std::clamp(gp_Vec(na).Dot(gp_Vec(nb)), -1.0, 1.0);
          angle = std::acos(cosA);
          rotAxis = gp_Vec(na).Crossed(gp_Vec(nb));
          if (rotAxis.Magnitude() < 1e-9) rotAxis = angle > 1 ? gp_Vec(gp_Dir(gp_Vec(na).Crossed(gp_Vec(0.577, 0.578, 0.576)))) : gp_Vec(0, 0, 1);
          // Then along the target's normal only: the face lands in the plane.
          gp_Pnt aRot = a;
          b = aRot.Translated(gp_Vec(pb.Axis().Direction()) * gp_Vec(aRot, pb.Location()).Dot(gp_Vec(pb.Axis().Direction())));
          if (refs::isCell(to)) frames::pointOf(c.doc, body, to, b);
        } else if (frames::axisOf(c.doc, body, from, la) && frames::axisOf(c.doc, body, to, lb) &&
                   from.kind == fc::Kind::Edge && to.kind == fc::Kind::Edge) {
          // Edge to edge: directions matched, middles together.
          frames::pointOf(c.doc, body, from, a);
          frames::pointOf(c.doc, body, to, b);
          gp_Dir da = la.Direction(), db = lb.Direction();
          if (c.args.flag("flip")) db.Reverse();
          angle = std::acos(std::clamp(gp_Vec(da).Dot(gp_Vec(db)), -1.0, 1.0));
          rotAxis = gp_Vec(da).Crossed(gp_Vec(db));
          if (rotAxis.Magnitude() < 1e-9) rotAxis = gp_Vec(0, 0, 1);
        } else {
          // Point to point.
          if (!frames::pointOf(c.doc, body, from, a) || !frames::pointOf(c.doc, body, to, b)) {
            c.why = "Those cannot be aligned."; return false;
          }
        }
        const gp_Dir axis = rotAxis.Magnitude() > 1e-12 ? gp_Dir(rotAxis) : gp_Dir(0, 0, 1);
        c.doc.addMoveEx(gp_Vec(a, b), axis, a, angle, c.args.flag("copy"), frames::bodyIds(c.args.picks("bodies")));
        return true;
      },
      {},
  });

  // ---- hole --------------------------------------------------------------
  //
  // ONE feature, not a cylinder plus a cut plus a counterbore plus another
  // cut. "Make that hole 2mm wider" has to be one edit, and it must not be
  // possible to roll the timeline to a state where half a hole exists.
  reg({
      "modify.hole", "Hole", "Hole", "H",
      "Drill holes on a flat face or at sketch points: simple, counterbored, countersunk or counterdrilled, to ISO sizes.",
      {"SOLID", "CREATE", "", true},
      {sel("face", "At", Accepts::PlanarFace | Accepts::SketchCurve, 1, -1),
       choice("type", "Type", {"Simple", "Counterbore", "Countersink", "Counterdrill"}, "Simple"),
       choice("size", "Size", iso::names("Custom"), "Custom"),
       when(choice("fit", "Fit", {"Tapped", "Clearance Close", "Clearance Normal", "Clearance Loose"}, "Clearance Normal"),
            [](const Args& a) { return a.choice("size") > 0; }),
       when(len("dia", "Diameter", 6), choiceIs("size", {0})),
       pos("depth", "Depth", 0),
       when(len("headDia", "Head Diameter", 11), choiceIs("type", {1, 2, 3})),
       when(len("headDepth", "Head Depth", 4), choiceIs("type", {1, 3})),
       when(ang("sink", "Head Angle", 90), choiceIs("type", {2, 3})),
       when(ang("tip", "Tip", 118), [](const Args& a) { return a.number("depth") > 0; }),
       // Which way to drill is a question for sketch points; a hole on a face
       // goes into the face. Where on the face is a fraction of it, not a
       // length, and is asked only of a face.
       when(yesno("flip", "Flip", false),
            [](const Args& a) { return a.picks("face").empty() || !refs::isCell(a.picks("face").front()); }),
       when(ratio("u", "Across", 0.5),
            [](const Args& a) { return a.picks("face").empty() || refs::isCell(a.picks("face").front()); }),
       when(ratio("v", "Along", 0.5),
            [](const Args& a) { return a.picks("face").empty() || refs::isCell(a.picks("face").front()); })},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("face");
        if (picks.empty()) { c.why = "Select a flat face, or the points of a sketch."; return false; }
        double dia = c.args.number("dia"), headDia = c.args.number("headDia"), headDepth = c.args.number("headDepth");
        const int size = c.args.choice("size");
        const int type = c.args.choice("type");
        if (size > 0) {
          // A standard size fills in the numbers, as the standard says.
          const iso::Size& z = iso::sizes()[std::size_t(size - 1)];
          const int fit = c.args.choice("fit");
          dia = fit == 0 ? z.tap : fit == 1 ? z.close : fit == 2 ? z.normal : z.loose;
          if (type == 1 || type == 3) { headDia = z.cboreD; headDepth = z.cboreDepth; }
          if (type == 2) headDia = z.csinkD;
        }
        const double tip = c.args.number("depth") > 0 ? c.args.number("tip") : 0.0;
        if (refs::isCell(picks.front())) {
          // One hole, one face: nothing picked is dropped without a word.
          if (picks.size() > 1) {
            c.why = "A hole on a face takes one face. For several holes, pick sketch points.";
            return false;
          }
          c.doc.addHole(picks.front(), fc::Document::HoleType(type), dia, c.args.number("depth"), headDia, headDepth,
                        c.args.number("sink"), std::clamp(c.args.number("u", 0.5), 0.0, 1.0),
                        std::clamp(c.args.number("v", 0.5), 0.0, 1.0), tip);
          return true;
        }
        const fc::FeatureId sk = picks.front().feature;
        std::vector<std::uint64_t> pts;
        for (const auto& k : picks) {
          if (refs::isCurve(k) && k.feature == sk) pts.push_back(k.seed);
          else { c.why = "Pick the points of one sketch, or one face."; return false; }
        }
        if (pts.empty()) { c.why = "Pick sketch points (or circles, drilled at their centres)."; return false; }
        c.doc.addPointHoles(sk, pts, type, dia, c.args.number("depth"), headDia, headDepth, c.args.number("sink"), tip,
                            c.args.flag("flip"));
        return true;
      },
      {},
  });

  // ---- emboss, rib, web, thread ------------------------------------------
  reg({
      "solid.emboss", "Emboss", "Emboss", "",
      "Raise or sink sketch profiles or text onto a face, flat or curved.",
      {"SOLID", "CREATE", "", false},
      {sel("profiles", "Profiles", Accepts::Profile | Accepts::Text, 1, -1),
       sel("onface", "Face", Accepts::Face, 1, 1),
       choice("type", "Type", {"Emboss", "Deboss"}, "Emboss"),
       len("depth", "Depth", 1),
       ang("rotate", "Rotation", 0),
       pos("shiftX", "Horizontal", 0),
       pos("shiftY", "Vertical", 0)},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("profiles");
        if (picks.empty() || !c.args.hasPick("onface")) { c.why = "Pick the profiles, then the face."; return false; }
        const frames::Regions regions = frames::regionsOf(picks);
        if (!regions.any()) { c.why = "Pick the profiles, then the face."; return false; }
        const fc::FeatureId id = c.doc.addEmboss(regions.sketch, regions.places, c.args.pick("onface"),
                                                 c.args.number("depth"), c.args.choice("type") == 1);
        fc::Feature* f = c.doc.feature(id);
        frames::keepRegions(*f, regions);
        f->setP("rotate", c.args.number("rotate"));
        for (auto& q : f->params) if (q.name == "rotate") q.isAngle = true;
        f->setP("shiftX", c.args.number("shiftX"));
        f->setP("shiftY", c.args.number("shiftY"));
        return true;
      },
      {},
  });

  for (int web = 0; web < 2; ++web)
    reg({
        web ? "solid.web" : "solid.rib", web ? "Web" : "Rib", web ? "Web" : "Rib", "",
        web ? "Thin walls from several sketch curves, each grown to the body."
            : "A thin wall from a sketch curve, grown in its plane until it meets the body.",
        {"SOLID", "CREATE", "", false},
        {sel("curves", "Curves", Accepts::SketchCurve, 1, -1),
         len("t", "Thickness", 2),
         choice("side", "Side", {"Symmetric", "One Side", "Other Side"}, "Symmetric")},
        [web](BuildCtx& c) {
          const auto& picks = c.args.picks("curves");
          if (picks.empty()) { c.why = "Pick the sketch curves."; return false; }
          const fc::FeatureId sk = picks.front().feature;
          std::vector<std::uint64_t> ids;
          for (const auto& k : picks) if (refs::isCurve(k) && k.feature == sk) ids.push_back(k.seed);
          c.doc.addRib(sk, ids, c.args.number("t"), c.args.choice("side"), web == 1);
          return true;
        },
        {},
    });

  reg({
      "solid.thread", "Thread", "Thread", "",
      "A screw thread on a cylindrical face, cosmetic or modelled, ISO metric or a pitch of your own.",
      {"SOLID", "CREATE", "", false},
      {sel("face", "Face", Accepts::Face, 1, 1),
       choice("size", "Size", iso::names("From the face"), "From the face"),
       len("pitch", "Pitch", 1.25),
       pos("length", "Length", 0),
       choice("hand", "Hand", {"Right", "Left"}, "Right"),
       yesno("modeled", "Modeled", true)},
      [](BuildCtx& c) {
        if (!c.args.hasPick("face")) { c.why = "Pick a cylindrical face."; return false; }
        double pitch = c.args.number("pitch");
        QString name = QString("custom x%1").arg(pitch);
        const int size = c.args.choice("size");
        if (size > 0) {
          const iso::Size& z = iso::sizes()[std::size_t(size - 1)];
          pitch = z.pitch;
          name = QString("%1x%2").arg(z.name).arg(z.pitch);
        } else {
          // From the face: the ISO size nearest its diameter.
          const fc::Resolved r = c.body().resolve(c.args.pick("face"));
          if (r.conf != fc::Confidence::Lost && !r.shapes.empty()) {
            try {
              BRepAdaptor_Surface su(TopoDS::Face(r.one()));
              if (su.GetType() == GeomAbs_Cylinder) {
                const double d = 2 * su.Cylinder().Radius();
                const iso::Size& z = iso::nearest(d, false);
                if (std::fabs(z.d - d) < 0.3 * z.d) { pitch = z.pitch; name = QString("%1x%2").arg(z.name).arg(z.pitch); }
              }
            } catch (const Standard_Failure&) {}
          }
        }
        c.doc.addThread(c.args.pick("face"), pitch, c.args.number("length"), c.args.choice("hand") == 0,
                        c.args.flag("modeled"), name.toStdString());
        return true;
      },
      {},
  });

  // ---- mirror and patterns ----------------------------------------------
  reg({
      "modify.mirror", "Mirror", "Mirror", "",
      "Reflect bodies about a plane or a flat face.",
      {"SOLID", "CREATE", "", false},
      {sel("bodies", "Bodies", Accepts::Body, 0, -1),
       sel("plane", "Plane", Accepts::PlanarFace | Accepts::Plane, 0, 1),
       when(axisChoice("normal", "Normal", "X"), [](const Args& a) { return !a.hasPick("plane"); }),
       when(pos("at", "Offset", 0), [](const Args& a) { return !a.hasPick("plane"); })},
      [](BuildCtx& c) {
        fc::FeatureId id = 0;
        if (c.args.hasPick("plane")) {
          const auto& k = c.args.pick("plane");
          if (refs::isCell(k)) id = c.doc.addMirrorOnFace(k);
          else {
            gp_Pln pl;
            if (!frames::planeOf(c.doc, c.body(), k, pl)) { c.why = "That plane cannot be used."; return false; }
            id = c.doc.addMirror(pl.Location(), pl.Axis().Direction());
          }
        } else {
          const gp_Dir n = axisOf(c.args, "normal");
          const double d = c.args.number("at");
          id = c.doc.addMirror(gp_Pnt(n.X() * d, n.Y() * d, n.Z() * d), n);
        }
        c.doc.setTargetBodies(id, frames::bodyIds(c.args.picks("bodies")));
        return true;
      },
      {},
  });

  // ---- combine, remove, delete face, split face -------------------------
  reg({
      "modify.combine", "Combine", "Combine", "",
      "Join, cut or intersect bodies with a target body.",
      {"SOLID", "MODIFY", "", false},
      {sel("target", "Target", Accepts::Body, 1, 1),
       sel("tools", "Tools", Accepts::Body, 1, -1),
       choice("op", "Operation", {"Join", "Cut", "Intersect"}, "Join"),
       yesno("keep", "Keep", false)},
      [](BuildCtx& c) {
        if (!c.args.hasPick("target")) { c.why = "Pick the target body."; return false; }
        const auto target = frames::bodyIds({c.args.pick("target")});
        auto tools = frames::bodyIds(c.args.picks("tools"));
        tools.erase(std::remove(tools.begin(), tools.end(), target.empty() ? 0 : target.front()), tools.end());
        if (target.empty() || tools.empty()) { c.why = "Pick the target body, then one or more tool bodies."; return false; }
        c.doc.addCombine(target.front(), tools, c.args.choice("op"), c.args.flag("keep"));
        return true;
      },
      {},
  });

  reg({
      "modify.remove", "Remove", "Remove", "",
      "Take bodies out of the design, in the timeline so it can be undone later.",
      {"SOLID", "MODIFY", "", false},
      {sel("bodies", "Bodies", Accepts::Body, 1, -1)},
      [](BuildCtx& c) {
        const auto ids = frames::bodyIds(c.args.picks("bodies"));
        if (ids.empty()) { c.why = "Pick the bodies to remove."; return false; }
        c.doc.addRemoveBodies(ids);
        return true;
      },
      {},
  });

  reg({
      "modify.deleteface", "Delete Face", "Delete", "",
      "Remove faces and let the faces around them close the gap: fillets, holes, bosses.",
      {"SOLID", "MODIFY", "", false},
      {sel("faces", "Faces", Accepts::Face, 1, -1)},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("faces");
        if (picks.empty()) { c.why = "Pick the faces to delete."; return false; }
        c.doc.addDeleteFaces(picks);
        return true;
      },
      {},
  });

  reg({
      "modify.simplify", "Remove Features", "Simplify", "",
      "Simplify: take out the small rounds and holes, up to the sizes given, and close the gaps.",
      {"SOLID", "MODIFY", "Simplify", false},
      {len("fillet", "Max Radius", 2),
       len("hole", "Max Diameter", 6)},
      [](BuildCtx& c) {
        if (c.body().isNull()) { c.why = "There is nothing to simplify."; return false; }
        std::vector<fc::ElementKey> keys;
        for (const auto& f : fc::smallFeatureFaces(c.body().shape(), c.args.number("fillet"), c.args.number("hole"))) {
          fc::ElementKey k;
          if (c.body().keyOf(f, k)) keys.push_back(k);
        }
        if (keys.empty()) { c.why = "No rounds or holes that small."; return false; }
        c.doc.addDeleteFaces(keys);
        return true;
      },
      {},
  });

  reg({
      "modify.arrange", "Arrange", "Arrange", "",
      "Lay bodies out side by side on the ground plane, in rows no wider than the envelope.",
      {"SOLID", "MODIFY", "", false},
      {sel("bodies", "Bodies", Accepts::Body, 0, -1),
       len("width", "Width", 200),
       len("gap", "Spacing", 5)},
      [](BuildCtx& c) {
        std::vector<fc::FeatureId> ids = frames::bodyIds(c.args.picks("bodies"));
        struct Item { fc::FeatureId id; double x0, y0, z0, w, d; };
        std::vector<Item> items;
        for (const auto& [bid, shape] : c.bodies()) {
          if (!ids.empty() && std::find(ids.begin(), ids.end(), bid) == ids.end()) continue;
          Bnd_Box bb;
          BRepBndLib::AddOptimal(shape, bb, Standard_False, Standard_False);
          if (bb.IsVoid()) continue;
          double x0, y0, z0, x1, y1, z1;
          bb.Get(x0, y0, z0, x1, y1, z1);
          items.push_back({bid, x0, y0, z0, x1 - x0, y1 - y0});
        }
        if (items.size() < 1) { c.why = "There are no bodies to arrange."; return false; }
        const double width = c.args.number("width"), gap = c.args.number("gap");
        if (width <= 0 || gap < 0) { c.why = "The envelope needs a width, the spacing cannot be negative."; return false; }
        // Shelves: deepest first, left to right, a new row when the next will not fit.
        std::sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.d > b.d; });
        double x = 0, y = 0, rowDepth = 0;
        for (const Item& it : items) {
          if (it.w > width) { c.why = "A body is wider than the envelope."; return false; }
          if (x > 0 && x + it.w > width) { x = 0; y += rowDepth + gap; rowDepth = 0; }
          const gp_Vec move(x - it.x0, y - it.y0, -it.z0);
          if (move.Magnitude() > 1e-9) c.doc.addMoveEx(move, gp_Dir(0, 0, 1), gp_Pnt(), 0, false, {it.id});
          x += it.w + gap;
          rowDepth = std::max(rowDepth, it.d);
        }
        return true;
      },
      {},
  });

  reg({
      "modify.primitives", "Replace with Primitives", "Replace with Primitives", "",
      "Simplify: replace bodies with the box or cylinder that holds them.",
      {"SOLID", "MODIFY", "Simplify", false},
      {sel("bodies", "Bodies", Accepts::Body, 1, -1),
       choice("shape", "Primitive", {"Box", "Cylinder"}, "Box")},
      [](BuildCtx& c) {
        const auto ids = frames::bodyIds(c.args.picks("bodies"));
        if (ids.empty()) { c.why = "Pick the bodies to replace."; return false; }
        std::vector<Bnd_Box> boxes;
        for (const auto& [bid, shape] : c.bodies())
          if (std::find(ids.begin(), ids.end(), bid) != ids.end()) {
            Bnd_Box bb;
            BRepBndLib::AddOptimal(shape, bb, Standard_False, Standard_False);
            if (!bb.IsVoid()) boxes.push_back(bb);
          }
        if (boxes.empty()) { c.why = "Those bodies are gone."; return false; }
        c.doc.addRemoveBodies(ids);
        for (const auto& bb : boxes) {
          double x0, y0, z0, x1, y1, z1;
          bb.Get(x0, y0, z0, x1, y1, z1);
          const double d[3] = {x1 - x0, y1 - y0, z1 - z0};
          if (c.args.choice("shape") == 0) {
            c.doc.addBoxAt(x0, y0, z0, d[0], d[1], d[2], 0);
            continue;
          }
          // A cylinder along the longest side, wide enough for the other two.
          const int ax = d[0] >= d[1] && d[0] >= d[2] ? 0 : d[1] >= d[2] ? 1 : 2;
          const gp_Pnt mid(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1));
          const gp_Dir dir(ax == 0, ax == 1, ax == 2);
          const double r = 0.5 * std::hypot(d[(ax + 1) % 3], d[(ax + 2) % 3]);
          c.doc.addCylinderOp(mid.Translated(gp_Vec(dir) * (-0.5 * d[ax])), dir, r, d[ax], 0);
        }
        return true;
      },
      {},
  });

  reg({
      "modify.silhouette", "Silhouette Split", "Silhouette Split", "",
      "Split the curved faces along the outline seen from a direction: the parting line of a mould.",
      {"SOLID", "MODIFY", "", false},
      {sel("view", "View", Accepts::PlanarFace | Accepts::Plane | Accepts::Edge | Accepts::Axis, 0, 1),
       when(axisChoice("axis", "Along", "Z"), [](const Args& a) { return !a.hasPick("view"); }),
       choice("into", "Split", {"Faces", "Into Bodies"}, "Faces")},
      [](BuildCtx& c) {
        gp_Dir d = axisOf(c.args, "axis");
        if (c.args.hasPick("view")) {
          gp_Pln pl;
          gp_Ax1 ax;
          if (frames::planeOf(c.doc, c.body(), c.args.pick("view"), pl)) d = pl.Axis().Direction();
          else if (frames::axisOf(c.doc, c.body(), c.args.pick("view"), ax)) d = ax.Direction();
          else { c.why = "That gives no direction."; return false; }
        }
        const fc::FeatureId id = c.doc.addSplitFaces({}, fc::ElementKey(), gp_Pnt(), d);
        fc::Feature* f = c.doc.feature(id);
        f->setP("silhouette", c.args.choice("into") == 1 ? 2 : 1);
        f->axisDir = d;
        return true;
      },
      {},
  });

  reg({
      "modify.splitface", "Split Face", "Split Face", "",
      "Divide faces where a plane or another face crosses them.",
      {"SOLID", "MODIFY", "", false},
      {sel("faces", "Faces", Accepts::Face, 1, -1),
       sel("tool", "Tool", Accepts::Face | Accepts::Plane, 1, 1)},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("faces");
        if (picks.empty() || !c.args.hasPick("tool")) { c.why = "Pick faces, then the splitting tool."; return false; }
        const auto& t = c.args.pick("tool");
        if (refs::isCell(t)) { c.doc.addSplitFaces(picks, t); return true; }
        gp_Pln pl;
        if (!frames::planeOf(c.doc, c.body(), t, pl)) { c.why = "That plane cannot be used."; return false; }
        c.doc.addSplitFaces(picks, fc::ElementKey(), pl.Location(), pl.Axis().Direction());
        return true;
      },
      {},
  });

  // ---- patterns -------------------------------------------------------------
  //
  // Objects are bodies, or faces standing for the features that made them:
  // click the wall of a hole to pattern the hole.
  auto objectsInput = [] { return sel("objects", "Objects", Accepts::Body | Accepts::Face, 0, -1); };
  auto typeInput = [] { return choice("ptype", "Type", {"Bodies / Features", "Faces"}, "Bodies / Features"); };
  auto readObjects = [](const Args& a, fc::Document::PatternSpec& sp) {
    sp.mode = 0;
    sp.sources.clear();
    sp.faces.clear();
    if (a.choice("ptype") == 1) {
      // The faces themselves: whatever feature they make up, repeated.
      for (const auto& k : a.picks("objects"))
        if (refs::isCell(k) && k.kind == fc::Kind::Face) sp.faces.push_back(k);
      sp.mode = 2;
      return;
    }
    for (const auto& k : a.picks("objects")) {
      if (refs::isBody(k)) sp.sources.push_back(k.feature);
      else if (refs::isCell(k)) { sp.mode = 1; }
    }
    if (sp.mode == 1) {
      sp.sources.clear();
      for (const auto& k : a.picks("objects"))
        if (refs::isCell(k) && std::find(sp.sources.begin(), sp.sources.end(), k.feature) == sp.sources.end())
          sp.sources.push_back(k.feature);
    }
  };
  auto direction = [](const fc::Document& doc, const fc::Body& body, const Args& a, const QString& pick, const QString& choiceId, gp_Dir& d) {
    if (a.hasPick(pick)) {
      gp_Ax1 ax;
      if (!frames::axisOf(doc, body, a.pick(pick), ax)) return false;
      d = ax.Direction();
      return true;
    }
    d = axisOf(a, choiceId);
    return true;
  };

  // "2, 5" -> {2, 5}: the copies a pattern leaves out.
  auto suppressedCopies = [](const Args& a) {
    std::vector<int> out;
    for (const QString& part : a.text("suppress").split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts)) {
      bool ok = false;
      const int n = part.toInt(&ok);
      if (ok && n > 0) out.push_back(n);
    }
    return out;
  };

  reg({
      "modify.rectpattern", "Rectangular Pattern", "Rectangular Pattern", "",
      "Repeat bodies or features in one or two directions, along edges or axes.",
      {"SOLID", "CREATE", "Pattern", false},
      {objectsInput(), typeInput(),
       sel("dir1", "Direction", Accepts::Edge | Accepts::Axis | Accepts::SketchCurve, 0, 1),
       when(axisChoice("axis1", "Axis", "X"), [](const Args& a) { return !a.hasPick("dir1"); }),
       num("count", "Quantity", 3),
       dist("step", "Spacing", 20),
       sel("dir2", "Direction 2", Accepts::Edge | Accepts::Axis | Accepts::SketchCurve, 0, 1),
       when(axisChoice("axis2", "Axis 2", "Y"), [](const Args& a) { return !a.hasPick("dir2"); }),
       num("count2", "Quantity 2", 1),
       dist("step2", "Spacing 2", 20),
       yesno("symmetric", "Symmetric", false),
       text("suppress", "Skip")},
      [readObjects, direction, suppressedCopies](BuildCtx& c) {
        fc::Document::PatternSpec sp;
        sp.type = 0;
        readObjects(c.args, sp);
        if (!direction(c.doc, c.body(), c.args, "dir1", "axis1", sp.dir1) || !direction(c.doc, c.body(), c.args, "dir2", "axis2", sp.dir2)) {
          c.why = "That cannot give a direction: pick a straight edge, line or axis.";
          return false;
        }
        sp.count = c.args.count("count");
        sp.count2 = c.args.count("count2");
        sp.step = c.args.number("step");
        sp.step2 = c.args.number("step2");
        sp.symmetric = c.args.flag("symmetric");
        if (sp.count * sp.count2 < 2) { c.why = "A pattern needs at least two instances."; return false; }
        sp.suppressed = suppressedCopies(c.args);
        c.doc.addPattern(sp);
        return true;
      },
      {},
  });

  reg({
      "modify.circpattern", "Circular Pattern", "Circular Pattern", "",
      "Repeat bodies or features about an axis: an edge, a hole's axis, a sketch line or an axis.",
      {"SOLID", "CREATE", "Pattern", false},
      {objectsInput(), typeInput(),
       sel("axisPick", "Axis", Accepts::Edge | Accepts::Axis | Accepts::SketchCurve, 0, 1),
       when(axisChoice("axis", "Or Axis", "Z"), [](const Args& a) { return !a.hasPick("axisPick"); }),
       num("count", "Quantity", 6),
       ang("span", "Angle", 360),
       text("suppress", "Skip")},
      [readObjects, suppressedCopies](BuildCtx& c) {
        fc::Document::PatternSpec sp;
        sp.type = 1;
        readObjects(c.args, sp);
        if (c.args.hasPick("axisPick")) {
          gp_Ax1 ax;
          if (!frames::axisOf(c.doc, c.body(), c.args.pick("axisPick"), ax)) { c.why = "That cannot be used as an axis."; return false; }
          sp.origin = ax.Location();
          sp.dir1 = ax.Direction();
        } else {
          sp.origin = gp_Pnt(0, 0, 0);
          sp.dir1 = axisOf(c.args, "axis");
        }
        sp.count = c.args.count("count");
        sp.angle = c.args.number("span");
        if (sp.count < 2) { c.why = "A pattern needs at least two instances."; return false; }
        sp.suppressed = suppressedCopies(c.args);
        c.doc.addPattern(sp);
        return true;
      },
      {},
  });

  reg({
      "modify.pathpattern", "Pattern on Path", "Pattern on Path", "",
      "Repeat bodies or features along sketch curves.",
      {"SOLID", "CREATE", "Pattern", false},
      {objectsInput(), typeInput(),
       sel("path", "Path", Accepts::SketchCurve, 1, -1),
       num("count", "Quantity", 4),
       choice("distance", "Mode", {"Spacing", "Fill the Path"}, "Fill the Path"),
       dist("step", "Spacing", 20),
       choice("orient", "Orientation", {"Identical", "Path Direction"}, "Identical"),
       text("suppress", "Skip")},
      [readObjects, suppressedCopies](BuildCtx& c) {
        fc::Document::PatternSpec sp;
        sp.type = 2;
        readObjects(c.args, sp);
        const auto& path = c.args.picks("path");
        if (path.empty()) { c.why = "Pick the path's sketch curves."; return false; }
        sp.pathSketch = path.front().feature;
        for (const auto& k : path) if (refs::isCurve(k) && k.feature == sp.pathSketch) sp.pathCurves.push_back(k.seed);
        sp.count = c.args.count("count");
        sp.fit = c.args.choice("distance") == 1;
        sp.step = c.args.number("step");
        sp.align = c.args.choice("orient") == 1;
        if (sp.count < 2) { c.why = "A pattern needs at least two instances."; return false; }
        sp.suppressed = suppressedCopies(c.args);
        c.doc.addPattern(sp);
        return true;
      },
      {},
  });

  reg({
      "modify.moveface", "Move Faces", "Move Faces", "",
      "Move or copy a feature by its faces -- a hole, a boss, a pocket -- and let the body close up behind it.",
      {"SOLID", "MODIFY", "", false},
      {sel("faces", "Faces", Accepts::Face, 1, -1),
       dist("dx", "X", 10), dist("dy", "Y", 0), dist("dz", "Z", 0),
       ang("angle", "Rotate", 0), axisChoice("axis", "About", "Z"),
       yesno("copy", "Copy", false)},
      [](BuildCtx& c) {
        fc::Document::PatternSpec sp;
        sp.type = 4;
        sp.mode = 2;
        for (const auto& k : c.args.picks("faces")) if (refs::isCell(k) && k.kind == fc::Kind::Face) sp.faces.push_back(k);
        if (sp.faces.empty()) { c.why = "Pick the faces of what to move."; return false; }
        sp.origin = gp_Pnt(0, 0, 0);
        sp.dir1 = axisOf(c.args, "axis");
        const fc::FeatureId id = c.doc.addPattern(sp);
        fc::Feature* f = c.doc.feature(id);
        f->setP("dx", c.args.number("dx"));
        f->setP("dy", c.args.number("dy"));
        f->setP("dz", c.args.number("dz"));
        f->setP("angle", c.args.number("angle"));
        for (auto& q : f->params) if (q.name == "angle") q.isAngle = true;
        f->setP("copy", c.args.flag("copy") ? 1 : 0);
        return true;
      },
      {},
  });

  reg({
      "modify.mirrorfeatures", "Mirror Features", "Mirror Features", "",
      "Reflect features about a plane: pick a face of each feature, then the plane.",
      {"SOLID", "CREATE", "Pattern", false},
      {sel("objects", "Features", Accepts::Face, 1, -1),
       sel("plane", "Plane", Accepts::PlanarFace | Accepts::Plane, 0, 1),
       when(axisChoice("normal", "Normal", "X"), [](const Args& a) { return !a.hasPick("plane"); }),
       when(pos("at", "Offset", 0), [](const Args& a) { return !a.hasPick("plane"); })},
      [readObjects](BuildCtx& c) {
        fc::Document::PatternSpec sp;
        sp.type = 3;
        readObjects(c.args, sp);
        if (sp.sources.empty()) { c.why = "Pick a face of each feature to mirror."; return false; }
        if (c.args.hasPick("plane")) {
          gp_Pln pl;
          if (!frames::planeOf(c.doc, c.body(), c.args.pick("plane"), pl)) { c.why = "That plane cannot be used."; return false; }
          sp.origin = pl.Location();
          sp.dir1 = pl.Axis().Direction();
        } else {
          sp.dir1 = axisOf(c.args, "normal");
          const double d = c.args.number("at");
          sp.origin = gp_Pnt(sp.dir1.X() * d, sp.dir1.Y() * d, sp.dir1.Z() * d);
        }
        c.doc.addPattern(sp);
        return true;
      },
      {},
  });

}

}  // namespace cmd
