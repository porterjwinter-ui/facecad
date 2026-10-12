// SURFACE: surface bodies and their edits, as declarations.
#include "../CommandRegistry.hpp"
#include "../Refs.hpp"
#include "CommandInputs.hpp"
#include "Frames.hpp"

#include "Document.hpp"

#include <algorithm>

namespace cmd {
namespace {

// The picked curves of the first picked sketch.
bool curvesOf(const Args& a, const QString& id, fc::FeatureId& sketch, std::vector<std::uint64_t>& ids) {
  const auto& picks = a.picks(id);
  sketch = 0;
  ids.clear();
  for (const auto& k : picks) {
    if (!refs::isCurve(k)) continue;
    if (!sketch) sketch = k.feature;
    if (k.feature == sketch) ids.push_back(k.seed);
  }
  return sketch && !ids.empty();
}

gp_Dir axisChoiceDir(const Args& a, const QString& id) {
  static const gp_Dir d[3] = {gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Dir(0, 0, 1)};
  return d[std::clamp(a.choice(id), 0, 2)];
}

}  // namespace

void registerSurfaceCommands() {
  reg({
      "surface.extrude", "Surface Extrude", "Extrude", "",
      "Extrude sketch curves into surfaces, open or closed.",
      {"SURFACE", "CREATE", "", true},
      {sel("curves", "Curves", Accepts::SketchCurve, 1, -1), dist("d", "Distance", 10), yesno("symmetric", "Symmetric", false)},
      [](BuildCtx& c) {
        fc::Document::SurfaceSpec sp;
        sp.type = 0;
        if (!curvesOf(c.args, "curves", sp.sketch, sp.curves)) { c.why = "Pick the sketch curves."; return false; }
        sp.distance = c.args.number("d");
        sp.symmetric = c.args.flag("symmetric");
        c.doc.addSurface(sp);
        return true;
      },
      {},
  });

  reg({
      "surface.revolve", "Surface Revolve", "Revolve", "",
      "Spin sketch curves about an axis into a surface.",
      {"SURFACE", "CREATE", "", true},
      {sel("curves", "Curves", Accepts::SketchCurve, 1, -1),
       sel("axisPick", "Axis", Accepts::Edge | Accepts::Axis | Accepts::SketchCurve, 0, 1),
       choice("axis", "Or Axis", {"X", "Y", "Z"}, "Y"),
       ang("angle", "Angle", 360)},
      [](BuildCtx& c) {
        fc::Document::SurfaceSpec sp;
        sp.type = 1;
        if (!curvesOf(c.args, "curves", sp.sketch, sp.curves)) { c.why = "Pick the sketch curves."; return false; }
        if (c.args.hasPick("axisPick")) {
          gp_Ax1 ax;
          if (!frames::axisOf(c.doc, c.body(), c.args.pick("axisPick"), ax)) { c.why = "That is not an axis."; return false; }
          sp.origin = ax.Location(); sp.axis = ax.Direction();
          // A curve picked as the axis is not also revolved.
          if (refs::isCurve(c.args.pick("axisPick")))
            sp.curves.erase(std::remove(sp.curves.begin(), sp.curves.end(), c.args.pick("axisPick").seed), sp.curves.end());
        } else {
          sp.origin = gp_Pnt(); sp.axis = axisChoiceDir(c.args, "axis");
        }
        sp.angle = c.args.number("angle");
        c.doc.addSurface(sp);
        return true;
      },
      {},
  });

  reg({
      "surface.sweep", "Surface Sweep", "Sweep", "",
      "Sweep sketch curves along a path into a surface.",
      {"SURFACE", "CREATE", "", false},
      {sel("curves", "Profile", Accepts::SketchCurve, 1, -1), sel("path", "Path", Accepts::SketchCurve, 1, -1)},
      [](BuildCtx& c) {
        fc::Document::SurfaceSpec sp;
        sp.type = 2;
        if (!curvesOf(c.args, "curves", sp.sketch, sp.curves) || !curvesOf(c.args, "path", sp.pathSketch, sp.pathCurves)) {
          c.why = "Pick the profile's curves, then the path's.";
          return false;
        }
        c.doc.addSurface(sp);
        return true;
      },
      {},
  });

  reg({
      "surface.loft", "Surface Loft", "Loft", "",
      "A surface through curves in several sketches, in the order picked.",
      {"SURFACE", "CREATE", "", false},
      {sel("sections", "Sections", Accepts::SketchCurve, 2, -1), choice("type", "Transition", {"Smooth", "Ruled"}, "Smooth")},
      [](BuildCtx& c) {
        fc::Document::SurfaceSpec sp;
        sp.type = 3;
        sp.ruled = c.args.choice("type") == 1;
        for (const auto& k : c.args.picks("sections")) {
          if (!refs::isCurve(k)) continue;
          auto it = std::find_if(sp.sections.begin(), sp.sections.end(), [&](const auto& s) { return s.first == k.feature; });
          if (it == sp.sections.end()) sp.sections.push_back({k.feature, {k.seed}});
          else it->second.push_back(k.seed);
        }
        if (sp.sections.size() < 2) { c.why = "Pick curves in at least two sketches."; return false; }
        c.doc.addSurface(sp);
        return true;
      },
      {},
  });

  reg({
      "surface.patch", "Patch", "Patch", "",
      "A surface spanning a closed boundary of sketch curves or model edges.",
      {"SURFACE", "CREATE", "", true},
      {sel("boundary", "Boundary", Accepts::SketchCurve | Accepts::Edge, 1, -1)},
      [](BuildCtx& c) {
        fc::Document::SurfaceSpec sp;
        sp.type = 4;
        if (!curvesOf(c.args, "boundary", sp.sketch, sp.curves)) {
          for (const auto& k : c.args.picks("boundary")) if (refs::isCell(k)) sp.refs.push_back(k);
          if (sp.refs.empty()) { c.why = "Pick a closed loop of curves or edges."; return false; }
        }
        c.doc.addSurface(sp);
        return true;
      },
      {},
  });

  reg({
      "surface.offset", "Offset Surface", "Offset", "",
      "Faces copied a distance out along their normals, as a surface.",
      {"SURFACE", "CREATE", "", false},
      {sel("faces", "Faces", Accepts::Face, 1, -1), dist("d", "Distance", 5)},
      [](BuildCtx& c) {
        fc::Document::SurfaceSpec sp;
        sp.type = 5;
        sp.refs = c.args.picks("faces");
        sp.distance = c.args.number("d");
        c.doc.addSurface(sp);
        return true;
      },
      {},
  });

  reg({
      "surface.ruled", "Ruled", "Ruled", "",
      "A ruled surface from edges, out along the face's normal or tangent.",
      {"SURFACE", "CREATE", "", false},
      {sel("edges", "Edges", Accepts::Edge, 1, -1), dist("d", "Distance", 10), ang("angle", "Angle", 0),
       choice("type", "Direction", {"Normal", "Tangent"}, "Normal")},
      [](BuildCtx& c) {
        fc::Document::SurfaceSpec sp;
        sp.type = 6;
        sp.refs = c.args.picks("edges");
        sp.distance = c.args.number("d");
        sp.angle = c.args.number("angle");
        sp.tangent = c.args.choice("type") == 1;
        c.doc.addSurface(sp);
        return true;
      },
      {},
  });

  reg({
      "surface.boundaryfill", "Boundary Fill", "Boundary Fill", "",
      "The solids that surfaces, bodies and faces enclose between them.",
      {"SURFACE", "CREATE", "", false},
      {sel("tools", "Tools", Accepts::Body | Accepts::Face, 1, -1), operation()},
      [](BuildCtx& c) {
        fc::Document::SurfaceSpec sp;
        sp.type = 7;
        for (const auto& k : c.args.picks("tools")) {
          if (refs::isBody(k)) sp.bodies.push_back(k.feature);
          else if (refs::isCell(k)) sp.refs.push_back(k);
        }
        sp.op = c.args.choice("op");
        c.doc.addSurface(sp);
        return true;
      },
      {},
  });

  struct Edit { const char* id; const char* name; const char* label; const char* summary; int type; bool bodies; int minPicks; };
  for (const Edit& e : {Edit{"surface.thicken", "Surface Thicken", "Thicken", "Give surfaces a thickness: solids.", 0, true, 1},
                        Edit{"surface.stitch", "Stitch", "Stitch", "Sew surfaces together; closed ones become solids.", 1, true, 1},
                        Edit{"surface.unstitch", "Unstitch", "Unstitch", "Split bodies into separate face surfaces.", 2, true, 1},
                        Edit{"surface.reverse", "Reverse Normal", "Reverse Normal", "Flip which side of surfaces is out.", 3, false, 1},
                        Edit{"surface.untrim", "Untrim", "Untrim", "Fill the holes in faces back in.", 5, false, 1},
                        Edit{"surface.extend", "Surface Extend", "Extend", "Grow surfaces past their edges.", 6, false, 1},
                        Edit{"surface.delete", "Surface Delete Face", "Delete", "Remove faces from a surface, leaving the gap open.", 7, false, 1},
                        Edit{"surface.merge", "Merge", "Merge", "Join faces that lie on one surface.", 8, true, 1}}) {
    std::vector<Input> inputs{e.bodies ? sel("objects", "Bodies", Accepts::Body, e.minPicks, -1)
                                       : sel("objects", "Faces", Accepts::Face, e.minPicks, -1)};
    if (e.type == 0) inputs.push_back(len("value", "Thickness", 2));
    if (e.type == 1) inputs.push_back(len("value", "Tolerance", 0.01));
    if (e.type == 6) inputs.push_back(len("value", "Distance", 5));
    const int type = e.type;
    const bool bodies = e.bodies;
    reg({
        e.id, e.name, e.label, "", e.summary,
        {"SURFACE", "MODIFY", "", e.type <= 1},
        inputs,
        [type, bodies](BuildCtx& c) {
          std::vector<fc::FeatureId> ids;
          std::vector<fc::ElementKey> faces;
          for (const auto& k : c.args.picks("objects")) {
            if (bodies && refs::isBody(k)) ids.push_back(k.feature);
            else if (!bodies && refs::isCell(k)) faces.push_back(k);
          }
          if (ids.empty() && faces.empty()) { c.why = bodies ? "Pick the bodies." : "Pick the faces."; return false; }
          c.doc.addSurfaceEdit(type, ids, faces, (type == 0 || type == 1 || type == 6) ? c.args.number("value") : 0);
          return true;
        },
        {},
    });
  }

  reg({
      "surface.trim", "Surface Trim", "Trim", "",
      "Cut a surface where another surface or face crosses it.",
      {"SURFACE", "MODIFY", "", true},
      {sel("surface", "Surface", Accepts::Face, 1, 1), sel("tool", "Tool", Accepts::Face, 1, 1),
       choice("keep", "Keep", {"The largest piece", "All but the smallest"}, "The largest piece")},
      [](BuildCtx& c) {
        if (!c.args.hasPick("surface") || !c.args.hasPick("tool")) { c.why = "Pick the surface, then the tool."; return false; }
        c.doc.addSurfaceEdit(4, {}, {c.args.pick("surface"), c.args.pick("tool")}, c.args.choice("keep"));
        return true;
      },
      {},
  });

  reg({
      "surface.replaceface", "Replace Face", "Replace Face", "",
      "Move a solid's face onto a surface: the solid grows or shrinks to meet it.",
      {"SURFACE", "MODIFY", "", false},
      {sel("face", "Face", Accepts::Face, 1, 1), sel("target", "Surface", Accepts::Face, 1, 1)},
      [](BuildCtx& c) {
        if (!c.args.hasPick("face") || !c.args.hasPick("target")) { c.why = "Pick the face, then the surface."; return false; }
        c.doc.addSurfaceEdit(9, {}, {c.args.pick("face"), c.args.pick("target")});
        return true;
      },
      {},
  });
}

}  // namespace cmd
