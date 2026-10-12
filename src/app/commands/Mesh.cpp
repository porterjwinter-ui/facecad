// MESH: bodies of triangles -- brought in, worked on, and turned back into
// exact bodies -- as declarations. Every command here adds one mesh step
// (Document::addMesh; MeshSteps.hpp says what each reads), so each is one
// entry in the timeline that reopens on what it was given.
#include "../CommandRegistry.hpp"
#include "../MainWindow.hpp"
#include "../Refs.hpp"
#include "CommandInputs.hpp"
#include "Frames.hpp"

#include "Document.hpp"
#include "MeshOps.hpp"
#include "MeshSteps.hpp"

#include <QDateTime>
#include <QFileInfo>

#include <algorithm>
#include <map>
#include <string>

namespace cmd {
namespace {

using Values = std::vector<std::pair<std::string, double>>;

Input optional(Input i) { i.optional = true; return i; }
Input hinted(Input i, const QString& hint) { i.hint = hint; return i; }

Input meshInput() { return sel("mesh", "Mesh", Accepts::Body, 1, 1); }

// The mesh body picked under `id`, as the model stood when it was picked.
bool meshPick(BuildCtx& c, const QString& id, fc::FeatureId& out) {
  for (const auto& k : c.args.picks(id)) {
    if (!refs::isBody(k)) continue;
    if (!c.body().meshes().count(k.feature)) { c.why = "Not a mesh"; return false; }
    out = k.feature;
    return true;
  }
  c.why = "Pick a mesh";
  return false;
}

std::string idText(fc::FeatureId id) { return std::to_string(id); }

// The face groups picked under `id`, as the list a step keeps. All of them
// are on that mesh, or the command is refused: one picked on another mesh was
// left out without a word, and with no group left "only in these" meant the
// whole mesh.
bool groupPicks(BuildCtx& c, const QString& id, fc::FeatureId mesh, std::string& out) {
  std::vector<fc::FeatureId> groups;
  for (const auto& k : c.args.picks(id)) {
    if (!refs::isMeshGroup(k)) continue;
    if (k.feature != mesh) { c.why = "Face group of another mesh"; return false; }
    groups.push_back(fc::FeatureId(refs::meshGroupOf(k)));
  }
  out = fc::Document::idList(groups);
  return true;
}

// A mesh file as the text the design keeps. A step that is being changed
// keeps the mesh it holds for as long as its file is the one it had, whatever
// has become of that file since. A new step reads the file as it is on the
// disk NOW: the same path brought in a second time used to be handed the
// design's earlier copy, so a scan mended elsewhere and saved over itself
// came in as it was before. What is read is kept, by the file's time and
// size, for the previews that follow, which would otherwise read the whole
// file again at every change of an option.
bool meshTextOf(const BuildCtx& c, const std::string& path, std::string& text, QString& why) {
  if (const fc::Feature* f = c.editing ? c.doc.feature(c.editing) : nullptr) {
    const auto source = f->props.find("source"), held = f->props.find("mesh");
    if (source != f->props.end() && held != f->props.end() && source->second == path) { text = held->second; return true; }
  }
  const QFileInfo file(QString::fromStdString(path));
  const std::string stamp = std::to_string(file.lastModified().toMSecsSinceEpoch()) + "/" + std::to_string(file.size());
  static std::map<std::string, std::pair<std::string, std::string>> read;      // by path: the stamp, the text
  if (const auto it = read.find(path); it != read.end() && it->second.first == stamp && file.exists()) {
    text = it->second.second;
    return true;
  }
  fc::mesh::TriMesh m;
  std::string said;
  if (!fc::mesh::readFile(path, m, &said) || m.empty()) {
    why = QString::fromStdString(said.empty() ? "No triangles" : said);
    return false;
  }
  text = fc::meshToText(m);
  if (text.empty()) { why = "Mesh is unreadable"; return false; }
  if (read.size() > 4) read.clear();
  read[path] = {stamp, text};
  return true;
}

// A step on one picked mesh that reads nothing but numbers.
void plainStep(const char* id, const char* name, const char* icon, const char* summary, bool pinned, const char* op,
               std::vector<Input> more, std::function<Values(const Args&)> values) {
  std::vector<Input> inputs{meshInput()};
  for (auto& i : more) inputs.push_back(std::move(i));
  const std::string step = op;
  reg({
      id, name, icon, "", summary,
      {"MESH", "REFINE", "", pinned},
      inputs,
      [step, values](BuildCtx& c) {
        fc::FeatureId mesh = 0;
        if (!meshPick(c, "mesh", mesh)) return false;
        c.doc.addMesh(step, {{"target", idText(mesh)}}, values(c.args));
        return true;
      },
      {},
  });
}

}  // namespace

void registerMeshCommands() {
  // ------------------------------------------------------------------ shape
  {
    Def d{
        "mesh.insert", "Insert Mesh", "Insert Mesh", "",
        "An STL, OBJ, PLY, 3MF or OFF file as a mesh body, kept in the design.",
        {"MESH", "SHAPE", "", true},
        {text("file", "File"),
         choice("unit", "Unit", {"mm", "cm", "m", "in", "ft"}, "mm"),
         yesno("flip", "Y is up", false),
         yesno("centre", "Centre", false),
         yesno("ground", "On ground", false)},
        [](BuildCtx& c) {
          const std::string path = c.args.text("file").trimmed().toStdString();
          if (path.empty()) { c.why = "Pick a mesh file"; return false; }
          std::string mesh;
          if (!meshTextOf(c, path, mesh, c.why)) return false;
          static const fc::mesh::Unit kUnit[] = {fc::mesh::Unit::Millimetre, fc::mesh::Unit::Centimetre, fc::mesh::Unit::Metre,
                                                 fc::mesh::Unit::Inch, fc::mesh::Unit::Foot};
          const fc::FeatureId id = c.doc.addMesh(
              "file", {{"mesh", mesh}, {"source", path}},
              {{"unit", fc::mesh::millimetresPer(kUnit[std::clamp(c.args.choice("unit"), 0, 4)])},
               {"flip", c.args.flag("flip") ? 1.0 : 0.0},
               {"centre", c.args.flag("centre") ? 1.0 : 0.0},
               {"ground", c.args.flag("ground") ? 1.0 : 0.0}});
          // Named after the file, as an inserted model is.
          const QString base = QFileInfo(QString::fromStdString(path)).completeBaseName();
          if (!base.isEmpty()) c.doc.feature(id)->name = base.toStdString();
          return true;
        },
        {},
    };
    // From the bar the file is asked for first; the card then opens on it.
    d.act = [](MainWindow& w) { w.insertMesh(); };
    reg(d);
  }

  reg({
      "mesh.tessellate", "Body to Mesh", "Body to Mesh", "",
      "Tessellate: an exact body as triangles, a face group for each of its faces.",
      {"MESH", "SHAPE", "", true},
      {sel("body", "Body", Accepts::Body, 1, 1),
       len("deviation", "Deviation", 0.1),
       ang("angle", "Angle", 15),
       hinted(dist("longest", "Longest edge", 0), "0: any"),
       yesno("keep", "Keep body", true)},
      [](BuildCtx& c) {
        fc::FeatureId body = 0;
        for (const auto& k : c.args.picks("body")) if (refs::isBody(k)) body = k.feature;
        if (!body) { c.why = "Pick a body"; return false; }
        if (c.body().meshes().count(body)) { c.why = "Already a mesh"; return false; }
        if (c.args.number("longest") < 0) { c.why = "Longest edge: 0 or more"; return false; }
        c.doc.addMesh("tessellate", {{"bodies", idText(body)}},
                      {{"deviation", c.args.number("deviation")}, {"angle", c.args.number("angle")},
                       {"longest", c.args.number("longest")}, {"keep", c.args.flag("keep") ? 1.0 : 0.0}});
        return true;
      },
      {},
  });

  // ----------------------------------------------------------------- refine
  plainStep("mesh.repair", "Repair", "Repair", "Join points, drop empty faces, turn every piece outward, fill holes.", true, "repair",
            {hinted(dist("join", "Join within", 0.001), "points this close become one"),
             yesno("fill", "Fill holes", true),
             when(hinted(dist("widest", "Widest hole", 0), "0: all"), flagIs("fill")),
             hinted(dist("smallest", "Smallest piece", 0), "0: keep all")},
            [](const Args& a) {
              return Values{{"join", std::max(a.number("join"), 0.0)}, {"fill", a.flag("fill") ? 1.0 : 0.0},
                            {"widest", std::max(a.number("widest"), 0.0)}, {"smallest", std::max(a.number("smallest"), 0.0)}};
            });

  plainStep("mesh.reduce", "Reduce", "Reduce", "Fewer faces for the same shape.", true, "reduce",
            {choice("mode", "By", {"Face count", "Share", "Tolerance"}, "Share"),
             when(num("count", "Faces", 1000), choiceIs("mode", {0})),
             when(ratio("share", "Share", 0.5), choiceIs("mode", {1})),
             when(len("tolerance", "Tolerance", 0.1), choiceIs("mode", {2})),
             ang("crease", "Keep edges over", 30)},
            [](const Args& a) {
              return Values{{"mode", double(a.choice("mode"))}, {"count", a.number("count")}, {"share", a.number("share")},
                            {"tolerance", a.number("tolerance")}, {"crease", a.number("crease")}};
            });

  plainStep("mesh.remesh", "Remesh", "Remesh", "New faces of one size over the same shape.", true, "remesh",
            {len("edge", "Edge length", 2), num("passes", "Passes", 5), ang("sharp", "Keep edges over", 30)},
            [](const Args& a) {
              return Values{{"edge", a.number("edge")}, {"passes", a.number("passes")}, {"sharp", a.number("sharp")}};
            });

  reg({
      "mesh.planecut", "Plane Cut", "Plane Cut", "",
      "Cut a mesh by a plane: one side, both, or only scored along it.",
      {"MESH", "REFINE", "", true},
      {meshInput(),
       sel("plane", "Plane", Accepts::Plane | Accepts::PlanarFace, 1, 1),
       pos("offset", "Offset", 0),
       choice("keep", "Keep", {"Behind", "In front", "Both", "All, scored"}, "Behind"),
       when(yesno("cap", "Close the cut", true), choiceIs("keep", {0, 1, 2}))},
      [](BuildCtx& c) {
        fc::FeatureId mesh = 0;
        if (!meshPick(c, "mesh", mesh)) return false;
        gp_Pln plane;
        if (!c.args.hasPick("plane") || !frames::planeOf(c.doc, c.body(), c.args.pick("plane"), plane)) {
          c.why = "Pick a plane";
          return false;
        }
        const fc::FeatureId id = c.doc.addMesh("cut", {{"target", idText(mesh)}},
                                               {{"offset", c.args.number("offset")}, {"keep", double(c.args.choice("keep"))},
                                                {"cap", c.args.flag("cap") ? 1.0 : 0.0}});
        // The plane as it stands now: where it is and which way it faces.
        fc::Feature* f = c.doc.feature(id);
        f->planeOrigin = plane.Location();
        f->planeNormal = plane.Axis().Direction();
        f->planeXDir = plane.Position().XDirection();
        return true;
      },
      {},
  });

  reg({
      "mesh.smooth", "Mesh Smooth", "Mesh Smooth", "",
      "Ease roughness without shrinking the shape; in chosen face groups, or all over.",
      {"MESH", "REFINE", "", false},
      {meshInput(), num("passes", "Passes", 10), optional(sel("groups", "Only in", Accepts::MeshGroup, 0, -1))},
      [](BuildCtx& c) {
        fc::FeatureId mesh = 0;
        if (!meshPick(c, "mesh", mesh)) return false;
        std::map<std::string, std::string> props{{"target", idText(mesh)}};
        std::string groups;
        if (!groupPicks(c, "groups", mesh, groups)) return false;
        if (!groups.empty()) props["groups"] = groups;
        c.doc.addMesh("smooth", props, {{"passes", c.args.number("passes")}});
        return true;
      },
      {},
  });

  plainStep("mesh.shell", "Mesh Shell", "Mesh Shell", "A wall of one thickness inside the skin; outside it for a negative one.", false, "shell",
            {dist("thickness", "Wall", 2)},
            [](const Args& a) { return Values{{"thickness", a.number("thickness")}}; });

  reg({
      "mesh.combine", "Mesh Combine", "Mesh Combine", "",
      "Join closed meshes, cut one from another, keep what they share, or merge them as they are.",
      {"MESH", "REFINE", "", false},
      {sel("mesh", "Mesh", Accepts::Body, 1, 1), sel("tools", "With", Accepts::Body, 1, -1),
       choice("how", "How", {"Join", "Cut", "Intersect", "Merge"}, "Join"), yesno("keep", "Keep tools", false)},
      [](BuildCtx& c) {
        fc::FeatureId mesh = 0;
        if (!meshPick(c, "mesh", mesh)) return false;
        std::vector<fc::FeatureId> tools;
        for (const auto& k : c.args.picks("tools")) {
          if (!refs::isBody(k) || k.feature == mesh) continue;
          if (!c.body().meshes().count(k.feature)) { c.why = "Not a mesh"; return false; }
          tools.push_back(k.feature);
        }
        if (tools.empty()) { c.why = "Pick a second mesh"; return false; }
        c.doc.addMesh("combine", {{"target", idText(mesh)}, {"tools", fc::Document::idList(tools)}},
                      {{"how", double(c.args.choice("how"))}, {"keep", c.args.flag("keep") ? 1.0 : 0.0}});
        return true;
      },
      {},
  });

  plainStep("mesh.separate", "Separate", "Separate", "Its unjoined pieces, or its face groups, as bodies of their own.", false, "separate",
            {choice("by", "Into", {"Pieces", "Face groups"}, "Pieces")},
            [](const Args& a) { return Values{{"by", double(a.choice("by"))}}; });

  reg({
      "mesh.reverse", "Mesh Reverse", "Reverse Normal", "",
      "Turn a mesh inside out, or only the face groups picked.",
      {"MESH", "REFINE", "", false},
      {meshInput(), optional(sel("groups", "Only", Accepts::MeshGroup, 0, -1))},
      [](BuildCtx& c) {
        fc::FeatureId mesh = 0;
        if (!meshPick(c, "mesh", mesh)) return false;
        std::map<std::string, std::string> props{{"target", idText(mesh)}};
        std::string groups;
        if (!groupPicks(c, "groups", mesh, groups)) return false;
        if (!groups.empty()) props["groups"] = groups;
        c.doc.addMesh("reverse", props, {});
        return true;
      },
      {},
  });

  plainStep("mesh.scale", "Mesh Scale", "Scale", "Larger or smaller about a point: one factor, or one each way.", false, "scale",
            {choice("type", "Factor", {"One", "Each way"}, "One"),
             when(ratio("s", "Factor", 2), choiceIs("type", {0})),
             when(ratio("sx", "X", 1), choiceIs("type", {1})),
             when(ratio("sy", "Y", 1), choiceIs("type", {1})),
             when(ratio("sz", "Z", 1), choiceIs("type", {1})),
             pos("ox", "About X", 0), pos("oy", "About Y", 0), pos("oz", "About Z", 0)},
            [](const Args& a) {
              const bool one = a.choice("type") == 0;
              return Values{{"sx", one ? a.number("s") : a.number("sx")}, {"sy", one ? a.number("s") : a.number("sy")},
                            {"sz", one ? a.number("s") : a.number("sz")},
                            {"ox", a.number("ox")}, {"oy", a.number("oy")}, {"oz", a.number("oz")}};
            });

  reg({
      "mesh.move", "Mesh Move", "Move/Copy", "",
      "Move a mesh by distances, turn it about an axis through a point, or both; or a copy of it.",
      {"MESH", "REFINE", "", false},
      {meshInput(), pos("dx", "X", 0), pos("dy", "Y", 0), pos("dz", "Z", 0),
       ang("angle", "Angle", 0), choice("axis", "About", {"X", "Y", "Z"}, "Z"),
       pos("ox", "Through X", 0), pos("oy", "Through Y", 0), pos("oz", "Through Z", 0),
       yesno("copy", "Copy", false)},
      [](BuildCtx& c) {
        fc::FeatureId mesh = 0;
        if (!meshPick(c, "mesh", mesh)) return false;
        const fc::FeatureId id = c.doc.addMesh(
            "move", {{"target", idText(mesh)}},
            {{"dx", c.args.number("dx")}, {"dy", c.args.number("dy")}, {"dz", c.args.number("dz")},
             {"angle", c.args.number("angle")},
             {"ox", c.args.number("ox")}, {"oy", c.args.number("oy")}, {"oz", c.args.number("oz")},
             {"copy", c.args.flag("copy") ? 1.0 : 0.0}});
        static const gp_Dir kAxis[3] = {gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Dir(0, 0, 1)};
        c.doc.feature(id)->axisDir = kAxis[std::clamp(c.args.choice("axis"), 0, 2)];
        return true;
      },
      {},
  });

  plainStep("mesh.groups", "Face Groups", "Face Groups", "Sort the faces into groups wherever the mesh bends sharply.", false, "groups",
            {ang("angle", "Bend over", 20)},
            [](const Args& a) { return Values{{"angle", a.number("angle")}}; });

  reg({
      "mesh.erase", "Erase", "Erase", "",
      "Take face groups out of a mesh, and close the hole they leave.",
      {"MESH", "REFINE", "", false},
      {sel("groups", "Face groups", Accepts::MeshGroup, 1, -1), yesno("fill", "Fill", true)},
      [](BuildCtx& c) {
        // The groups of one mesh: the one the first of them is on.
        fc::FeatureId mesh = 0;
        for (const auto& k : c.args.picks("groups")) if (refs::isMeshGroup(k) && !mesh) mesh = k.feature;
        if (!mesh || !c.body().meshes().count(mesh)) { c.why = "Pick a face group"; return false; }
        std::string groups;
        if (!groupPicks(c, "groups", mesh, groups)) return false;
        c.doc.addMesh("erase", {{"target", idText(mesh)}, {"groups", groups}},
                      {{"fill", c.args.flag("fill") ? 1.0 : 0.0}});
        return true;
      },
      {},
  });

  // -------------------------------------------------------------- turn into
  reg({
      "mesh.solid", "Mesh to Solid", "Mesh to Solid", "",
      "An exact body from a mesh: a solid when it is closed, a surface when not.",
      {"MESH", "TURN INTO", "", true},
      {meshInput(), choice("kind", "Faces", {"Flat ones merged", "One a triangle"}, "Flat ones merged"),
       yesno("keep", "Keep mesh", false)},
      [](BuildCtx& c) {
        fc::FeatureId mesh = 0;
        if (!meshPick(c, "mesh", mesh)) return false;
        c.doc.addMesh("solid", {{"target", idText(mesh)}},
                      {{"merge", c.args.choice("kind") == 0 ? 1.0 : 0.0}, {"keep", c.args.flag("keep") ? 1.0 : 0.0}});
        return true;
      },
      {},
  });

  reg({
      "mesh.section", "Mesh Section", "Mesh Section", "",
      "Where a plane cuts a mesh, drawn in a new sketch on that plane as lines and arcs.",
      {"MESH", "TURN INTO", "", true},
      {meshInput(),
       sel("plane", "Plane", Accepts::Plane | Accepts::PlanarFace, 1, 1),
       pos("offset", "Offset", 0),
       len("within", "Fit within", 0.05)},
      [](BuildCtx& c) {
        fc::FeatureId mesh = 0;
        if (!meshPick(c, "mesh", mesh)) return false;
        gp_Pln plane;
        if (!c.args.hasPick("plane") || !frames::planeOf(c.doc, c.body(), c.args.pick("plane"), plane)) {
          c.why = "Pick a plane";
          return false;
        }
        const gp_Dir normal = plane.Axis().Direction(), x = plane.Position().XDirection();
        const gp_Pnt origin(plane.Location().XYZ() + normal.XYZ() * c.args.number("offset"));
        const gp_Pln cut(gp_Ax3(origin, normal, x));
        const auto outlines = fc::mesh::section(*c.body().meshes().at(mesh).mesh, cut);
        if (outlines.empty()) { c.why = "Plane misses the mesh"; return false; }
        const fc::FeatureId id = c.doc.addSketch();
        c.doc.setSketchPlane(id, origin, normal, x);
        fc::sketch::Sketch& s = *c.doc.sketchOf(id);
        for (const auto& outline : outlines)
          for (const auto& piece : fc::mesh::fit(outline, c.args.number("within"))) {
            using K = fc::mesh::FitPiece::Kind;
            if (piece.kind == K::Line) s.addLine(piece.x1, piece.y1, piece.x2, piece.y2);
            else if (piece.kind == K::Circle) s.addCircle(piece.cx, piece.cy, piece.r);
            else s.addArc(piece.cx, piece.cy, piece.r, piece.a0, piece.a1);
          }
        return true;
      },
      {},
  });
}

}  // namespace cmd
