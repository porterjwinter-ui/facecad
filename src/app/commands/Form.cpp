// FORM: subdivision modelling on a control cage, as declarations. Edits
// change the Form feature's cage in place, so a form is one feature in the
// timeline however much it is shaped, as in Fusion.
#include "../CommandRegistry.hpp"
#include "../Refs.hpp"
#include "CommandInputs.hpp"
#include "Frames.hpp"

#include "Document.hpp"
#include "Form.hpp"
#include <gp_Ax1.hxx>

#include <algorithm>
#include <set>

namespace cmd {
namespace {

const gp_Dir kAxis[3] = {gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Dir(0, 0, 1)};

// The form the picks belong to, its cage, and what was picked of it.
struct Picked {
  fc::FeatureId form = 0;
  fc::Cage cage;
  std::vector<int> verts, faces;
  std::vector<std::pair<int, int>> edges;
};

bool readPicks(const fc::Document& doc, const std::vector<fc::ElementKey>& picks, Picked& out, QString& why) {
  out = Picked();
  for (const auto& k : picks) {
    if (!refs::isForm(k)) continue;
    if (!out.form) out.form = k.feature;
    if (k.feature != out.form) continue;
    if (k.kind == fc::Kind::Vertex) out.verts.push_back(int(k.seed));
    else if (k.kind == fc::Kind::Edge) out.edges.push_back({refs::formEdgeA(k), refs::formEdgeB(k)});
    else out.faces.push_back(int(k.seed));
  }
  const fc::Feature* f = out.form ? doc.feature(out.form) : nullptr;
  if (!f || f->kind != fc::FeatureKind::Form) { why = "Pick parts of a form's cage."; return false; }
  auto it = f->props.find("cage");
  if (it == f->props.end() || !fc::cageFromText(it->second, out.cage)) { why = "That form's cage cannot be read."; return false; }
  return true;
}

bool write(fc::Document& doc, const Picked& p) {
  fc::Feature* f = doc.feature(p.form);
  if (!f) return false;
  f->props["cage"] = fc::cageToText(p.cage);
  return true;
}

gp_Pnt centreOf(const fc::Cage& c, const std::vector<int>& verts) {
  gp_XYZ s(0, 0, 0);
  for (int i : verts) s += c.v[std::size_t(i)].XYZ();
  return verts.empty() ? gp_Pnt() : gp_Pnt(s / double(verts.size()));
}

Input elements(const QString& label, Accepts a, int minN = 1) { return sel("elements", label, a, minN, -1); }

}  // namespace

void registerFormCommands() {
  // ---- primitives -----------------------------------------------------------
  struct Prim { const char* id; const char* name; const char* icon; const char* summary; int kind; };
  for (const Prim& pr : {Prim{"form.box", "Form Box", "Box", "A box cage, smoothed.", 0},
                         Prim{"form.plane", "Form Plane", "Patch", "A flat cage to shape into a surface.", 1},
                         Prim{"form.cylinder", "Form Cylinder", "Cylinder", "A cylinder cage with domed ends.", 2},
                         Prim{"form.sphere", "Form Sphere", "Sphere", "A sphere cage with poles.", 3},
                         Prim{"form.quadball", "Quadball", "Sphere", "A sphere cage without poles: all quads.", 4},
                         Prim{"form.torus", "Form Torus", "Torus", "A ring cage.", 5}}) {
    std::vector<Input> in;
    const int kind = pr.kind;
    if (kind == 0) in = {len("dx", "Length", 40), len("dy", "Width", 40), len("dz", "Height", 40), num("n", "Faces", 2)};
    if (kind == 1) in = {len("dx", "Length", 60), len("dy", "Width", 60), num("n", "Faces", 3)};
    if (kind == 2) in = {len("r", "Radius", 20), len("h", "Height", 50), num("n", "Around", 8), num("up", "Up", 3)};
    if (kind == 3) in = {len("r", "Radius", 25), num("n", "Around", 8), num("up", "Up", 4)};
    if (kind == 4) in = {len("r", "Radius", 25)};
    if (kind == 5) in = {len("R", "Ring Radius", 30), len("r", "Tube Radius", 10), num("n", "Around", 8), num("up", "Tube", 6)};
    in.push_back(pos("x", "X", 0));
    in.push_back(pos("y", "Y", 0));
    in.push_back(pos("z", "Z", 0));
    in.push_back(choice("level", "Smoothness", {"Coarse", "Medium", "Fine"}, "Medium"));
    reg({
        pr.id, pr.name, pr.icon, "", pr.summary,
        {"FORM", "CREATE", "", kind != 3},
        in,
        [kind](BuildCtx& c) {
          const gp_Pnt at(c.args.number("x"), c.args.number("y"), c.args.number("z"));
          fc::Cage cage;
          switch (kind) {
            case 0: cage = fc::formBox(gp_Pnt(at.X(), at.Y(), at.Z() + c.args.number("dz") / 2), c.args.number("dx"),
                                       c.args.number("dy"), c.args.number("dz"), c.args.count("n")); break;
            case 1: cage = fc::formPlane(at, c.args.number("dx"), c.args.number("dy"), c.args.count("n")); break;
            case 2: cage = fc::formCylinder(at, c.args.number("r"), c.args.number("h"), c.args.count("n"), c.args.count("up")); break;
            case 3: cage = fc::formSphere(at, c.args.number("r"), c.args.count("n"), c.args.count("up")); break;
            case 4: cage = fc::formQuadball(at, c.args.number("r")); break;
            default:
              if (c.args.number("r") >= c.args.number("R")) { c.why = "The tube must be thinner than the ring."; return false; }
              cage = fc::formTorus(at, c.args.number("R"), c.args.number("r"), c.args.count("n"), c.args.count("up"));
              break;
          }
          c.doc.addForm(fc::cageToText(cage), 2 + c.args.choice("level"));
          return true;
        },
        {},
    });
  }

  // ---- edit form: move, turn, scale ----------------------------------------
  {
    Def d{
        "form.edit", "Edit Form", "Move/Copy", "",
        "Move, turn or scale cage vertices, edges and faces; the smooth shape follows.",
        {"FORM", "MODIFY", "", true},
        {elements("Vertices, Edges, Faces", Accepts::FormVertex | Accepts::FormEdge | Accepts::FormFace),
         dist("dx", "X", 0), dist("dy", "Y", 0), dist("dz", "Z", 5),
         choice("axis", "About", {"X", "Y", "Z"}, "Z"), ang("angle", "Angle", 0),
         ratio("scale", "Scale", 1)},
        [](BuildCtx& c) {
          Picked p;
          if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
          const auto verts = fc::verticesOf(p.cage, p.verts, p.edges, p.faces);
          if (verts.empty()) { c.why = "Pick something to move."; return false; }
          const gp_Pnt ctr = centreOf(p.cage, verts);
          gp_Trsf t, r, s;
          s.SetScale(ctr, std::max(1e-6, c.args.number("scale")));
          r.SetRotation(gp_Ax1(ctr, kAxis[std::clamp(c.args.choice("axis"), 0, 2)]), c.args.number("angle"));
          t.SetTranslation(gp_Vec(c.args.number("dx"), c.args.number("dy"), c.args.number("dz")));
          fc::moveVertices(p.cage, verts, t * r * s);
          return write(c.doc, p);
        },
        {},
    };
    for (int k = 0; k < 3; ++k) {
      Manipulator m;
      m.input = k == 0 ? "dx" : k == 1 ? "dy" : "dz";
      m.frame = [k](const fc::Document& doc, const fc::Body&, const Args& a, Frame& f) {
        Picked p;
        QString why;
        if (!readPicks(doc, a.picks("elements"), p, why)) return false;
        const auto verts = fc::verticesOf(p.cage, p.verts, p.edges, p.faces);
        if (verts.empty()) return false;
        f.origin = centreOf(p.cage, verts);
        f.dir = kAxis[k];
        return true;
      };
      d.manips.push_back(m);
    }
    reg(std::move(d));
  }

  // ---- topology ---------------------------------------------------------------
  {
    Def d{
        "form.extrude", "Form Extrude", "Extrude", "",
        "Pull cage faces out, adding sides round them.",
        {"FORM", "MODIFY", "", true},
        {elements("Faces", Accepts::FormFace), dist("d", "Distance", 10)},
        [](BuildCtx& c) {
          Picked p;
          if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
          if (p.faces.empty()) { c.why = "Pick cage faces."; return false; }
          if (!fc::extrudeFaces(p.cage, p.faces, c.args.number("d"))) { c.why = "Those faces cannot be extruded."; return false; }
          return write(c.doc, p);
        },
        {},
    };
    Manipulator m;
    m.input = "d";
    m.frame = [](const fc::Document& doc, const fc::Body&, const Args& a, Frame& f) {
      Picked p;
      QString why;
      if (!readPicks(doc, a.picks("elements"), p, why) || p.faces.empty()) return false;
      const auto& face = p.cage.f[std::size_t(std::clamp(p.faces.front(), 0, int(p.cage.f.size()) - 1))];
      gp_Vec n(0, 0, 0);
      for (std::size_t i = 0; i < face.size(); ++i) {
        const gp_Pnt& a2 = p.cage.v[std::size_t(face[i])];
        const gp_Pnt& b2 = p.cage.v[std::size_t(face[(i + 1) % face.size()])];
        n += gp_Vec((a2.Y() - b2.Y()) * (a2.Z() + b2.Z()), (a2.Z() - b2.Z()) * (a2.X() + b2.X()), (a2.X() - b2.X()) * (a2.Y() + b2.Y()));
      }
      if (n.Magnitude() < 1e-12) return false;
      f.origin = centreOf(p.cage, face);
      f.dir = gp_Dir(n);
      return true;
    };
    d.manips = {m};
    reg(std::move(d));
  }

  reg({
      "form.insertedge", "Insert Edge", "Insert Edge", "",
      "A new edge loop across the ring of faces an edge belongs to.",
      {"FORM", "MODIFY", "", true},
      {elements("Edge", Accepts::FormEdge), ratio("t", "Position", 0.5)},
      [](BuildCtx& c) {
        Picked p;
        if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
        if (p.edges.empty()) { c.why = "Pick a cage edge."; return false; }
        if (!fc::insertEdgeLoop(p.cage, p.edges.front().first, p.edges.front().second, std::clamp(c.args.number("t"), 0.05, 0.95))) {
          c.why = "No ring of four-sided faces runs across that edge."; return false;
        }
        return write(c.doc, p);
      },
      {},
  });

  struct Op { const char* id; const char* name; const char* label; const char* summary; int kind; Accepts a; int minN; };
  for (const Op& op : {Op{"form.subdivide", "Subdivide", "Subdivide", "Split cage faces into four.", 0, Accepts::FormFace, 1},
                       Op{"form.bridge", "Bridge", "Bridge", "Join two cage faces with a tube of faces.", 1, Accepts::FormFace, 2},
                       Op{"form.fillhole", "Fill Hole", "Fill Hole", "Close an open boundary of the cage with a face.", 2, Accepts::FormEdge, 1},
                       Op{"form.crease", "Crease", "Crease", "Make cage edges sharp.", 3, Accepts::FormEdge, 1},
                       Op{"form.uncrease", "UnCrease", "UnCrease", "Make creased edges smooth again.", 4, Accepts::FormEdge, 1},
                       Op{"form.delete", "Form Delete", "Delete", "Remove cage faces, opening the form.", 5, Accepts::FormFace, 1},
                       Op{"form.flatten", "Flatten", "Flatten", "Put cage vertices on the plane that fits them.", 6,
                          Accepts::FormVertex | Accepts::FormFace, 1},
                       Op{"form.weld", "Weld Vertices", "Weld Vertices", "Merge one cage vertex into another.", 7, Accepts::FormVertex, 2}}) {
    const int kind = op.kind;
    reg({
        op.id, op.name, op.label, "", op.summary,
        {"FORM", "MODIFY", "", kind <= 3},
        {elements(kind == 2 ? "Boundary Edge" : kind == 7 ? "Vertices (keep, then drop)" : "Elements", op.a, op.minN)},
        [kind](BuildCtx& c) {
          Picked p;
          if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
          bool ok = false;
          switch (kind) {
            case 0: ok = fc::subdivideFaces(p.cage, p.faces); break;
            case 1: ok = p.faces.size() >= 2 && fc::bridgeFaces(p.cage, p.faces[0], p.faces[1]); break;
            case 2: ok = !p.edges.empty() && fc::fillHole(p.cage, p.edges[0].first, p.edges[0].second); break;
            case 3: fc::setCreases(p.cage, p.edges, true); ok = !p.edges.empty(); break;
            case 4: fc::setCreases(p.cage, p.edges, false); ok = !p.edges.empty(); break;
            case 5: ok = fc::deleteFaces(p.cage, p.faces); break;
            case 6: ok = fc::flatten(p.cage, fc::verticesOf(p.cage, p.verts, {}, p.faces)); break;
            case 7: ok = p.verts.size() >= 2 && fc::weld(p.cage, p.verts[0], p.verts[1]); break;
          }
          if (!ok) {
            static const char* const kWhy[] = {"Pick cage faces.", "Pick two faces with the same number of sides.",
                                               "Pick an edge on the open boundary.", "Pick cage edges.", "Pick cage edges.",
                                               "That would leave no faces.", "Pick at least three vertices.", "Pick two vertices."};
            c.why = kWhy[kind];
            return false;
          }
          return write(c.doc, p);
        },
        {},
    });
  }

  reg({
      "form.bevel", "Bevel Edge", "Bevel Edge", "",
      "Give cage edges support loops either side and lay them between: a bevel the smoothing keeps.",
      {"FORM", "MODIFY", "", false},
      {elements("Edges", Accepts::FormEdge), ratio("t", "Width", 0.2)},
      [](BuildCtx& c) {
        Picked p;
        if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
        if (p.edges.empty()) { c.why = "Pick cage edges."; return false; }
        if (!(c.args.number("t") > 0 && c.args.number("t") < 0.5)) { c.why = "The width is a fraction between 0 and 0.5."; return false; }
        if (!fc::bevelEdges(p.cage, p.edges, c.args.number("t"))) { c.why = "Those edges have no quads beside them."; return false; }
        return write(c.doc, p);
      },
      {},
  });

  reg({
      "form.insertpoint", "Insert Point", "Insert Point", "",
      "Add a cage vertex on an edge; the faces beside it gain a corner.",
      {"FORM", "MODIFY", "", false},
      {elements("Edge", Accepts::FormEdge), ratio("t", "Position", 0.5)},
      [](BuildCtx& c) {
        Picked p;
        if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
        if (p.edges.empty()) { c.why = "Pick a cage edge."; return false; }
        const double t = std::clamp(c.args.number("t"), 0.01, 0.99);
        for (const auto& e : p.edges) fc::insertPoint(p.cage, e.first, e.second, t);
        return write(c.doc, p);
      },
      {},
  });

  for (int freeze = 0; freeze < 2; ++freeze)
    reg({
        freeze ? "form.unfreeze" : "form.freeze", freeze ? "UnFreeze" : "Freeze", freeze ? "UnFreeze" : "Freeze", "",
        freeze ? "Let frozen cage vertices move again." : "Lock cage vertices: no edit moves them.",
        {"FORM", "MODIFY", "", false},
        {elements("Elements", Accepts::FormVertex | Accepts::FormEdge | Accepts::FormFace)},
        [freeze](BuildCtx& c) {
          Picked p;
          if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
          fc::setFrozen(p.cage, fc::verticesOf(p.cage, p.verts, p.edges, p.faces), freeze == 0);
          return write(c.doc, p);
        },
        {},
    });

  reg({
      "form.straighten", "Straighten", "Straighten", "",
      "Put cage vertices on the line through the two farthest apart.",
      {"FORM", "MODIFY", "", false},
      {elements("Vertices or Edges", Accepts::FormVertex | Accepts::FormEdge)},
      [](BuildCtx& c) {
        Picked p;
        if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
        if (!fc::straighten(p.cage, fc::verticesOf(p.cage, p.verts, p.edges, {}))) { c.why = "Pick at least three vertices."; return false; }
        return write(c.doc, p);
      },
      {},
  });

  reg({
      "form.slide", "Slide Edge", "Slide Edge", "",
      "Slide a chain of cage edges across the faces beside it.",
      {"FORM", "MODIFY", "", false},
      {elements("Edges", Accepts::FormEdge), ratio("s", "Slide", 0.3)},
      [](BuildCtx& c) {
        Picked p;
        if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
        if (!fc::slideEdges(p.cage, p.edges, c.args.number("s"))) { c.why = "Pick a chain of edges, and a slide between -1 and 1."; return false; }
        return write(c.doc, p);
      },
      {},
  });

  reg({
      "form.unweld", "UnWeld Edges", "UnWeld", "",
      "Cut the cage along a chain of edges that divides it, so the form opens there.",
      {"FORM", "MODIFY", "", false},
      {elements("Edges", Accepts::FormEdge)},
      [](BuildCtx& c) {
        Picked p;
        if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
        if (!fc::unweldEdges(p.cage, p.edges)) { c.why = "Pick a chain of edges that cuts the cage in two."; return false; }
        return write(c.doc, p);
      },
      {},
  });

  reg({
      "form.circular", "Circular Symmetry", "Circular", "",
      "Repeat the cage round an axis, joined where the copies meet.",
      {"FORM", "MODIFY", "", false},
      {elements("Any Part of the Form", Accepts::FormVertex | Accepts::FormEdge | Accepts::FormFace),
       choice("axis", "Axis", {"X", "Y", "Z"}, "Z"), num("count", "Copies", 4)},
      [](BuildCtx& c) {
        Picked p;
        if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
        if (!fc::circularCage(p.cage, gp_Ax1(gp_Pnt(), kAxis[std::clamp(c.args.choice("axis"), 0, 2)]), c.args.count("count"))) {
          c.why = "Two copies or more.";
          return false;
        }
        return write(c.doc, p);
      },
      {},
  });

  reg({
      "form.interpolate", "Interpolate", "Interpolate", "",
      "Move the cage so the smooth form passes through where its vertices are now.",
      {"FORM", "MODIFY", "", false},
      {elements("Any Part of the Form", Accepts::FormVertex | Accepts::FormEdge | Accepts::FormFace)},
      [](BuildCtx& c) {
        Picked p;
        if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
        fc::interpolateCage(p.cage);
        return write(c.doc, p);
      },
      {},
  });

  reg({
      "form.display", "Display Mode", "Display Mode", "",
      "Show a form as its cage (Box), smooth with the cage (Control Frame), or smooth alone.",
      {"FORM", "UTILITIES", "", false},
      {elements("Any Part of the Form", Accepts::FormVertex | Accepts::FormEdge | Accepts::FormFace),
       choice("mode", "Display", {"Control Frame", "Box", "Smooth"}, "Control Frame")},
      [](BuildCtx& c) {
        Picked p;
        if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
        c.doc.feature(p.form)->setP("display", c.args.choice("mode"));
        return true;
      },
      {},
  });

  reg({
      "form.mirror", "Form Mirror", "Mirror", "",
      "Mirror the cage about a plane and join the halves (Symmetry).",
      {"FORM", "MODIFY", "", false},
      {elements("Any Part of the Form", Accepts::FormVertex | Accepts::FormEdge | Accepts::FormFace),
       choice("plane", "Plane", {"YZ (X = offset)", "XZ (Y = offset)", "XY (Z = offset)"}, "YZ (X = offset)"),
       pos("at", "Offset", 0)},
      [](BuildCtx& c) {
        Picked p;
        if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
        const gp_Dir n = kAxis[std::clamp(c.args.choice("plane"), 0, 2)];
        const double at = c.args.number("at");
        if (!fc::mirrorCage(p.cage, gp_Pln(gp_Pnt(n.X() * at, n.Y() * at, n.Z() * at), n))) { c.why = "The mirror failed."; return false; }
        return write(c.doc, p);
      },
      {},
  });

  reg({
      "form.smoothness", "Smoothness", "Smoothness", "",
      "How finely a form is smoothed.",
      {"FORM", "MODIFY", "", false},
      {elements("Any Part of the Form", Accepts::FormVertex | Accepts::FormEdge | Accepts::FormFace),
       choice("level", "Smoothness", {"Coarse", "Medium", "Fine", "Finest"}, "Medium")},
      [](BuildCtx& c) {
        Picked p;
        if (!readPicks(c.doc, c.args.picks("elements"), p, c.why)) return false;
        fc::Feature* f = c.doc.feature(p.form);
        f->setP("level", 2 + c.args.choice("level"));
        return true;
      },
      {},
  });
}

}  // namespace cmd
