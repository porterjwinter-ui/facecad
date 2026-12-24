// The SOLID/CREATE primitive commands, as declarations.
//
// Every one is a cmd::Def: where it lives, what it collects, what it builds.
// The ribbon button, the dropdown entry, the generated dialog, live preview,
// the transaction and the undo entry all follow from that. Adding the next
// command is adding a block here, not editing four files and hoping it behaves
// like the others.
#include "../CommandRegistry.hpp"
#include "CommandInputs.hpp"
#include "../Refs.hpp"
#include "Frames.hpp"

#include "Document.hpp"

#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cstdio>
#include <cstdlib>

namespace cmd {

namespace {
// The axis a Revolve spins about: one of the sketch's own axes, or a world axis.
void revolveAxis(const fc::Document& doc, fc::FeatureId sketch, int which,
                 gp_Pnt& origin, gp_Dir& dir) {
  const gp_Pln pl = doc.sketchPlane(sketch);
  origin = pl.Location();
  dir = pl.Position().XDirection();
  switch (which) {
    case 1: dir = pl.Position().YDirection(); break;
    case 2: origin = gp_Pnt(0, 0, 0); dir = gp_Dir(1, 0, 0); break;
    case 3: origin = gp_Pnt(0, 0, 0); dir = gp_Dir(0, 1, 0); break;
    case 4: origin = gp_Pnt(0, 0, 0); dir = gp_Dir(0, 0, 1); break;
    default: break;
  }
}
// Where a primitive goes: on a picked plane or flat face (x, y on it, z
// along its normal), or at x, y, z in the model with Z up.
void placement(const fc::Document& doc, const fc::Body& body, const Args& a, gp_Pnt& origin, gp_Dir& up, gp_Dir& xdir) {
  const double x = a.number("x"), y = a.number("y"), z = a.number("z");
  gp_Pln pl;
  if (a.hasPick("on") && frames::planeOf(doc, body, a.pick("on"), pl)) {
    up = pl.Axis().Direction();
    xdir = pl.Position().XDirection();
    const gp_Dir ydir = up.Crossed(xdir);
    origin = pl.Location().Translated(gp_Vec(xdir) * x + gp_Vec(ydir) * y + gp_Vec(up) * z);
    return;
  }
  origin = gp_Pnt(x, y, z);
  up = gp_Dir(0, 0, 1);
  xdir = gp_Dir(1, 0, 0);
}
Input onPlane() { return sel("on", "On", Accepts::PlanarFace | Accepts::Plane, 0, 1); }

// The revolve axis: the picked line, edge or axis, else the choice.
bool pickedAxis(const fc::Document& doc, const fc::Body& body, const Args& a, fc::FeatureId sketch, gp_Pnt& origin, gp_Dir& dir) {
  if (a.hasPick("axisPick")) {
    gp_Ax1 ax;
    if (!frames::axisOf(doc, body, a.pick("axisPick"), ax)) return false;
    origin = ax.Location();
    dir = ax.Direction();
    return true;
  }
  revolveAxis(doc, sketch, a.choice("axis"), origin, dir);
  return true;
}
}  // namespace

void registerSolidCommands() {
  // Real primitives, not a sketch-and-extrude in disguise. A box you can type
  // three numbers into is the fastest way to get something on screen, and
  // "sketch a circle and revolve it" is not a sphere -- it is a sphere-shaped
  // apology with four extra features in the timeline.
  {
    Def d{
      "solid.box", "Box", "Box", "",
      "A rectangular solid from three lengths.",
      {"SOLID", "CREATE", "Primitive", true},
      {onPlane(), len("dx", "Length", 40), len("dy", "Width", 30), len("dz", "Height", 20),
       pos("x", "X", 0), pos("y", "Y", 0), pos("z", "Z", 0),
       operation()},
      [](BuildCtx& c) {
        gp_Pnt o; gp_Dir up, xd;
        placement(c.doc, c.body(), c.args, o, up, xd);
        const fc::FeatureId id = c.doc.addBoxAt(o.X(), o.Y(), o.Z(), c.args.number("dx"), c.args.number("dy"),
                                                c.args.number("dz"), c.args.choice("op"));
        if (fc::Feature* f = c.doc.feature(id)) { f->axisDir = up; f->planeXDir = xd; }
        return true;
      },
      {},
  };
    Manipulator m;
    m.input = "dz";
    m.frame = [](const fc::Document&, const fc::Body&, const Args& a, Frame& f) {
      f.origin = gp_Pnt(a.number("x") + a.number("dx") / 2, a.number("y") + a.number("dy") / 2,
                        a.number("z"));
      f.dir = gp_Dir(0, 0, 1);
      return true;
    };
    d.manips = {m};
    reg(std::move(d));
  }

  reg({
      "solid.cylinder", "Cylinder", "Cylinder", "",
      "A cylinder from a radius and a height.",
      {"SOLID", "CREATE", "Primitive", false},
      {onPlane(), len("r", "Radius", 10), len("h", "Height", 30),
       pos("x", "X", 0), pos("y", "Y", 0), pos("z", "Z", 0),
       choice("axis", "Axis", {"Z", "X", "Y"}, "Z"), operation()},
      [](BuildCtx& c) {
        static const gp_Dir kAxes[3] = {gp_Dir(0, 0, 1), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0)};
        gp_Pnt o; gp_Dir up, xd;
        placement(c.doc, c.body(), c.args, o, up, xd);
        if (!c.args.hasPick("on")) up = kAxes[std::clamp(c.args.choice("axis"), 0, 2)];
        c.doc.addCylinderOp(o, up, c.args.number("r"), c.args.number("h"), c.args.choice("op"));
        return true;
      },
      {},
  });

  reg({
      "solid.sphere", "Sphere", "Sphere", "",
      "A sphere from a radius.",
      {"SOLID", "CREATE", "Primitive", false},
      {onPlane(), len("r", "Radius", 20),
       pos("x", "X", 0), pos("y", "Y", 0), pos("z", "Z", 0),
       operation()},
      [](BuildCtx& c) {
        gp_Pnt o; gp_Dir up, xd;
        placement(c.doc, c.body(), c.args, o, up, xd);
        c.doc.addSphere(o, c.args.number("r"), c.args.choice("op"));
        return true;
      },
      {},
  });

  reg({
      "solid.torus", "Torus", "Torus", "",
      "A torus from a ring radius and a tube radius.",
      {"SOLID", "CREATE", "Primitive", false},
      {onPlane(), len("R", "Ring Radius", 30), len("r", "Tube Radius", 8),
       pos("x", "X", 0), pos("y", "Y", 0), pos("z", "Z", 0),
       operation()},
      [](BuildCtx& c) {
        if (c.args.number("r") >= c.args.number("R")) {
          c.why = "The tube radius must be smaller than the ring radius.";
          return false;
        }
        gp_Pnt o; gp_Dir up, xd;
        placement(c.doc, c.body(), c.args, o, up, xd);
        const fc::FeatureId id = c.doc.addTorus(o, c.args.number("R"), c.args.number("r"), c.args.choice("op"));
        if (fc::Feature* f = c.doc.feature(id)) f->axisDir = up;
        return true;
      },
      {},
  });

  reg({
      "solid.cone", "Cone", "Cylinder", "",
      "A cone, or a truncated cone when the top radius is not zero.",
      {"SOLID", "CREATE", "Primitive", false},
      {onPlane(), len("r1", "Bottom Radius", 15), pos("r2", "Top Radius", 0),
       len("h", "Height", 30),
       pos("x", "X", 0), pos("y", "Y", 0), pos("z", "Z", 0),
       operation()},
      [](BuildCtx& c) {
        if (c.args.number("r2") < 0) {
          c.why = "The top radius cannot be negative.";
          return false;
        }
        gp_Pnt o; gp_Dir up, xd;
        placement(c.doc, c.body(), c.args, o, up, xd);
        const fc::FeatureId id = c.doc.addCone(o, c.args.number("r1"), c.args.number("r2"), c.args.number("h"),
                                               c.args.choice("op"));
        if (fc::Feature* f = c.doc.feature(id)) f->axisDir = up;
        return true;
      },
      {},
  });

  reg({
      "solid.wedge", "Wedge", "Box", "",
      "A box with its top face narrowed along X.",
      {"SOLID", "CREATE", "Primitive", false},
      {len("dx", "Length", 40), len("dy", "Width", 30), len("dz", "Height", 20),
       pos("tx", "Top Length", 12), operation()},
      [](BuildCtx& c) {
        if (c.args.number("tx") < 0) {
          c.why = "The top length cannot be negative.";
          return false;
        }
        c.doc.addWedge(c.args.number("dx"), c.args.number("dy"), c.args.number("dz"),
                       c.args.number("tx"), c.args.choice("op"));
        return true;
      },
      {},
  });

  // ---- swept features ----------------------------------------------------
  //
  // A coil needs no sketch at all -- radius, pitch, turns and wire thickness
  // fully describe a spring -- so it is a primitive in the way Box is, and
  // asking a user to draw a helix by hand would be absurd.
  reg({
      "solid.coil", "Coil", "Coil", "",
      "A helical solid: a spring, a screw thread, a coil; or a flat spiral. Round, square or triangular section.",
      {"SOLID", "CREATE", "", false},
      {choice("kind", "Type", {"Helix", "Spiral"}, "Helix"),
       len("r", "Radius", 20), len("pitch", "Pitch", 8),
       ratio("turns", "Revolutions", 4), when(ang("taper", "Taper", 0), choiceIs("kind", {0})),
       choice("section", "Section", {"Circular", "Square", "Triangular (External)", "Triangular (Internal)"}, "Circular"),
       choice("position", "Position", {"On Center", "Inside", "Outside"}, "On Center"),
       len("wire", "Size", 2),
       pos("x", "X", 0), pos("y", "Y", 0), pos("z", "Z", 0),
       choice("axis", "Axis", {"Z", "X", "Y"}, "Z"), operation()},
      [](BuildCtx& c) {
        static const gp_Dir kAxes[3] = {gp_Dir(0, 0, 1), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0)};
        if (c.args.number("wire") * 2 >= c.args.number("pitch")) {
          c.why = "The section is thicker than the pitch - the turns would "
                  "intersect each other.";
          return false;
        }
        const fc::FeatureId id = c.doc.addCoil(gp_Pnt(c.args.number("x"), c.args.number("y"), c.args.number("z")),
                                               kAxes[std::clamp(c.args.choice("axis"), 0, 2)],
                                               c.args.number("r"), c.args.number("pitch"),
                                               c.args.number("turns"), c.args.number("wire"),
                                               c.args.choice("op"));
        fc::Feature* f = c.doc.feature(id);
        f->setP("section", c.args.choice("section"));
        f->setP("position", c.args.choice("position"));
        f->setP("spiral", c.args.choice("kind") == 1 ? 1 : 0);
        f->setP("taper", c.args.number("taper"));
        return true;
      },
      {},
  });

  // ---- extrude -----------------------------------------------------------
  //
  // The most-used command in any modeller. It extrudes what you PICK: the
  // shaded regions of a sketch, or flat faces of the model. Nothing is picked
  // for you -- with nothing picked it waits, and the arrow appears on the
  // first thing you click.
  {
    Def d{
        "solid.extrude", "Extrude", "Extrude", "E",
        "Pull a sketch profile or a flat face into a solid. Drag the arrow, or type the distance.",
        {"SOLID", "CREATE", "", true},
        // The extrusion has two ENDS, each said outright. End 1 goes the way
        // the profile faces: a distance, as far as a picked face or point
        // (and an offset further), or through everything. End 2 goes the
        // other way: nothing, the same as End 1 -- whatever End 1 is --, a
        // distance of its own, as far as a face, or through everything.
        //
        // "extent" is the one list this used to be (One Side, Symmetric, Two
        // Sides, Through All, To Object). It is kept, unseen: designs made
        // with it reopen on the ends it meant, and whatever sets it by id
        // still gets them (sync, below).
        {sel("profile", "Profile", Accepts::Profile | Accepts::Text | Accepts::PlanarFace, 1, -1),
         hidden(choice("extent", "Direction", {"One Side", "Symmetric", "Two Sides", "Through All", "To Object"}, "One Side")),
         shown(choice("end1", "End 1", {"Distance", "To face", "To point", "Through all"}, "Distance")),
         when(dist("h", "Distance", 10), choiceIs("end1", {0})),
         when(sel("to", "To face", Accepts::Face | Accepts::Plane, 0, 1), choiceIs("end1", {1})),
         when(sel("toPoint", "To point", Accepts::Vertex, 0, 1), choiceIs("end1", {2})),
         when(shown(pos("off1", "Offset", 0)), choiceIs("end1", {1, 2})),
         [] {
           // ("Same": as End 1, the other way.)
           Input i = shown(choice("end2", "End 2", {"None", "Same", "Distance", "To face", "Through all"}, "None"));
           i.also = {"sym=Same", "symmetric=Same", "both=Same"};
           return i;
         }(),
         when([] { Input i = dist("h2", "Distance 2", 10); i.optional = true; return i; }(), choiceIs("end2", {2})),
         when(sel("to2", "To face 2", Accepts::Face | Accepts::Plane, 0, 1), choiceIs("end2", {3})),
         when(shown(pos("off2", "Offset 2", 0)), choiceIs("end2", {3})),
         ang("taper", "Taper", 0),
         pos("start", "Start", 0),
         yesno("thin", "Thin", false),
         when(len("thinT", "Wall", 2), flagIs("thin")),
         when(choice("thinSide", "Side", {"Inside", "Outside", "Center"}, "Inside"), flagIs("thin")),
         when(choice("measure", "Measure", {"Whole Length", "Half Length"}, "Whole Length"),
              [](const Args& a) { return a.choice("end1") == 0 && a.choice("end2") == 1; }),
         operation()},
        [](BuildCtx& c) {
          const auto& picks = c.args.picks("profile");
          if (picks.empty()) { c.why = "Click a sketch profile or a flat face to extrude."; return false; }
          const int e1 = c.args.choice("end1"), e2 = c.args.choice("end2");
          double h = c.args.number("h"), h2 = c.args.number("h2");
          const double off1 = c.args.number("off1"), off2 = c.args.number("off2");
          // What each end is, in the words the feature keeps (Document.cpp,
          // Pad): "dist", "to" a face or point of the model, "all"; End 2
          // also "none" and "same".
          std::string k1 = "dist", k2 = "none";
          fc::ElementKey t1, t2;
          // A plane does not move with the model: its distance is just a
          // distance, measured once along the extrusion.
          auto toPlane = [&](const fc::ElementKey& t, double& out) {
            gp_Pln pl;
            gp_Pnt at; gp_Dir n;
            if (!frames::planeOf(c.doc, c.body(), t, pl) ||
                !frames::pickFrame(c.doc, c.body(), picks, at, n)) { c.why = "That plane cannot be reached."; return false; }
            const double den = gp_Vec(n).Dot(gp_Vec(pl.Axis().Direction()));
            if (std::fabs(den) < 1e-9) { c.why = "That plane is parallel to the extrusion."; return false; }
            out = gp_Vec(at, pl.Location()).Dot(gp_Vec(pl.Axis().Direction())) / den;
            return true;
          };
          // An offset is further the way the end already goes.
          auto further = [](double reach, double off) { return reach < 0 ? reach - off : reach + off; };
          if (e1 == 1) {
            if (!c.args.hasPick("to")) { c.why = "Pick the face or plane to extrude to."; return false; }
            const auto& t = c.args.pick("to");
            if (refs::isCell(t)) { k1 = "to"; t1 = t; }
            else {
              double reach = 0;
              if (!toPlane(t, reach)) return false;
              h = further(reach, off1);
            }
          } else if (e1 == 2) {
            if (!c.args.hasPick("toPoint")) { c.why = "End 1: pick a point"; return false; }
            k1 = "to";
            t1 = c.args.pick("toPoint");
          } else if (e1 == 3) {
            k1 = "all";
          }
          if (e2 == 1) k2 = "same";
          else if (e2 == 2) k2 = "dist";
          else if (e2 == 4) k2 = "all";
          else if (e2 == 3) {
            if (!c.args.hasPick("to2")) { c.why = "End 2: pick a face"; return false; }
            const auto& t = c.args.pick("to2");
            if (refs::isCell(t)) { k2 = "to"; t2 = t; }
            else {
              double reach = 0;
              if (!toPlane(t, reach)) return false;
              h2 = further(-reach, off2);
              k2 = "dist";
            }
          }
          if (k2 != "dist") h2 = 0.0;
          // The ends the kernel has always had a word for keep that word
          // (0 one side, 1 symmetric, 2 two sides, 3 through all both ways):
          // such a step is the step it always was. Every other pair is kept
          // as the two ends themselves.
          const int extent = k1 == "dist" && k2 == "none" ? 0
                           : k1 == "dist" && k2 == "same" ? 1
                           : k1 == "dist" && k2 == "dist" ? 2
                           : k1 == "all" && (k2 == "all" || k2 == "same") ? 3 : -1;
          // Symmetric, the distance is the whole length unless it is each
          // side's -- said to the feature, not worked into the number, so the
          // number stays what was typed (and tied to whatever it was typed as).
          const bool halfLength = extent == 1 && c.args.choice("measure") == 1;
          auto options = [&](fc::FeatureId id) {
            fc::Feature* f = c.doc.feature(id);
            if (!f) return;
            f->setP("taper", c.args.number("taper"));
            f->setP("half", halfLength ? 1 : 0);
            f->setP("start", c.args.number("start"));
            f->setP("thin", c.args.flag("thin") ? 1 : 0);
            f->setP("thinT", c.args.number("thinT"));
            f->setP("thinSide", c.args.choice("thinSide"));
            for (auto& q : f->params) if (q.name == "taper") q.isAngle = true;
            if (extent >= 0) return;
            f->props["end1"] = k1;
            f->props["end2"] = k2;
            f->setP("off1", off1);
            f->setP("off2", off2);
            // What the ends go to, after whatever else it refers to: End 1's
            // first. They stay references -- the ends follow them.
            if (k1 == "to") { f->refs.push_back(t1); f->props["to"] = "1"; }
            if (k2 == "to") { f->refs.push_back(t2); f->props["to2"] = "1"; }
          };
          // Faces of the model.
          std::vector<fc::ElementKey> faces;
          for (const auto& k : picks) if (refs::isCell(k) && k.kind == fc::Kind::Face) faces.push_back(k);
          if (!faces.empty()) {
            options(c.doc.addFaceExtrude(faces, h, c.args.choice("op"), std::max(extent, 0), h2));
            return true;
          }
          // Profiles of one sketch: regions, letters one by one, whole texts.
          const frames::Regions regions = frames::regionsOf(picks);
          if (!regions.any()) { c.why = "Click a sketch profile or a flat face to extrude."; return false; }
          const fc::FeatureId id = c.doc.addPadEx(regions.sketch, h, c.args.choice("op"), std::max(extent, 0), h2, -1);
          if (fc::Feature* f = c.doc.feature(id)) frames::keepRegions(*f, regions);
          options(id);
          return true;
        },
        {},
    };
    // The arrow: at the middle of what was picked, pointing the way the
    // extrusion grows. Symmetric splits the distance about the plane, so the
    // arrow sits at half of it.
    Manipulator m;
    m.input = "h";
    m.frame = [](const fc::Document& doc, const fc::Body& base, const Args& a, Frame& f) {
      if (a.choice("end1") != 0) return false;
      if (!frames::pickFrame(doc, base, a.picks("profile"), f.origin, f.dir)) return false;
      f.scale = a.choice("end2") == 1 && a.choice("measure") == 0 ? 0.5 : 1.0;
      return true;
    };
    Manipulator back;
    back.input = "h2";
    back.frame = [](const fc::Document& doc, const fc::Body& base, const Args& a, Frame& f) {
      if (a.choice("end2") != 2) return false;
      if (!frames::pickFrame(doc, base, a.picks("profile"), f.origin, f.dir)) return false;
      f.dir.Reverse();
      return true;
    };
    d.manips = {m, back};
    // The old list and the two ends say the same thing: whichever was
    // changed, the other follows. A step from before the ends (it has the
    // list and no ends) opens on the ends its list meant.
    d.sync = [](Args& a, const QString& changed) {
      static const int kEnds[5][2] = {{0, 0}, {0, 1}, {0, 2}, {3, 4}, {1, 0}};
      const int old = a.choice("extent");
      const int e1 = a.choice("end1"), e2 = a.choice("end2");
      if (changed == "extent" || (changed.isEmpty() && e1 == 0 && e2 == 0 && old >= 1 && old <= 4)) {
        if (old < 0 || old > 4) return;
        a.setChoice("end1", kEnds[old][0]);
        a.setChoice("end2", kEnds[old][1]);
        return;
      }
      int now = 0;                                   // ends the list has no word for
      for (int i = 0; i < 5; ++i) if (kEnds[i][0] == e1 && kEnds[i][1] == e2) now = i;
      if (e1 == 3 && e2 == 1) now = 3;
      a.setChoice("extent", now);
    };
    reg(std::move(d));
  }

  {
    Def d{
        "solid.revolve", "Revolve", "Revolve", "",
        "Spin a sketch profile about an axis: a sketch line, a model edge or an axis. Swing the arc, or type the angle.",
        {"SOLID", "CREATE", "", true},
        {sel("profile", "Profile", Accepts::Profile, 1, 1),
         shown(sel("axisPick", "Axis", Accepts::Edge | Accepts::SketchCurve | Accepts::Axis, 0, 1)),
         when(choice("axis", "Or Axis", {"Sketch X axis", "Sketch Y axis", "X", "Y", "Z"}, "Sketch X axis"),
              [](const Args& a) { return !a.hasPick("axisPick"); }),
         choice("extent", "Type", {"One Side", "Symmetric", "Two Sides"}, "One Side"),
         ang("angle", "Angle", 360),
         when([] { Input i = ang("angle2", "Angle 2", 90); i.optional = true; return i; }(), choiceIs("extent", {2})),
         operation()},
        [](BuildCtx& c) {
          if (!c.args.hasPick("profile") || !refs::isProfile(c.args.pick("profile"))) {
            c.why = "Click a sketch profile to revolve.";
            return false;
          }
          const fc::FeatureId sketch = c.args.pick("profile").feature;
          const int index = refs::profileIndex(c.args.pick("profile"));
          gp_Pnt origin; gp_Dir dir;
          if (!pickedAxis(c.doc, c.body(), c.args, sketch, origin, dir)) { c.why = "That cannot be used as an axis: pick a straight line or edge."; return false; }
          const fc::FeatureId id =
              c.doc.addRevolve(sketch, origin, dir, c.args.number("angle"), c.args.choice("op"));
          if (fc::Feature* f = c.doc.feature(id)) {
            f->setP("profile", index);
            f->setP("extent", c.args.choice("extent"));
            f->setP("angle2", c.args.number("angle2"));
            for (auto& q : f->params) if (q.name == "angle2") q.isAngle = true;
          }
          return true;
        },
        {},
    };
    // The arc: around the axis, out at the profile, swung through the angle.
    Manipulator m;
    m.type = Manipulator::Type::Angular;
    m.input = "angle";
    m.frame = [](const fc::Document& doc, const fc::Body&, const Args& a, Frame& f) {
      if (!a.hasPick("profile")) return false;
      gp_Pnt at; gp_Dir n;
      if (!frames::profileFrame(doc, a.pick("profile"), at, n)) return false;
      gp_Pnt o; gp_Dir axis;
      if (!pickedAxis(doc, doc.body(), a, a.pick("profile").feature, o, axis)) return false;
      const gp_Vec toProfile(o, at);
      const gp_Vec along = gp_Vec(axis) * toProfile.Dot(gp_Vec(axis));
      const gp_Vec out = toProfile - along;
      if (out.Magnitude() < 1e-6) return false;     // the profile is ON the axis
      f.origin = o.Translated(along);
      f.dir = axis;
      f.ref = gp_Dir(out);
      f.radius = out.Magnitude();
      if (a.choice("extent") == 1) {
        // Symmetric: the arc starts half the angle back.
        gp_Vec r(f.ref);
        r.Rotate(gp_Ax1(gp_Pnt(), axis), -a.number("angle") / 2);
        f.ref = gp_Dir(r);
      }
      return true;
    };
    d.manips = {m};
    reg(std::move(d));
  }

  reg({
      "solid.sweep", "Sweep", "Sweep", "",
      "Sweep a profile along a path: sketch curves or a whole sketch, edges of a body that join end to end, or one face - "
      "round its boundary, following the face. Optionally steered by a guide rail or a guide surface, twisted and tapered.",
      {"SOLID", "CREATE", "", false},
      {sel("profile", "Profile", Accepts::Profile, 1, 1),
       sel("path", "Path", Accepts::Sketch | Accepts::SketchCurve | Accepts::Edge | Accepts::Face, 1, -1),
       sel("guide", "Rail", Accepts::SketchCurve, 0, -1),
       when(choice("railScale", "Scaling", {"None", "Scale"}, "Scale"), [](const Args& a) { return a.hasPick("guide"); }),
       sel("surface", "Surface", Accepts::Face, 0, 1),
       choice("orient", "Orientation", {"Perpendicular", "Parallel"}, "Perpendicular"),
       ratio("scale", "Scale", 1),
       ang("twist", "Twist", 0),
       ratio("extent", "Extent", 1),
       operation()},
      [](BuildCtx& c) {
        if (!c.args.hasPick("profile") || !c.args.hasPick("path")) {
          c.why = "Sweep needs a profile and a path.";
          return false;
        }
        const fc::FeatureId prof = c.args.pick("profile").feature;
        const auto& pathPicks = c.args.picks("path");
        // The path is drawn -- curves of a sketch, or a whole one -- or it is
        // picked from the body: edges that join end to end, or one face to go
        // round. One kind or the other; which edges make a path, and where a
        // face's boundary runs, is for the kernel to say when it builds (and
        // again each time the body changes).
        std::vector<fc::ElementKey> onBody;
        bool face = false;
        for (const auto& k : pathPicks)
          if (refs::isCell(k)) { onBody.push_back(k); face = face || k.kind == fc::Kind::Face; }
        if (!onBody.empty() && onBody.size() != pathPicks.size()) {
          c.why = "The path is sketch curves, or edges of a body - not both. Click the ones not wanted again to take them out.";
          return false;
        }
        if (face && onBody.size() > 1) {
          c.why = "To sweep round a face, pick that one face alone. Otherwise pick edges that join end to end.";
          return false;
        }
        const fc::FeatureId path = onBody.empty() ? pathPicks.front().feature : 0;
        if (prof == path) { c.why = "The path must be in a different sketch from the profile."; return false; }
        if (c.args.number("scale") <= 0) { c.why = "The end scale must be more than zero."; return false; }
        const int op = c.args.choice("op");
        const fc::FeatureId id = onBody.empty() ? c.doc.addSweep(prof, path, c.args.choice("orient") == 1, op)
                                                : c.doc.addSweepAlong(prof, onBody, c.args.choice("orient") == 1, op);
        fc::Feature* f = c.doc.feature(id);
        f->setP("profile", refs::profileIndex(c.args.pick("profile")));
        f->setP("scale", c.args.number("scale"));
        f->setP("twist", c.args.number("twist"));
        f->setP("railScale", c.args.choice("railScale") == 1 ? 1 : 0);
        if (c.args.number("extent") <= 0 || c.args.number("extent") > 1) { c.why = "The distance along the path runs from 0 to 1."; return false; }
        f->setP("extent", c.args.number("extent"));
        // (After the path's own references, when the path is on the body.)
        if (c.args.hasPick("surface")) f->refs.push_back(c.args.pick("surface"));
        std::vector<fc::FeatureId> curves;
        for (const auto& k : pathPicks) if (refs::isCurve(k) && k.feature == path) curves.push_back(fc::FeatureId(k.seed));
        if (!curves.empty()) f->props["pathCurves"] = fc::Document::idList(curves);
        const auto& guide = c.args.picks("guide");
        if (!guide.empty()) {
          std::vector<fc::FeatureId> g;
          for (const auto& k : guide) if (refs::isCurve(k) && k.feature == guide.front().feature) g.push_back(fc::FeatureId(k.seed));
          f->profiles.push_back(guide.front().feature);
          f->props["guideCurves"] = fc::Document::idList(g);
        }
        return true;
      },
      {},
  });

  reg({
      "solid.loft", "Loft", "Loft", "",
      "A solid through profiles and flat faces, in the order picked, optionally from or to a point, "
      "with its ends square to their sections or tangent to the faces around them.",
      {"SOLID", "CREATE", "", true},
      {sel("sections", "Profiles", Accepts::Profile | Accepts::PlanarFace, 1, -1),
       choice("type", "Transition", {"Smooth", "Ruled"}, "Smooth"),
       yesno("closed", "Closed", false),
       sel("startPoint", "Start Point", Accepts::SketchCurve, 0, 1),
       sel("endPoint", "End Point", Accepts::SketchCurve, 0, 1),
       choice("start", "Start Condition", {"Free", "Direction", "Tangent"}, "Free"),
       when(ang("startAngle", "Start Angle", 0), choiceIs("start", {1})),
       when(ratio("startWeight", "Start Weight", 1), choiceIs("start", {1, 2})),
       choice("end", "End Condition", {"Free", "Direction", "Tangent"}, "Free"),
       when(ang("endAngle", "End Angle", 0), choiceIs("end", {1})),
       when(ratio("endWeight", "End Weight", 1), choiceIs("end", {1, 2})),
       sel("centerline", "Centerline", Accepts::SketchCurve, 0, -1),
       sel("rail", "Rail", Accepts::SketchCurve, 0, -1),
       operation()},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("sections");
        auto pointPick = [&](const QString& id, std::string& out) {
          if (!c.args.hasPick(id)) return true;
          const fc::ElementKey k = c.args.pick(id);
          const fc::sketch::Sketch* sk = refs::isCurve(k) ? c.doc.sketchOf(k.feature) : nullptr;
          const fc::sketch::Entity* e = sk ? sk->entity(fc::sketch::EntityId(k.seed)) : nullptr;
          if (!e || e->type != fc::sketch::GeomType::Point) { c.why = "A loft can start or end at a sketch point only."; return false; }
          out = std::to_string(k.feature) + "|" + std::to_string(k.seed);
          return true;
        };
        std::string startPt, endPt;
        if (!pointPick("startPoint", startPt) || !pointPick("endPoint", endPt)) return false;
        if (picks.size() + !startPt.empty() + !endPt.empty() < 2 || picks.empty()) {
          c.why = "Pick at least two profiles or faces in order, or a profile and a point.";
          return false;
        }
        if (c.args.number("startWeight") <= 0 || c.args.number("endWeight") <= 0) { c.why = "Weights must be more than zero."; return false; }
        const fc::FeatureId id = c.doc.addLoft({});
        fc::Feature* f = c.doc.feature(id);
        std::string list;
        for (const auto& k : picks) {
          std::string tok;
          if (refs::isProfile(k)) {
            tok = "p" + std::to_string(k.feature) + ":" + std::to_string(refs::profileIndex(k));
            if (std::find(f->profiles.begin(), f->profiles.end(), k.feature) == f->profiles.end()) f->profiles.push_back(k.feature);
          } else {
            tok = "f" + std::to_string(f->refs.size());
            f->refs.push_back(k);
          }
          list += (list.empty() ? "" : ",") + tok;
        }
        f->props["sections"] = list;
        auto curves = [&](const QString& id) {
          std::string out;
          fc::FeatureId sk = 0;
          for (const auto& k : c.args.picks(id)) {
            if (!refs::isCurve(k)) continue;
            if (!sk) { sk = k.feature; out = std::to_string(sk) + "|"; }
            if (k.feature != sk) continue;
            out += (out.back() == '|' ? "" : ",") + std::to_string(k.seed);
          }
          return out;
        };
        if (const std::string cl = curves("centerline"); !cl.empty()) f->props["centerline"] = cl;
        if (const std::string rl = curves("rail"); !rl.empty()) f->props["rail"] = rl;
        f->setP("ruled", c.args.choice("type") == 1 ? 1 : 0);
        f->setP("closed", c.args.flag("closed") ? 1 : 0);
        f->setP("op", c.args.choice("op"));
        if (!startPt.empty()) f->props["startPoint"] = startPt;
        if (!endPt.empty()) f->props["endPoint"] = endPt;
        for (const char* w : {"start", "end"}) {
          const QString q = QString::fromLatin1(w);
          f->setP(w, c.args.choice(q));
          f->setP(std::string(w) + "Angle", c.args.number(q + "Angle"));
          f->setP(std::string(w) + "Weight", c.args.number(q + "Weight"));
        }
        return true;
      },
      {},
  });

  reg({
      "solid.pipe", "Pipe", "Pipe", "",
      "A tube following a sketched path, solid or hollow.",
      {"SOLID", "CREATE", "", false},
      {sel("path", "Path", Accepts::Sketch, 1, 1),
       len("outer", "Outer Radius", 6), pos("inner", "Inner Radius", 0),
       choice("pop", "Operation", {"Join", "Cut"}, "Join")},
      [](BuildCtx& c) {
        if (c.args.number("inner") >= c.args.number("outer")) {
          c.why = "The inner radius must be smaller than the outer radius.";
          return false;
        }
        if (!c.args.hasPick("path")) { c.why = "Pipe needs a sketched path to follow."; return false; }
        c.doc.addPipe(c.args.pick("path").feature, c.args.number("outer"),
                      c.args.number("inner"), c.args.choice("pop") == 1 ? 2 : 1);
        return true;
      },
      {},
  });
}

}  // namespace cmd
