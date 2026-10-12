// The Python API.
//
// A fresh API, not a FreeCAD-compatible one: existing FreeCAD macros will
// not run here. The shape is deliberately familiar to anyone who has
// scripted FreeCAD, but the identity model underneath is different and
// pretending otherwise would be dishonest.
//
// The one rule worth stating: a face is addressed by a KEY, never by an
// ordinal. There is no `Face6` in this API, because an ordinal is exactly
// what stops surviving the next recompute.

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/operators.h>
#include <array>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

#include "Document.hpp"
#include "Interop.hpp"
#include "Serialize.hpp"
#include "SketchShape.hpp"

#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>

#include <stdexcept>

namespace py = pybind11;
using namespace fc;

namespace {

std::size_t faceCount(const Body& b) { return b.faceCount(); }

double volumeOf(const Body& b) {
  if (b.isNull()) return 0.0;
  GProp_GProps g; BRepGProp::VolumeProperties(b.shape(), g); return g.Mass();
}

// The file API reports through IoResult in C++ because a caller there has to
// be made to look at it. Python already has an error channel, and it is the
// one a script will actually handle, so the result is raised instead.
void saveOrRaise(const Document& d, const std::string& path) {
  const IoResult r = saveDocument(d, path);
  if (!r.ok) throw std::runtime_error(r.error);
}
void loadOrRaise(Document& d, const std::string& path) {
  const IoResult r = loadDocument(path, d);
  if (!r.ok) throw std::runtime_error(r.error);
}

}  // namespace

PYBIND11_MODULE(facecad, m) {
  m.doc() = "facecad - face-first parametric CAD on OCCT";

  py::enum_<Kind>(m, "Kind")
      .value("Face", Kind::Face).value("Edge", Kind::Edge).value("Vertex", Kind::Vertex);

  py::enum_<Provenance>(m, "Provenance")
      .value("Primitive", Provenance::Primitive)
      .value("Generated", Provenance::Generated)
      .value("Modified",  Provenance::Modified)
      .value("Derived",   Provenance::Derived);

  py::enum_<Confidence>(m, "Confidence")
      .value("Exact",     Confidence::Exact)
      .value("Matched",   Confidence::Matched)
      .value("Ambiguous", Confidence::Ambiguous)
      .value("Lost",      Confidence::Lost);

  py::class_<ElementKey>(m, "ElementKey",
      "A durable, generative name for a face, edge or vertex.\n"
      "Derived from how the cell was made, not from where it sits in an\n"
      "iteration order, so it survives rebuilds.")
      .def_readonly("feature", &ElementKey::feature)
      .def_readonly("kind",    &ElementKey::kind)
      .def_readonly("provenance", &ElementKey::prov)
      .def("__repr__", [](const ElementKey& k){ return "<ElementKey " + k.str() + ">"; })
      .def("__eq__", [](const ElementKey& a, const ElementKey& b){ return a == b; })
      .def("__hash__", [](const ElementKey& k){ return py::hash(py::int_(k.hash())); });

  py::class_<Resolved>(m, "Resolved")
      .def_readonly("confidence", &Resolved::conf)
      .def_property_readonly("count", [](const Resolved& r){ return r.shapes.size(); })
      .def("__repr__", [](const Resolved& r){
        const char* c = r.conf==Confidence::Exact?"Exact":
                        r.conf==Confidence::Matched?"Matched":
                        r.conf==Confidence::Ambiguous?"Ambiguous":"Lost";
        return std::string("<Resolved ") + c + " n=" + std::to_string(r.shapes.size()) + ">";
      });

  py::class_<Body>(m, "Body")
      .def_property_readonly("face_count", &faceCount)
      .def_property_readonly("volume", &volumeOf)
      .def_property_readonly("is_null", &Body::isNull)
      .def("keys", &Body::keys, "Every named cell in this body.")
      .def("faces", [](const Body& b){
        std::vector<ElementKey> f;
        for (const auto& k : b.keys()) if (k.kind == Kind::Face) f.push_back(k);
        return f;
      }, "Just the face keys.")
      .def("edges", [](const Body& b){
        std::vector<ElementKey> e;
        for (const auto& k : b.keys()) if (k.kind == Kind::Edge) e.push_back(k);
        return e;
      }, "Just the edge keys. Every one is Derived from the faces that bound\n"
         "it, so picking an edge is picking a pair of faces.")
      .def("resolve", &Body::resolve, py::arg("key"),
           "Resolve a durable name against this body. Returns a Resolved\n"
           "carrying a Confidence: Ambiguous hands back every candidate\n"
           "rather than guessing, and Lost means the cell is genuinely gone.");

  py::class_<EdgeSelection>(m, "EdgeSelection",
      "What resolving a keyed fillet/chamfer's picks produced.\n\n"
      "`lost` and `ambiguous` list the picks that did not resolve cleanly.\n"
      "An ambiguous pick contributes no edges: the blend refuses rather than\n"
      "choosing one of the candidates for you.")
      .def_readonly("confidence", &EdgeSelection::conf)
      .def_readonly("ambiguous", &EdgeSelection::ambiguous)
      .def_readonly("lost", &EdgeSelection::lost)
      .def_readonly("error", &EdgeSelection::error)
      .def_property_readonly("count", [](const EdgeSelection& s){ return s.edges.size(); })
      .def_property_readonly("ok", &EdgeSelection::ok)
      .def("__repr__", [](const EdgeSelection& s){
        return "<EdgeSelection n=" + std::to_string(s.edges.size()) +
               (s.error.empty() ? "" : " " + s.error) + ">";
      });

  m.def("select_edges", &selectEdges, py::arg("body"), py::arg("picks"),
        py::arg("tangent_chain") = true, py::arg("angle_tol_deg") = 5.0,
        "Expand edge and face picks into the edges a blend would operate on.\n"
        "A face pick expands to the edges bounding it; with tangent_chain each\n"
        "edge also pulls in the tangentially continuous chain it belongs to.\n"
        "Nothing here is persisted -- the document keeps the pick.");

  py::enum_<FeatureKind>(m, "FeatureKind")
      .value("Box", FeatureKind::Box).value("Cylinder", FeatureKind::Cylinder)
      .value("Cut", FeatureKind::Cut).value("Fuse", FeatureKind::Fuse)
      .value("Fillet", FeatureKind::Fillet).value("OffsetFace", FeatureKind::OffsetFace)
      .value("Sketch", FeatureKind::Sketch).value("Pad", FeatureKind::Pad)
      .value("FilletEdges", FeatureKind::FilletEdges)
      .value("Chamfer", FeatureKind::Chamfer);

  py::class_<Feature>(m, "Feature")
      .def_readonly("id", &Feature::id)
      .def_readonly("kind", &Feature::kind)
      .def_readonly("name", &Feature::name)
      .def_readwrite("suppressed", &Feature::suppressed)
      .def_readonly("error", &Feature::error)
      .def_readonly("refs", &Feature::refs,
                    "The durable picks this feature consumes, as stored.")
      .def_readonly("last_resolve", &Feature::lastResolve,
                    "How well those picks resolved on the last recompute.\n"
                    "Anything but Exact is a reference the UI should flag.")
      .def("get", &Feature::p, py::arg("name"), py::arg("default") = 0.0)
      .def("set", &Feature::setP, py::arg("name"), py::arg("value"))
      .def("__repr__", [](const Feature& f){ return "<Feature " + f.name + ">"; });

  py::class_<RecomputeReport>(m, "RecomputeReport")
      .def_readonly("ok", &RecomputeReport::ok)
      .def_readonly("error", &RecomputeReport::error)
      .def_readonly("ambiguous_refs", &RecomputeReport::ambiguousRefs)
      .def_readonly("lost_refs", &RecomputeReport::lostRefs)
      .def("__bool__", [](const RecomputeReport& r){ return r.ok; })
      .def("__repr__", [](const RecomputeReport& r){
        return r.ok ? std::string("<RecomputeReport ok>")
                    : "<RecomputeReport failed: " + r.error + ">";
      });

  py::class_<Document>(m, "Document",
      "A feature graph that rebuilds the model from parameters.\n\n"
      "Every mutation goes through a transaction: if the recompute fails the\n"
      "document is restored exactly as it was, so 'the model is unchanged' is\n"
      "a true statement rather than a hope.")
      .def(py::init<>())
      .def("add_box", [](Document& d, double dx, double dy, double dz,
                         std::array<double,3> at) {
             return d.addBox(dx, dy, dz, gp_Pnt(at[0], at[1], at[2]));
           }, py::arg("dx"), py::arg("dy"), py::arg("dz"),
              py::arg("at") = std::array<double,3>{0,0,0})
      .def("add_cylinder", &Document::addCylinder,
           py::arg("x"), py::arg("y"), py::arg("z"), py::arg("r"), py::arg("h"))
      .def("add_cut", &Document::addCut, py::arg("tool"))
      .def("add_fuse", &Document::addFuse, py::arg("tool"))
      .def("add_fillet", &Document::addFillet, py::arg("radius"),
           "Round every edge. Convenient, but not what a user does.")
      .def("add_fillet_by_keys", &Document::addFilletByKeys,
           py::arg("picks"), py::arg("radius"), py::arg("tangent_chain") = true,
           "Round the cells named by `picks` -- edge keys, face keys, or both.\n"
           "The picks are stored as given and resolved against the body on\n"
           "every recompute, so a fillet stays on the edge it was placed on\n"
           "when an upstream dimension changes. A face pick stays a face pick;\n"
           "it is never expanded into edge ordinals in the document.")
      .def("add_chamfer", &Document::addChamfer,
           py::arg("picks"), py::arg("distance"), py::arg("tangent_chain") = true,
           "As add_fillet_by_keys, with a mitre instead of a blend.")
      .def("add_sketch", &Document::addSketch,
           "Add a sketch feature. Edit it via sketch(id), then recompute.")
      .def("sketch", &Document::sketchOf, py::arg("id"),
           py::return_value_policy::reference_internal)
      .def("set_sketch_plane", [](Document& d, FeatureId id,
                                 std::array<double,3> o,
                                 std::array<double,3> n,
                                 std::array<double,3> x) {
             return d.setSketchPlane(id, gp_Pnt(o[0],o[1],o[2]),
                                     gp_Dir(n[0],n[1],n[2]),
                                     gp_Dir(x[0],x[1],x[2]));
           }, py::arg("sketch"), py::arg("origin"), py::arg("normal"), py::arg("xdir"),
           "Place a sketch. Pads extrude along the plane's normal.")
      .def("set_sketch_plane_on_face", &Document::setSketchPlaneOnFace,
           py::arg("sketch"), py::arg("face"),
           "Anchor a sketch to a face by durable key, so it follows that face\n"
           "when the model changes. A Lost reference is reported, never\n"
           "silently replaced by global XY.")
      .def("add_revolve", [](Document& d, FeatureId sk, std::array<double,3> o,
                            std::array<double,3> ax, double angle, int op) {
             return d.addRevolve(sk, gp_Pnt(o[0],o[1],o[2]),
                                 gp_Dir(ax[0],ax[1],ax[2]), angle, op);
           }, py::arg("sketch"), py::arg("origin"), py::arg("axis"),
              py::arg("angle"), py::arg("op") = 1,
           "Revolve a sketch profile. angle in radians; op 0=new, 1=fuse, 2=cut.")
      .def("add_loft", &Document::addLoft, py::arg("sketches"),
           "Loft through the profiles of several sketch features, in order.")
      .def("add_mirror", [](Document& d, std::array<double,3> o,
                            std::array<double,3> n) {
             return d.addMirror(gp_Pnt(o[0],o[1],o[2]), gp_Dir(n[0],n[1],n[2]));
           }, py::arg("origin"), py::arg("normal"))
      .def("add_mirror_on_face", &Document::addMirrorOnFace, py::arg("face"),
           "Mirror about a picked planar face, so the mirror follows that face.")
      .def("add_linear_pattern", [](Document& d, std::array<double,3> dir,
                                    double step, int count) {
             return d.addLinearPattern(gp_Dir(dir[0],dir[1],dir[2]), step, count);
           }, py::arg("direction"), py::arg("step"), py::arg("count"))
      .def("add_circular_pattern", [](Document& d, std::array<double,3> o,
                                      std::array<double,3> ax, int count,
                                      double span) {
             return d.addCircularPattern(gp_Pnt(o[0],o[1],o[2]),
                                         gp_Dir(ax[0],ax[1],ax[2]), count, span);
           }, py::arg("origin"), py::arg("axis"), py::arg("count"),
              py::arg("span") = 6.283185307179586)
      .def("add_shell", &Document::addShell, py::arg("open_faces"), py::arg("thickness"),
           "Hollow the body, opening the given faces. Negative thickness\n"
           "hollows inward. A Lost or Ambiguous face reference refuses the\n"
           "operation rather than shelling a different face.")
      .def("add_pad", &Document::addPad,
           py::arg("sketch"), py::arg("height"), py::arg("op") = 1,
           "Extrude a sketch feature. op: 0 = new body, 1 = fuse, 2 = cut.\n"
           "The pad refers to the sketch BY FEATURE ID, so editing a sketch\n"
           "dimension and recomputing rebuilds the solid from the new profile.")
      .def("push_face", &Document::addOffsetFace, py::arg("face"), py::arg("distance"),
           "Move a face along its own normal and re-heal the solid.\n"
           "This is a local face operation, not an extrude-and-boolean.")
      .def("feature", py::overload_cast<FeatureId>(&Document::feature),
           py::arg("id"), py::return_value_policy::reference_internal)
      .def_property_readonly("features", &Document::features)
      .def_property_readonly("body", &Document::body, py::return_value_policy::reference_internal)
      .def("recompute", [](fc::Document& d) { return d.recompute(); })
      .def("transact", [](Document& d, const std::string& label, py::function fn){
             return d.transact(label, [&]{ fn(); });
           }, py::arg("label"), py::arg("edit"),
           "Run `edit`, then recompute. On failure everything is rolled back.")
      .def("undo", &Document::undo).def("redo", &Document::redo)
      .def_property_readonly("can_undo", &Document::canUndo)
      .def_property_readonly("can_redo", &Document::canRedo)
      .def_property("marker", &Document::marker, &Document::setMarker,
                    "Timeline position. Features after it are excluded.")
      .def("save", &saveOrRaise, py::arg("path"),
           "Write the document as plain-text JSON. Diffable and greppable on\n"
           "purpose: when a face reference stops resolving, the first question\n"
           "is what the file actually says.")
      .def("load", &loadOrRaise, py::arg("path"),
           "Replace this document's contents with a file's. Any failure --\n"
           "unreadable, malformed, truncated, or written by a newer build --\n"
           "raises and leaves the document exactly as it was.");

  // --- sketching ---------------------------------------------------------
  using namespace fc::sketch;

  py::enum_<ConstraintType>(m, "Constraint")
      .value("Coincident", ConstraintType::Coincident)
      .value("PointOnObject", ConstraintType::PointOnObject)
      .value("Horizontal", ConstraintType::Horizontal)
      .value("Vertical", ConstraintType::Vertical)
      .value("Parallel", ConstraintType::Parallel)
      .value("Perpendicular", ConstraintType::Perpendicular)
      .value("Tangent", ConstraintType::Tangent)
      .value("Equal", ConstraintType::Equal)
      .value("Distance", ConstraintType::Distance)
      .value("DistanceX", ConstraintType::DistanceX)
      .value("DistanceY", ConstraintType::DistanceY)
      .value("Radius", ConstraintType::Radius)
      .value("Diameter", ConstraintType::Diameter)
      .value("Angle", ConstraintType::Angle)
      .value("CoordinateX", ConstraintType::CoordinateX)
      .value("CoordinateY", ConstraintType::CoordinateY);

  py::enum_<SolveStatus>(m, "SolveStatus")
      .value("Ok", SolveStatus::Ok).value("Failed", SolveStatus::Failed)
      .value("Redundant", SolveStatus::Redundant)
      .value("Conflicting", SolveStatus::Conflicting);

  py::enum_<Alignment>(m, "Alignment")
      .value("Unset", Alignment::Unset)
      .value("Aligned", Alignment::Aligned)
      .value("AntiAligned", Alignment::AntiAligned);

  py::class_<Diagnosis>(m, "Diagnosis")
      .def_readonly("dof", &Diagnosis::dof)
      .def_readonly("expression_error", &Diagnosis::expressionError)
      .def_readonly("status", &Diagnosis::status)
      .def_readonly("conflicting", &Diagnosis::conflicting)
      .def_readonly("redundant", &Diagnosis::redundant)
      .def_property_readonly("fully_constrained", &Diagnosis::fullyConstrained)
      .def("__repr__", [](const Diagnosis& d){
        return "<Diagnosis dof=" + std::to_string(d.dof) + ">";
      });

  py::class_<fc::sketch::Constraint>(m, "SketchConstraint")
      .def_readonly("id", &fc::sketch::Constraint::id)
      .def_readonly("name", &fc::sketch::Constraint::name)
      .def_readonly("value", &fc::sketch::Constraint::value)
      .def_readonly("driving", &fc::sketch::Constraint::driving)
      .def_readonly("alignment", &fc::sketch::Constraint::alignment,
                    "Which solution branch the user drew. Never changed by solving.");

  py::class_<Sketch>(m, "Sketch",
      "2D geometry with constraints, solved by planegcs.\n\n"
      "Entities and dimensions are named at creation (Line3, d1) so they can\n"
      "be referenced immediately. Constraints that admit more than one\n"
      "solution branch record which branch was drawn, and the solver never\n"
      "changes it -- that is why dragging does not flip the sketch.")
      .def(py::init<>())
      .def("add_point",  &Sketch::addPoint,  py::arg("x"), py::arg("y"))
      .def("add_line",   &Sketch::addLine,   py::arg("x1"), py::arg("y1"), py::arg("x2"), py::arg("y2"))
      .def("add_circle", &Sketch::addCircle, py::arg("cx"), py::arg("cy"), py::arg("r"))
      .def("add_arc",    &Sketch::addArc,    py::arg("cx"), py::arg("cy"), py::arg("r"),
                                             py::arg("a0"), py::arg("a1"))
      .def("constrain", &Sketch::constrain,
           py::arg("type"), py::arg("entities"),
           py::arg("parts") = std::vector<int>{}, py::arg("value") = 0.0,
           py::arg("driving") = true)
      .def("set_value", &Sketch::setValue, py::arg("constraint"), py::arg("value"))
      .def("set_expression", &Sketch::setExpression,
           py::arg("constraint"), py::arg("expression"),
           "Bind a dimension to an expression over other dimensions' names\n"
           "(\"d4\", \"d4/2\", \"(d1 + d2) * 0.5\"). Re-evaluated in dependency\n"
           "order on every solve, so it tracks what it references. An empty\n"
           "string unbinds. Cycles are refused by name.")
      .def("expression", &Sketch::expressionOf, py::arg("constraint"))
      .def("set_construction", &Sketch::setConstruction,
           py::arg("entity"), py::arg("on"),
           "Construction geometry solves but never forms a profile.")
      .def("set_driving", &Sketch::setDriving, py::arg("constraint"), py::arg("driving"))
      .def("flip", &Sketch::flipAlignment, py::arg("constraint"),
           "Flip which solution branch this constraint means.")
      .def("remove", &Sketch::removeConstraint, py::arg("constraint"))
      .def("solve", &Sketch::solve)
      .def("constraint", &Sketch::constraint, py::arg("id"),
           py::return_value_policy::reference_internal)
      .def_property_readonly("constraints", &Sketch::constraints)
      .def("line_of", [](const Sketch& s, EntityId id){
             double a,b,c,d;
             if (!s.lineOf(id,a,b,c,d)) throw py::value_error("not a line");
             return py::make_tuple(a,b,c,d);
           }, py::arg("entity"))
      .def("point_at", [](const Sketch& s, EntityId id, int part){
             double x,y;
             if (!s.pointAt(id,part,x,y)) throw py::value_error("no such point");
             return py::make_tuple(x,y);
           }, py::arg("entity"), py::arg("part") = 0)
      .def("begin_drag", &Sketch::beginDrag, py::arg("entity"), py::arg("part"))
      .def("drag_to", &Sketch::dragTo, py::arg("x"), py::arg("y"),
           "Sub-stepped and orientation-guarded. Returns False when the drag\n"
           "hits a limit; the geometry holds its last good pose rather than\n"
           "flipping.")
      .def("end_drag", &Sketch::endDrag);

  py::class_<Profile>(m, "Profile")
      .def_property_readonly("ok", &Profile::ok)
      .def_readonly("edge_owners", &Profile::edgeOwners);

  m.def("profiles_of", [](const Sketch& s){ return profilesOf(s); }, py::arg("sketch"),
        "Closed profiles recovered from a solved sketch.");
  m.def("pad", [](FeatureId id, const Profile& p, double h){ return pad(id,p,h); },
        py::arg("feature_id"), py::arg("profile"), py::arg("height"),
        "Extrude a profile. Walls are named after the sketch entity that swept\n"
        "them, so references survive re-dimensioning of the sketch.");

  // --- files -------------------------------------------------------------
  m.attr("FILE_VERSION") = kFileVersion;
  m.def("save", &saveOrRaise, py::arg("document"), py::arg("path"));
  m.def("load", [](const std::string& path){
          Document d;
          loadOrRaise(d, path);
          return d;
        }, py::arg("path"),
        "Read a document from a file. Raises rather than returning something\n"
        "half-built; a file from a newer version is refused, not guessed at.");

  // --- interop -----------------------------------------------------------
  py::class_<ImportReport>(m, "ImportReport")
      .def_readonly("ok", &ImportReport::ok)
      .def_readonly("error", &ImportReport::error)
      .def_readonly("solids", &ImportReport::solids)
      .def_readonly("healed", &ImportReport::healed)
      .def_readonly("unified", &ImportReport::unified)
      .def_readonly("still_invalid", &ImportReport::stillInvalid);

  m.def("import_file", [](const std::string& path, FeatureId id){
          std::vector<Body> out;
          ImportReport r = importFile(path, id, out);
          return py::make_tuple(r, out);
        }, py::arg("path"), py::arg("feature_id") = 1000,
        "Import STEP/IGES/BREP. Always heals: ShapeFix then UnifySameDomain,\n"
        "because unhealed imports are not reliably push-pullable.");
  m.def("export_step", &exportSTEP, py::arg("path"), py::arg("body"));
  m.def("export_stl",  &exportSTL,  py::arg("path"), py::arg("body"),
        py::arg("deflection") = 0.1);
}
