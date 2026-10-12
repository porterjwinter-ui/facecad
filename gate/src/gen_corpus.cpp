// Generate a synthetic mechanical corpus with OCCT itself.
//
// This is the most decision-relevant corpus for the gate: if OCCT cannot
// push-pull faces on solids that OCCT built from the very feature
// operations this app will ship (pad, pocket, hole, fillet, boss), then
// push-pull does not work on the app's own output. Clean by construction,
// so a failure is the kernel's, not the input's.

#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepTools.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax2.hxx>
#include <cstdio>
#include <string>

static bool save(const TopoDS_Shape& s, const std::string& p) {
  if (s.IsNull()) return false;
  BRepCheck_Analyzer a(s);
  if (!a.IsValid()) { std::fprintf(stderr, "  %s: INVALID, skipped\n", p.c_str()); return false; }
  return BRepTools::Write(s, p.c_str()) == Standard_True;
}

static TopoDS_Shape filletAll(const TopoDS_Shape& s, double r) {
  try {
    BRepFilletAPI_MakeFillet f(s);
    for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next())
      f.Add(r, TopoDS::Edge(e.Current()));
    f.Build();
    if (f.IsDone()) return f.Shape();
  } catch (...) {}
  return s;
}

int main(int argc, char** argv) {
  std::string dir = argc > 1 ? argv[1] : ".";
  // Scale sweep: the same part at 5mm, 50mm and 500mm, because OCCT's
  // tolerances are absolute and scale is a known confound.
  const double scales[] = { 0.1, 1.0, 10.0 };
  const char*  sname[]  = { "s01", "s1", "s10" };

  for (int k = 0; k < 3; ++k) {
    const double S = scales[k];
    std::string tag = sname[k];

    // 1. plain block
    TopoDS_Shape block = BRepPrimAPI_MakeBox(40*S, 30*S, 20*S).Shape();
    save(block, dir + "/gen_block_" + tag + ".brep");

    // 2. block with a through hole  (pad + pocket)
    TopoDS_Shape hole;
    try {
      TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(
          gp_Ax2(gp_Pnt(20*S, 15*S, -5*S), gp_Dir(0,0,1)), 6*S, 30*S).Shape();
      hole = BRepAlgoAPI_Cut(block, cyl).Shape();
      save(hole, dir + "/gen_hole_" + tag + ".brep");
    } catch (...) {}

    // 3. block with a boss  (pad on a face)
    try {
      TopoDS_Shape boss = BRepPrimAPI_MakeCylinder(
          gp_Ax2(gp_Pnt(10*S, 8*S, 20*S), gp_Dir(0,0,1)), 5*S, 10*S).Shape();
      save(BRepAlgoAPI_Fuse(block, boss).Shape(), dir + "/gen_boss_" + tag + ".brep");
    } catch (...) {}

    // 4. filleted block -- the case every report flagged as hardest
    save(filletAll(block, 3*S), dir + "/gen_fillet_" + tag + ".brep");

    // 5. holed block, then filleted  (tangent faces around a through hole)
    if (!hole.IsNull()) save(filletAll(hole, 2*S), dir + "/gen_hole_fillet_" + tag + ".brep");

    // 6. pocketed block  (a blind rectangular pocket)
    try {
      TopoDS_Shape pk = BRepPrimAPI_MakeBox(
          gp_Pnt(8*S, 6*S, 12*S), 24*S, 18*S, 20*S).Shape();
      save(BRepAlgoAPI_Cut(block, pk).Shape(), dir + "/gen_pocket_" + tag + ".brep");
    } catch (...) {}

    // 7. L-bracket  (two pads fused -- a concave edge)
    try {
      TopoDS_Shape a = BRepPrimAPI_MakeBox(40*S, 30*S, 6*S).Shape();
      TopoDS_Shape b = BRepPrimAPI_MakeBox(6*S, 30*S, 30*S).Shape();
      save(BRepAlgoAPI_Fuse(a, b).Shape(), dir + "/gen_lbracket_" + tag + ".brep");
    } catch (...) {}
  }
  std::fprintf(stderr, "corpus generated in %s\n", dir.c_str());
  return 0;
}
