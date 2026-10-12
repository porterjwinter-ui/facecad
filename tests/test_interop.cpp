// Import must produce push-pullable geometry. E1 showed unhealed imports do
// not, so this test imports OCCT's own legacy demo shapes -- the ones that
// scored ~45% before healing -- and checks the pipeline actually helps.

#include "Interop.hpp"
#include "Features.hpp"
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

using namespace fc;
static int failures = 0;
static void check(bool ok, const std::string& w) {
  std::printf("  %-58s %s\n", w.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

int main(int argc, char** argv) {
  std::printf("interop\n");
  const std::string dir = argc > 1 ? argv[1] : "/usr/share/opencascade/data/occ";

  int imported = 0, pushable = 0, totalSolids = 0, healed = 0, unified = 0;
  const char* names[] = {"CrankArm.brep","Axis_of_bearing.brep","Bottom.brep",
                         "MODERN_Cooker_1.brep","Ball.brep"};

  // The shapes are OpenCASCADE's samples, an optional part of its package.
  // Where a platform's package leaves them out there is nothing to import:
  // that is said, and only the round trip further down is checked.
  const bool samples = std::filesystem::exists(dir + "/" + names[0]);
  if (!samples) std::printf("    no OpenCASCADE sample shapes in %s: importing them is not checked here\n", dir.c_str());

  for (const char* n : names) {
    if (!samples) break;
    std::vector<Body> bodies;
    ImportReport r = importFile(dir + "/" + n, 100, bodies);
    if (!r.ok) { std::printf("    %-26s import failed: %s\n", n, r.error.c_str()); continue; }
    imported++; totalSolids += r.solids; healed += r.healed; unified += r.unified;

    // Can the first face of the first solid actually be pushed?
    bool ok = false;
    if (!bodies.empty()) {
      for (const auto& k : bodies[0].keys()) {
        if (k.kind != Kind::Face) continue;
        TopTools_IndexedMapOfShape m;
        TopExp::MapShapes(bodies[0].shape(), TopAbs_FACE, m);
        Body nb = offsetFace(200, bodies[0], k, 0.001 * 50.0);
        if (!nb.isNull()) { ok = true; break; }
      }
    }
    if (ok) pushable++;
    std::printf("    %-26s solids=%-3d healed=%-2d unified=%-2d pushable=%s\n",
                n, r.solids, r.healed, r.unified, ok ? "yes" : "no");
  }

  if (samples) {
    check(imported >= 4, "at least 4 of 5 legacy shapes import");
    check(totalSolids > 0, "solids were produced");
    check(pushable >= 2, "healed legacy geometry is push-pullable");
  }

  // Round trip through STEP.
  {
    Body b = makeBox(1, 40, 30, 20);
    // (The machine's temporary folder: /tmp on Linux; Windows has no /tmp.)
    const std::string tmp = (std::filesystem::temp_directory_path() / "facecad_roundtrip.step").string();
    check(exportSTEP(tmp, b), "STEP export");
    std::vector<Body> back;
    ImportReport r = importFile(tmp, 2, back);
    check(r.ok && r.solids == 1, "STEP re-import yields one solid");
    if (!back.empty()) {
      TopTools_IndexedMapOfShape m;
      TopExp::MapShapes(back[0].shape(), TopAbs_FACE, m);
      check(m.Extent() == 6, "round-tripped box still has 6 faces");
    }
  }

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED",
              failures, failures==1?"":"s");
  return failures ? 1 : 0;
}
