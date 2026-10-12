// STEP / IGES / STL import and export.
//
// Import ALWAYS heals. E1 measured why: on OCCT's own legacy demo corpus
// (1990s appliance models and IGES fixtures) local face offset succeeded on
// only ~45% of planar faces, while on clean geometry it succeeded on 100%.
// The difference was input quality, not the kernel. Imported geometry that
// is not healed cannot be push-pulled, so healing is part of import, not an
// optional repair command the user has to know to run.
//
// Imported bodies get generative names too, assigned per solid at import
// time. They are stable for as long as the import is not re-run, which is
// exactly the guarantee an imported body can honestly offer -- there is no
// feature graph behind it to regenerate from.

#pragma once

#include "Identity.hpp"
#include <string>
#include <vector>

namespace fc {

struct ImportReport {
  bool        ok = false;
  std::string error;
  int         solids = 0;
  int         surfaces = 0;      // bodies that are skins: shells and faces not part of a solid
  int         healed = 0;        // solids that needed repair
  int         stillInvalid = 0;  // solids healing could not fix
  int         unified = 0;       // solids with coplanar splits merged away
};

// Reads a file and returns one Body per solid, each named and healed.
ImportReport importFile(const std::string& path, FeatureId id,
                        std::vector<Body>& out);

// Reads and heals a file into one compound, for an Import feature to keep.
ImportReport readHealed(const std::string& path, TopoDS_Shape& out);
// Names the solids of an imported compound, as importFile does, and joins
// them into one body (several solids stay several bodies).
Body nameImported(FeatureId id, const TopoDS_Shape& compound);
// BREP text, so a shape can live inside the design file.
std::string shapeToText(const TopoDS_Shape& s);
bool        shapeFromText(const std::string& text, TopoDS_Shape& out);

bool exportSTEP(const std::string& path, const Body& b);
bool exportIGES(const std::string& path, const Body& b);
bool exportBREP(const std::string& path, const Body& b);
bool exportOBJ (const std::string& path, const Body& b, double deflection = 0.05);
// 3MF: the zip container and one mesh object per solid, in mm.
bool export3MF (const std::string& path, const Body& b, double deflection = 0.05);
bool exportSTL (const std::string& path, const Body& b, double deflection = 0.1);

}  // namespace fc
