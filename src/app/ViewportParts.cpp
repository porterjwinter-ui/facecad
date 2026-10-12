// The canvas's half of parts and fits: showing each body where its part
// stands, and taking what the cursor finds there back to the model.
//
// These are Viewport's members declared under "parts where the fits put
// them" in Viewport.hpp. The design's body is always as modelled; the fits
// place the parts on top of it (Document::bodyPlacement). The canvas still
// draws and picks from ONE object: a body that is moved goes into that
// object's shape with a location, which costs nothing (the triangles are the
// body's own) and leaves every other body exactly as it was drawn before.
// A face found under the cursor on a moved body is that body's face with the
// location on it; with the location taken off again it is the face of the
// model, which is what is named, selected and handed to commands.
#include "Viewport.hpp"

#include "Refs.hpp"
#include "SketchSession.hpp"

#include <BRep_Builder.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>

#include <cmath>

bool Viewport::placing() const {
  if (!myDoc.assembled()) return false;
  if (myPlanePick || (mySketch && mySketch->active())) return false;
  return !myBase || myBasePlaced;
}

// The bodies on show that the fits have moved, as the design stands now.
std::vector<Viewport::Moved> Viewport::movesNow() const {
  std::vector<Moved> out;
  if (!placing() || myDoc.placements(true).empty()) return out;
  for (const auto& [id, shape] : shownParts()) {
    const gp_Trsf at = myDoc.bodyPlacement(id, true);
    if (at.Form() == gp_Identity) continue;
    Moved m;
    m.body = id;
    m.trsf = at;
    m.by = TopLoc_Location(at);
    out.push_back(m);
  }
  return out;
}

void Viewport::showPlacements() {
  if (fc::Document::building()) return;
  const std::vector<Moved> now = movesNow();
  bool same = now.size() == myMoves.size();
  for (std::size_t i = 0; same && i < now.size(); ++i) {
    same = now[i].body == myMoves[i].body;
    for (int r = 1; same && r <= 3; ++r)
      for (int c = 1; same && c <= 4; ++c)
        same = std::abs(now[i].trsf.Value(r, c) - myMoves[i].trsf.Value(r, c)) < 1e-12;
  }
  if (same) return;
  rebuildFromDocument();
  myView->Invalidate();
  update();
}

gp_Trsf Viewport::shownPlacement(fc::FeatureId body) const {
  for (const Moved& m : myMoves)
    if (m.body == body) return m.trsf;
  return gp_Trsf();
}

gp_Trsf Viewport::shownPlacement(const fc::ElementKey& k) const {
  if (myMoves.empty()) return gp_Trsf();
  if (refs::isBody(k)) return shownPlacement(k.feature);
  fc::ElementKey body;
  return bodyOf(k, body) ? shownPlacement(body.feature) : gp_Trsf();
}

TopoDS_Shape Viewport::asShown(const TopoDS_Shape& modelled) const {
  if (myMoves.empty() || modelled.IsNull()) return modelled;
  auto by = [&](fc::FeatureId body) -> const TopLoc_Location* {
    for (const Moved& m : myMoves)
      if (m.body == body) return &m.by;
    return nullptr;
  };
  const auto& parts = shownParts();
  const TopAbs_ShapeEnum type = modelled.ShapeType();
  if (type == TopAbs_FACE || type == TopAbs_EDGE || type == TopAbs_VERTEX) {
    fc::FeatureId id = 0;
    if (myBodyOfCell.Find(modelled, id))
      if (const TopLoc_Location* l = by(id)) return modelled.Moved(*l);
    return modelled;
  }
  for (const auto& [id, shape] : parts)
    if (shape.IsSame(modelled)) {
      const TopLoc_Location* l = by(id);
      return l ? modelled.Moved(*l) : modelled;
    }
  if (type == TopAbs_COMPOUND) {
    // Whatever it holds, each where it is shown.
    BRep_Builder bb;
    TopoDS_Compound all;
    bb.MakeCompound(all);
    for (TopoDS_Iterator it(modelled); it.More(); it.Next()) bb.Add(all, asShown(it.Value()));
    return all;
  }
  return modelled;
}

TopoDS_Shape Viewport::asModelled(const TopoDS_Shape& shownCell) const {
  if (myMoves.empty() || shownCell.IsNull()) return shownCell;
  int at = 0;
  if (!myShownCell.Find(shownCell, at) || at < 0 || at >= int(myMoves.size())) return shownCell;
  // The location put on it is taken off again: what is left is the cell of
  // the model itself, location and all.
  return shownCell.Moved(myMoves[std::size_t(at)].by.Inverted());
}
