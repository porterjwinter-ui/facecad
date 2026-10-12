// carry() is a template because OCCT's algorithms share no base class that
// exposes Modified()/IsDeleted().
#pragma once
#include "Identity.hpp"
#include <TopExp.hxx>
#include <vector>
#include <algorithm>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>

namespace fc {

template <class Algo>
void FeatureBuilder::carry(const Body& prev, Algo& algo, const TopoDS_Shape& result) {
  myBody.myShape = result;

  TopTools_IndexedMapOfShape resultFaces;
  TopExp::MapShapes(result, TopAbs_FACE, resultFaces);
  auto inResult = [&](const TopoDS_Shape& s) {
    for (int i = 1; i <= resultFaces.Extent(); ++i)
      if (resultFaces(i).IsSame(s)) return true;
    return false;
  };

  // The pieces of faces that were cut in several are named after the rest,
  // because they are told apart by the faces beside them.
  struct Split { ElementKey key; TopTools_ListOfShape pieces; };
  std::vector<Split> splits;

  for (const auto& kv : prev.myByShape) {
    if (kv.second.kind != Kind::Face) continue;      // edges/vertices re-derive
    const TopoDS_Shape& oldFace = kv.first;
    const ElementKey&   key     = kv.second;

    bool deleted = false;
    try { deleted = (algo.IsDeleted(oldFace) == Standard_True); } catch (...) {}
    if (deleted) continue;

    TopTools_ListOfShape mod;
    try {
      const TopTools_ListOfShape& m = algo.Modified(oldFace);
      for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next()) mod.Append(it.Value());
    } catch (...) {}

    if (mod.IsEmpty()) {
      // Untouched by the algorithm: it survives verbatim if it is present.
      if (inResult(oldFace)) bind(key, oldFace);
      continue;
    }
    if (mod.Extent() == 1) {
      bind(key, mod.First());                        // 1 -> 1, identity carries
      continue;
    }
    splits.push_back({key, mod});
  }

  // 1 -> N split. Each piece keeps the parent key but gains a discriminator
  // so the pieces stay distinguishable. Ordering is NOT used -- kernel
  // iteration order is exactly what the persistent-naming literature
  // disqualifies. Nor, where it can be helped, is where the piece IS: named
  // by its position, the left half of a top face became a different face
  // every time the part's height was edited, and whatever stood on it was
  // lost or -- worse -- moved to the other half. A piece is told apart by
  // the named faces it touches (the left half touches the left side), which
  // no change of size alters. Only pieces that touch the same faces fall
  // back on their geometry.
  if (!splits.empty()) {
    TopTools_IndexedDataMapOfShapeListOfShape facesOf;
    TopExp::MapShapesAndAncestors(result, TopAbs_EDGE, TopAbs_FACE, facesOf);
    TopTools_IndexedMapOfShape pieceFaces;
    for (const auto& sp : splits)
      for (TopTools_ListOfShape::Iterator it(sp.pieces); it.More(); it.Next()) pieceFaces.Add(it.Value());
    auto besides = [&](const TopoDS_Shape& piece) {
      std::vector<std::uint64_t> h;
      for (TopExp_Explorer e(piece, TopAbs_EDGE); e.More(); e.Next()) {
        const int at = facesOf.FindIndex(e.Current());
        if (!at) continue;
        for (TopTools_ListOfShape::Iterator it(facesOf(at)); it.More(); it.Next()) {
          if (it.Value().IsSame(piece) || pieceFaces.Contains(it.Value())) continue;
          ElementKey nk;
          if (myBody.keyOf(it.Value(), nk)) h.push_back(nk.hash());
        }
      }
      std::sort(h.begin(), h.end());
      h.erase(std::unique(h.begin(), h.end()), h.end());
      std::uint64_t sig = 0x4E454947ull;
      for (auto x : h) sig = hashCombine(sig, x);
      return sig;
    };
    for (const auto& sp : splits) {
      // In the order of where they are, so that what follows does not hang
      // on the order the algorithm listed them in.
      std::vector<TopoDS_Shape> pieces;
      for (TopTools_ListOfShape::Iterator it(sp.pieces); it.More(); it.Next())
        if (inResult(it.Value())) pieces.push_back(it.Value());
      sortByPlace(pieces);
      std::vector<std::pair<TopoDS_Shape, std::uint64_t>> named;
      for (const auto& p : pieces) named.push_back({p, besides(p)});
      std::vector<std::uint64_t> given;
      for (std::size_t i = 0; i < named.size(); ++i) {
        // Pieces that touch the same faces are counted off in the order of
        // where they are. (They were told apart by what each looks like --
        // where it is and how big -- which a face the kernel does not place
        // to the last digit can change between one rebuild and the next.)
        bool tie = false;
        std::uint64_t nth = 0;
        for (std::size_t j = 0; j < named.size(); ++j) {
          if (j == i || named[j].second != named[i].second) continue;
          tie = true;
          if (j < i) ++nth;
        }
        ElementKey k = sp.key;
        k.prov   = Provenance::Modified;
        k.parent = sp.key.hash();
        k.seed   = hashCombine(sp.key.hash(), tie ? hashCombine(named[i].second, hashCombine(0x4E5448ull, nth))
                                                 : named[i].second);
        // Two pieces alike even in that -- two patches of one flat face
        // between the same neighbours -- had one name between them, and
        // the one listed last kept it. Each its own, in the order of place.
        for (std::uint64_t again = 1; std::find(given.begin(), given.end(), k.seed) != given.end(); ++again) k.seed = hashCombine(k.seed, again);
        given.push_back(k.seed);
        bind(k, named[i].first);
      }
    }
  }
}

}  // namespace fc
