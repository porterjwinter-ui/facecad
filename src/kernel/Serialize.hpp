// The file format: a document on disk, and back again.
//
// Plain-text JSON, hand-rolled. Both halves of that are decisions rather
// than defaults.
//
// Plain text, because when a face reference stops resolving the first
// question is "what does the file actually SAY", and a binary blob cannot
// answer it. The identity strings have to be greppable and the parameters
// have to be diffable, or a CAD file is something you can only open with
// the program that wrote it -- which is the same as not being able to
// inspect it at all.
//
// Hand-rolled, because a few hundred lines of very ordinary parsing is
// cheaper than a dependency. This tree vendors exactly one third-party
// library, planegcs, and that is for numerical methods nobody should
// rewrite. A JSON reader is not that.
//
// What the format is FOR, beyond persistence: `alignment` and `halfSpace`.
// They record which solution branch the user drew, and they are re-derivable
// from the geometry only until the first time someone flips one. Writing
// them at version 1 is what makes "a saved sketch never flips" true;
// introducing them at version 2 would mean migrating every file made before
// then.
//
// ElementKey goes to disk as its five structured fields. ElementKey::str()
// exists and is one call away, and it is deliberately NOT the wire format --
// re-parsing an encoded name at load is the mechanism behind FreeCAD's
// runtime rfind(";:H"), and a format that needs a parser to recover a field
// is a format that will one day recover the wrong one.

#pragma once

#include "Document.hpp"

#include <string>

namespace fc {

// Bumped only when the meaning of something already on disk changes. A file
// claiming a higher version is refused rather than read optimistically: a
// field this build does not know about is a field it would silently drop on
// the next save.
inline constexpr int kFileVersion = 1;

struct IoResult {
  bool        ok = false;
  std::string error;
  int         version = 0;   // what the file claimed, once we got that far
  explicit operator bool() const { return ok; }
};

// Writes via a sibling temp file and a rename, so a failed save never
// replaces a good file with a truncated one.
IoResult saveDocument(const Document& d, const std::string& path);

// What a save would write: two designs with the same text are the same
// design. Empty, with the reason in `error`, if it cannot be written.
std::string documentText(const Document& d, std::string* error = nullptr);

// Rebuilds `into` through the ordinary authoring API and recomputes it. On
// any failure -- unreadable, malformed, truncated, too new, or a document
// that does not rebuild -- `into` is left exactly as it was. There is no
// half-loaded state.
IoResult loadDocument(const std::string& path, Document& into);

}  // namespace fc
