// A design on disk is a folder: Guitar.facecad, with Guitar.fcad (the model)
// in it, AGENTS.md (what an AI should know about it), conversation.json (what has
// been said) and whatever else belongs with it. A lone .fcad still opens, and is
// put in a folder of its own when it is saved.
#pragma once

#include <QString>

namespace project {

bool    isOne(const QString& folder);                 // by its name
QString designIn(const QString& folder);              // the .fcad in it, or nothing
QString folderFor(const QString& design);             // the folder it is in, or would be put in
QString pathFor(const QString& chosen);               // where a design saved as `chosen` goes
// Make the folder, and AGENTS.md in it if there is none.
bool    prepare(const QString& folder);
QString notes(const QString& folder);                 // what AGENTS.md says
// Everything in `from` but designs, into `to`, over what is there: moved, or copied.
bool    bring(const QString& from, const QString& to, bool copy);

}  // namespace project
