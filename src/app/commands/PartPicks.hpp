// What the Part and Fit commands share with the card they run in.
#pragma once

#include "../CommandRegistry.hpp"

#include <gp_Pnt.hxx>

namespace cmd::parts {

// A reference of a fit is a PLACE on what was picked -- the middle of a face,
// an end or the middle of an axis or an edge -- and which of them is said by
// where it was clicked (parts::frameAt). A pick is only a key, so the card
// notes where on the model each click landed, for as long as it is open.
void notePick(const fc::ElementKey& k, const gp_Pnt& onModel);
void forgetPicks();

// A command that changes where parts stand and nothing of the model: it is
// previewed by the parts themselves, where they would stand, not by a ghost.
inline bool placesParts(const Def* d) { return d && d->where.panel == "PARTS"; }

}  // namespace cmd::parts
