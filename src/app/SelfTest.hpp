// The end-to-end test: the whole workflow, driven the way a person drives it.
//
// Mouse events are delivered to the real canvas widget, commands go through
// the real panel, and every check is something a person would see: a volume,
// a count of selected faces, where a dimension's text is, whether a curve is
// drawn. A test that asks only whether a function returned true passes while
// the feature is visibly broken, which is how the previous shell shipped.
#pragma once

// Returns the number of failures.
int selfTest();
// Writes pictures of the main screens into `dir`. Returns 0 on success.
int selfShot(const char* dir);
