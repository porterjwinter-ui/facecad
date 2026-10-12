#pragma once
#include "SketchSession.hpp"

#include <functional>

class QWidget;

// The Text dialog: what to write and how. The preview is the sketch itself:
// every change is applied as you make it, and Cancel puts the text back.
bool askText(QWidget* parent, TextSpec& spec, const std::function<void(const TextSpec&)>& preview);

// Set by the self-test, so the Text tool can be driven without a modal
// dialog in the way. Gets the spec to fill in; false is Cancel.
extern std::function<bool(TextSpec&)> gTextDialogOverride;
