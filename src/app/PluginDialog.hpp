#pragma once
#include "Plugins.hpp"

#include <QJsonObject>

#include <functional>

class QWidget;

// The values a plugin asks for, as a form built from its manifest. `values`
// comes in holding the starting values and leaves holding the chosen ones.
// False is Cancel.
bool askPluginValues(QWidget* parent, const plugins::Plugin& p, QJsonObject& values);

// Set by the self-test, so a plugin can be run without a modal dialog in the
// way. Gets the plugin and the values to fill in; false is Cancel.
extern std::function<bool(const plugins::Plugin&, QJsonObject&)> gPluginDialogOverride;
