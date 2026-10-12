#pragma once
#include "Preferences.hpp"

#include <QString>

#include <functional>

class QWidget;

// The Preferences dialog. Edits `p` and the open design's unit in place;
// `apply` is called on every change so the window follows as you click.
// Returns false on Cancel, after which the caller restores what it had.
//
// Light or dark is the one thing that does not go through `apply`: its tick
// shows the mode that is on screen and calls `setDark` the moment it is
// clicked (MainWindow::setDarkMode, which also keeps `p` in step), so the
// whole app changes at once, the open dialog included.
bool editPreferences(QWidget* parent, Preferences& p, QString& designUnits,
                     const std::function<void(const Preferences&, const QString&)>& apply,
                     const std::function<void(bool)>& setDark = {});
