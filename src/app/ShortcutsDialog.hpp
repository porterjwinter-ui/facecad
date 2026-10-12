#pragma once
#include <vector>

class QAction;
class QWidget;

// Every command with its key. Double-click a key to change it; changes are
// kept in the preferences and apply at once.
void editShortcuts(QWidget* window, const std::vector<QAction*>& actions);
// Apply the saved shortcuts to these actions (at start-up).
void applySavedShortcuts(QWidget* window, const std::vector<QAction*>& actions);
