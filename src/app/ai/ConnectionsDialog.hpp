// Setting up what the AI column can talk to: a list, and a page for each.
#pragma once

#include "Agent.hpp"

class QWidget;

namespace ai {

// Returns the id of the one to use from here on: the one last saved, or
// `current` when none was.
QString editConnections(QWidget* parent, Tools& tools, McpServer& mcp, const QString& current);

}  // namespace ai
