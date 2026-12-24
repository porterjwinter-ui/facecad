// The connections that are an address and a key.
#pragma once

#include "Agent.hpp"

namespace ai {

Agent* makeApiAgent(const Connection& c, Tools& tools, const QString& folder, QObject* parent);
void   apiModels(const Connection& c, QObject* context, std::function<void(QStringList models, QString why)> done);

}  // namespace ai
