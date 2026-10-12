#include "CommandRegistry.hpp"

#include <algorithm>

namespace cmd {

// ------------------------------------------------------------------- Args

Args::Slot& Args::slot(const QString& id) {
  for (auto& s : mySlots) if (s.first == id) return s.second;
  mySlots.emplace_back(id, Slot{});
  return mySlots.back().second;
}

const Args::Slot* Args::find(const QString& id) const {
  for (const auto& s : mySlots) if (s.first == id) return &s.second;
  return nullptr;
}

double Args::number(const QString& id, double dflt) const {
  const Slot* s = find(id);
  return s ? s->number : dflt;
}
int Args::count(const QString& id, int dflt) const {
  const Slot* s = find(id);
  return s ? int(s->number + 0.5) : dflt;
}
bool Args::flag(const QString& id, bool dflt) const {
  const Slot* s = find(id);
  return s ? s->flag : dflt;
}
QString Args::text(const QString& id) const {
  const Slot* s = find(id);
  return s ? s->text : QString();
}
int Args::choice(const QString& id) const {
  const Slot* s = find(id);
  return s ? s->choice : 0;
}
const std::vector<fc::ElementKey>& Args::picks(const QString& id) const {
  static const std::vector<fc::ElementKey> kEmpty;
  const Slot* s = find(id);
  return s ? s->picks : kEmpty;
}
fc::ElementKey Args::pick(const QString& id) const {
  const auto& p = picks(id);
  return p.empty() ? fc::ElementKey() : p.front();
}
bool Args::hasPick(const QString& id) const { return !picks(id).empty(); }

void Args::setNumber(const QString& id, double v) { slot(id).number = v; }
void Args::setFlag(const QString& id, bool v)     { slot(id).flag = v; }
void Args::setText(const QString& id, const QString& v) { slot(id).text = v; }
void Args::setChoice(const QString& id, int v)    { slot(id).choice = v; }
void Args::setPicks(const QString& id, std::vector<fc::ElementKey> v) {
  slot(id).picks = std::move(v);
}

// --------------------------------------------------------------- Registry

Registry& Registry::instance() {
  static Registry r;
  return r;
}

void Registry::add(Def d) {
  // An id collision would silently shadow a command, so it replaces rather
  // than duplicating -- and a duplicate registration is a programming error a
  // test can see, not a runtime surprise.
  for (auto& e : myDefs)
    if (e.id == d.id) { e = std::move(d); return; }
  myDefs.push_back(std::move(d));
}

const Def* Registry::find(const QString& id) const {
  for (const auto& d : myDefs) if (d.id == id) return &d;
  return nullptr;
}

const Def* Registry::findByName(const QString& tab, const QString& name) const {
  for (const auto& d : myDefs)
    if (d.where.tab == tab && d.name == name) return &d;
  return nullptr;
}

QStringList Registry::tabs() const {
  QStringList out;
  for (const auto& d : myDefs)
    if (!out.contains(d.where.tab)) out << d.where.tab;
  return out;
}

QStringList Registry::panels(const QString& tab) const {
  QStringList out;
  for (const auto& d : myDefs)
    if (d.where.tab == tab && !out.contains(d.where.panel)) out << d.where.panel;
  return out;
}

std::vector<const Def*> Registry::in(const QString& tab, const QString& panel) const {
  std::vector<const Def*> out;
  for (const auto& d : myDefs)
    if (d.where.tab == tab && d.where.panel == panel) out.push_back(&d);
  return out;
}

int Registry::implemented() const {
  return int(std::count_if(myDefs.begin(), myDefs.end(),
                           [](const Def& d) { return d.implemented(); }));
}

QStringList Registry::unimplemented() const {
  QStringList out;
  for (const auto& d : myDefs)
    if (!d.implemented()) out << (d.where.tab + "/" + d.where.panel + "/" + d.name);
  return out;
}

void registerAll() {
  static bool done = false;
  if (done) return;
  done = true;
  registerSolidCommands();
  registerModifyCommands();
  registerConstructCommands();
  registerInspectCommands();
  registerSurfaceCommands();
  registerFormCommands();
  registerMeshCommands();
  registerPartsCommands();
}

}  // namespace cmd
