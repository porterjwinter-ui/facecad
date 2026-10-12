#include "Standards.hpp"

#include "Preferences.hpp"

#include <QDateTime>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <map>

namespace standards {

namespace {

struct Cache {
  QString   file;
  QDateTime stamp;
  std::map<QString, std::vector<Size>> groups;
  QStringList order;
  QString   problem;
};
Cache& cache() { static Cache c; return c; }

// The starting set: metric clearance holes (normal fit), tap drills, common
// inch holes, and the radii and bevels people reach for.
const char* const kDefaults = R"({
  "hole": [
    {"name": "M2", "mm": 2.4}, {"name": "M2.5", "mm": 2.9}, {"name": "M3", "mm": 3.4},
    {"name": "M4", "mm": 4.5}, {"name": "M5", "mm": 5.5}, {"name": "M6", "mm": 6.6},
    {"name": "M8", "mm": 9}, {"name": "M10", "mm": 11}, {"name": "M12", "mm": 13.5},
    {"name": "1/4 in", "mm": 6.75}, {"name": "5/16 in", "mm": 8.33}, {"name": "3/8 in", "mm": 9.92}
  ],
  "tap": [
    {"name": "M2", "mm": 1.6}, {"name": "M2.5", "mm": 2.05}, {"name": "M3", "mm": 2.5},
    {"name": "M4", "mm": 3.3}, {"name": "M5", "mm": 4.2}, {"name": "M6", "mm": 5},
    {"name": "M8", "mm": 6.8}, {"name": "M10", "mm": 8.5}, {"name": "M12", "mm": 10.2}
  ],
  "round": [
    {"name": "0.5", "mm": 0.5}, {"name": "1", "mm": 1}, {"name": "1.5", "mm": 1.5}, {"name": "2", "mm": 2},
    {"name": "3", "mm": 3}, {"name": "5", "mm": 5}, {"name": "8", "mm": 8}, {"name": "10", "mm": 10}
  ],
  "bevel": [
    {"name": "0.5", "mm": 0.5}, {"name": "1", "mm": 1}, {"name": "2", "mm": 2}, {"name": "3", "mm": 3}
  ],
  "wall": [
    {"name": "0.8", "mm": 0.8}, {"name": "1.2", "mm": 1.2}, {"name": "1.6", "mm": 1.6},
    {"name": "2", "mm": 2}, {"name": "3", "mm": 3}
  ]
}
)";

void load() {
  Cache& c = cache();
  const QString file = path();
  const QDateTime stamp = QFileInfo(file).lastModified();
  if (file == c.file && stamp == c.stamp && stamp.isValid()) return;
  c.file = file;
  c.stamp = stamp;
  c.groups.clear();
  c.order.clear();
  c.problem.clear();
  QFile f(file);
  if (!f.open(QIODevice::ReadOnly)) { c.problem = "cannot open " + file; return; }
  QJsonParseError err;
  const QJsonDocument doc = QJsonDocument::fromJson(f.readAll(), &err);
  if (!doc.isObject()) {
    c.problem = err.error != QJsonParseError::NoError ? QString("%1, at character %2").arg(err.errorString()).arg(err.offset)
                                                      : QString("not a list of groups");
    return;
  }
  const QJsonObject all = doc.object();
  for (auto it = all.begin(); it != all.end(); ++it) {
    std::vector<Size> list;
    for (const QJsonValue& v : it.value().toArray()) {
      Size s;
      if (v.isDouble()) { s.mm = v.toDouble(); s.name = QString::number(s.mm); }
      else { s.name = v.toObject().value("name").toString(); s.mm = v.toObject().value("mm").toDouble(); }
      if (s.mm > 0) {
        if (s.name.isEmpty()) s.name = QString::number(s.mm);
        list.push_back(s);
      }
    }
    c.groups[it.key()] = list;
    c.order << it.key();
  }
}

}  // namespace

QString defaultPath() { return QFileInfo(Preferences::path()).absolutePath() + "/standard-sizes.json"; }

QString path() {
  const QString chosen = prefs().standardsFile;
  const QString file = !chosen.isEmpty() && QFileInfo::exists(chosen) ? chosen : defaultPath();
  if (!QFileInfo::exists(file)) writeDefaults(file);
  return file;
}

bool writeDefaults(const QString& to) {
  QFile f(to);
  if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate)) return false;
  f.write(kDefaults);
  return true;
}

std::vector<Size> sizes(const QString& group) {
  load();
  const auto it = cache().groups.find(group);
  return it == cache().groups.end() ? std::vector<Size>() : it->second;
}

QStringList groups() { load(); return cache().order; }

QString problem() { load(); return cache().problem; }

QString groupFor(const QString& label) {
  const QString l = label.toLower();
  if (l.contains("tap")) return "tap";
  if (l.contains("diameter")) return "hole";
  if (l.contains("radius")) return "round";
  if (l.contains("thickness") || l.contains("wall")) return "wall";
  if (l.contains("chamfer") || l.contains("bevel") || l == "distance 1" || l == "distance 2") return "bevel";
  return QString();
}

}  // namespace standards
