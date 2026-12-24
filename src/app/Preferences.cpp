#include "Preferences.hpp"

#include <QDir>
#include <QSettings>
#include <QStandardPaths>

Preferences& prefs() {
  static Preferences p;
  return p;
}

bool Preferences::backgroundBuildDefault() {
  return qEnvironmentVariableIntValue("FACECAD_BUILD_ALWAYS_THREADED") == 1;
}

QString Preferences::path() {
  const QString env = qEnvironmentVariable("FACECAD_PREFS");
  if (!env.isEmpty()) return env;
  const QString dir = QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation);
  QDir().mkpath(dir);
  return dir + "/facecad.ini";
}

void Preferences::load() {
  QSettings s(path(), QSettings::IniFormat);
  const Preferences d;
  defaultUnits    = s.value("general/units", d.defaultUnits).toString();
  autosaveMinutes = s.value("general/autosaveMinutes", d.autosaveMinutes).toInt();
  recentFiles     = s.value("general/recent").toStringList();
  recentMax       = std::clamp(s.value("general/recentMax", d.recentMax).toInt(), 1, 30);
  standardsFile   = s.value("general/standardSizes").toString();
  yUp             = s.value("design/yUp", d.yUp).toBool();
  gridSpacing     = std::max(0.0, s.value("sketch/gridSpacing", d.gridSpacing).toDouble());
  snapToGrid      = s.value("sketch/snapToGrid", d.snapToGrid).toBool();
  autoLookAt      = s.value("sketch/autoLookAt", d.autoLookAt).toBool();
  showConstraints = s.value("sketch/showConstraints", d.showConstraints).toBool();
  showDimensions  = s.value("sketch/showDimensions", d.showDimensions).toBool();
  showPoints      = s.value("sketch/showPoints", d.showPoints).toBool();
  showProfiles    = s.value("sketch/showProfiles", d.showProfiles).toBool();
  showSketchGrid  = s.value("sketch/showGrid", d.showSketchGrid).toBool();
  visualStyle     = std::clamp(s.value("graphics/style", d.visualStyle).toInt(), 0, int(VisibleEdges));
  perspective     = s.value("graphics/perspective", d.perspective).toBool();
  // (A new key: the ground grid used to be on unless switched off, and is
  // now off unless switched on. What was saved under the old one is not a
  // choice anyone made.)
  groundGrid      = s.value("graphics/groundGridOn", d.groundGrid).toBool();
  background      = std::clamp(s.value("graphics/background", d.background).toInt(), 0, 3);
  viewCube        = s.value("graphics/viewCube", d.viewCube).toBool();
  darkMode        = s.value("graphics/darkMode", d.darkMode).toBool();
  resultWhileSketching = s.value("view/resultWhileSketching", d.resultWhileSketching).toBool();
  laterStepsFaint = s.value("view/laterStepsFaint", d.laterStepsFaint).toBool();
  // (A new key: under the old one it was on unless switched off, and what
  // was saved there is not a choice anyone made.)
  backgroundBuild = s.value("build/backgroundOn", d.backgroundBuild).toBool();
  navPreset      = std::clamp(s.value("navigation/preset", d.navPreset).toInt(), 0, int(Blender));
  invertZoom      = s.value("navigation/invertZoom", d.invertZoom).toBool();
  zoomToCursor    = s.value("navigation/zoomToCursor", d.zoomToCursor).toBool();
  moveIncrement   = std::max(0.0, s.value("navigation/moveIncrement", d.moveIncrement).toDouble());
  angleIncrement  = std::clamp(s.value("navigation/angleIncrement", d.angleIncrement).toDouble(), 0.01, 90.0);
  shortcuts.clear();
  s.beginGroup("shortcuts");
  for (const QString& k : s.childKeys()) shortcuts[k] = s.value(k).toString();
  s.endGroup();
  barPins.clear();
  const int pages = s.beginReadArray("bar");
  for (int i = 0; i < pages; ++i) {
    s.setArrayIndex(i);
    barPins[s.value("page").toString()] = s.value("commands").toStringList();
  }
  s.endArray();
}

void Preferences::save() const {
  QSettings s(path(), QSettings::IniFormat);
  s.setValue("general/units", defaultUnits);
  s.setValue("general/autosaveMinutes", autosaveMinutes);
  s.setValue("general/recent", recentFiles);
  s.setValue("general/recentMax", recentMax);
  s.setValue("general/standardSizes", standardsFile);
  s.setValue("design/yUp", yUp);
  s.setValue("sketch/gridSpacing", gridSpacing);
  s.setValue("sketch/snapToGrid", snapToGrid);
  s.setValue("sketch/autoLookAt", autoLookAt);
  s.setValue("sketch/showConstraints", showConstraints);
  s.setValue("sketch/showDimensions", showDimensions);
  s.setValue("sketch/showPoints", showPoints);
  s.setValue("sketch/showProfiles", showProfiles);
  s.setValue("sketch/showGrid", showSketchGrid);
  s.setValue("graphics/style", visualStyle);
  s.setValue("graphics/perspective", perspective);
  s.setValue("graphics/groundGridOn", groundGrid);
  s.setValue("graphics/background", background);
  s.setValue("graphics/viewCube", viewCube);
  s.setValue("graphics/darkMode", darkMode);
  s.setValue("view/resultWhileSketching", resultWhileSketching);
  s.setValue("view/laterStepsFaint", laterStepsFaint);
  s.setValue("build/backgroundOn", backgroundBuild);
  s.setValue("navigation/preset", navPreset);
  s.setValue("navigation/moveIncrement", moveIncrement);
  s.setValue("navigation/angleIncrement", angleIncrement);
  s.setValue("navigation/invertZoom", invertZoom);
  s.setValue("navigation/zoomToCursor", zoomToCursor);
  s.remove("shortcuts");
  s.beginGroup("shortcuts");
  for (auto it = shortcuts.begin(); it != shortcuts.end(); ++it) s.setValue(it.key(), it.value());
  s.endGroup();
  s.remove("bar");
  s.beginWriteArray("bar");
  int at = 0;
  for (auto it = barPins.begin(); it != barPins.end(); ++it) {
    s.setArrayIndex(at++);
    s.setValue("page", it.key());
    s.setValue("commands", it.value());
  }
  s.endArray();
  s.sync();
}

void Preferences::addRecent(const QString& p) {
  recentFiles.removeAll(p);
  recentFiles.prepend(p);
  while (recentFiles.size() > recentMax) recentFiles.removeLast();
  save();
}
