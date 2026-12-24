// Application preferences: how this person likes to work, kept between
// sessions. Per-design choices (units, named views, home) live in the
// Document instead, so they travel with the file.
#pragma once

#include <QMap>
#include <QString>
#include <QStringList>

struct Preferences {
  // --- general --------------------------------------------------------------
  QString     defaultUnits = "mm";     // for new designs
  int         autosaveMinutes = 5;     // 0: off
  QStringList recentFiles;
  int         recentMax = 10;
  // The JSON file of standard sizes (Standards.hpp); empty: the one beside
  // this file, made with a starting set.
  QString     standardsFile;

  // --- design ---------------------------------------------------------------
  bool        yUp = false;             // default modelling orientation

  // --- sketch ---------------------------------------------------------------
  double      gridSpacing = 0;         // mm; 0 is adaptive
  bool        snapToGrid = false;
  bool        autoLookAt = true;       // turn to face a new sketch
  bool        showConstraints = true;
  bool        showDimensions = true;
  bool        showPoints = true;
  bool        showProfiles = true;
  bool        showSketchGrid = true;

  // --- graphics ---------------------------------------------------------------
  enum Style { Shaded, ShadedEdges, ShadedHidden, Wireframe, WireframeHidden, VisibleEdges };
  int         visualStyle = ShadedEdges;
  bool        perspective = false;
  bool        groundGrid = false;      // the canvas is clean unless a grid is asked for
  int         background = 0;          // 0 the theme's, 1 light gradient, 2 white, 3 dark
  bool        viewCube = true;
  bool        darkMode = false;        // light or dark; changing it applies at once
  // Seeing the rest of the design from where the work is (Settings): the
  // finished part in a small card while a sketch is open, and what the later
  // steps come to as faint outlines while the timeline is rolled back.
  bool        resultWhileSketching = false;
  bool        laterStepsFaint = false;
  // A rebuild expected to be slow runs on a worker thread and the window
  // stays alive meanwhile (Build.hpp; Settings > Background Build). OFF
  // unless switched on: it froze a real session once and is not yet proven
  // (a run with FACECAD_BUILD_ALWAYS_THREADED=1, which is how it is tested,
  // starts with it on).
  static bool backgroundBuildDefault();
  bool        backgroundBuild = backgroundBuildDefault();

  // --- navigation ---------------------------------------------------------------
  enum Nav { Fusion, SolidWorks, Blender };
  int         navPreset = Fusion;
  bool        invertZoom = false;
  bool        zoomToCursor = true;
  // What an arrow or a rotation ring snaps to while dragged: a length (0
  // follows the zoom) and an angle in degrees.
  double      moveIncrement = 0;
  double      angleIncrement = 1;

  // Action name -> key sequence, for the shortcuts that were changed.
  QMap<QString, QString> shortcuts;
  // "<bar>/<page>" -> the commands chosen to be on that page of the tool bar,
  // in order, for the pages that were changed.
  QMap<QString, QStringList> barPins;

  void load();
  void save() const;
  void addRecent(const QString& path);
  // Where the file lives. FACECAD_PREFS overrides it, which is how the
  // self-test keeps its hands off the real one.
  static QString path();
};

Preferences& prefs();
