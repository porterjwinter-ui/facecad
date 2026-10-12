set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
add_executable(facecad
  main.cpp
  MainWindow.cpp
  Viewport.cpp
  SketchPainter.cpp
  SketchPlane.cpp
  SketchSession.cpp
  SketchTools.cpp
  AutoConstrain.cpp
  ValueField.cpp
  ValueEditor.cpp
  CommandRegistry.cpp
  CommandPanel.cpp
  AppearancePanel.cpp
  commands/Primitives.cpp
  commands/Modify.cpp
  commands/Construct.cpp
  commands/Inspect.cpp
  commands/Surface.cpp
  commands/Form.cpp
  commands/Mesh.cpp
  ParametersDialog.cpp
  TextDialog.cpp
  Preferences.cpp
  PreferencesDialog.cpp
  ShortcutsDialog.cpp
  SvgImport.cpp
  CanvasDialog.cpp
  Toolbar.cpp
  Browser.cpp
  Build.cpp
  Timeline.cpp
  Theme.cpp
  Icons.cpp
  MoreIcons.cpp
  LineIcons.cpp
  Assist.cpp
  Qml.cpp
  resources.qrc
  Sizes.cpp
  Extras.cpp
  CommandLine.cpp
  Views.cpp
  Guards.cpp
  Fits.cpp
  ViewportParts.cpp
  SelfTestParts.cpp
  commands/Parts.cpp
  Standards.cpp
  PathData.cpp
  Cursors.cpp
  Measure.cpp
  SelfTest.cpp)
target_link_libraries(facecad PRIVATE fckernel Qt6::Core Qt6::Gui Qt6::Widgets
                      Qt6::OpenGL Qt6::OpenGLWidgets Qt6::Qml Qt6::Quick Qt6::QuickWidgets)
# Eigen: through the kernel's fcdeps (see the top CMakeLists.txt).
target_link_libraries(facecad PRIVATE fcdeps)
