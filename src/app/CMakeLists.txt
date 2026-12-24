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
  Plugins.cpp
  PluginDialog.cpp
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
  Project.cpp
  Radial.cpp
  ai/Agent.cpp
  ai/Api.cpp
  ai/Connections.cpp
  ai/ConnectionsDialog.cpp
  ai/Mcp.cpp
  ai/Media.cpp
  ai/Outside.cpp
  ai/Panel.cpp
  ai/Pieces.cpp
  ai/SelfTestAi.cpp
  ai/Tools.cpp
  ai/Voice.cpp
  Qml.cpp
  resources.qrc
  Sizes.cpp
  Extras.cpp
  CommandLine.cpp
  Views.cpp
  Guards.cpp
  Fits.cpp
  FitMotion.cpp
  ViewportParts.cpp
  SelfTestParts.cpp
  commands/Parts.cpp
  Standards.cpp
  PathData.cpp
  Cursors.cpp
  Measure.cpp
  SelfTest.cpp)
target_include_directories(facecad PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(facecad PRIVATE fckernel Qt6::Core Qt6::Gui Qt6::Widgets Qt6::Network
                      Qt6::OpenGL Qt6::OpenGLWidgets Qt6::Qml Qt6::Quick Qt6::QuickWidgets)
# Eigen: through the kernel's fcdeps (see the top CMakeLists.txt).
target_link_libraries(facecad PRIVATE fcdeps)
# Speech to text, and its model beside the program, so that it is there wherever
# the program is. (A link in the build tree: it is sixty megabytes.)
target_link_libraries(facecad PRIVATE whisper miniaudio)
set(WHISPER_MODEL ${CMAKE_SOURCE_DIR}/third_party/whisper/model/ggml-base.en-q5_1.bin)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/whisper)
file(CREATE_LINK ${WHISPER_MODEL} ${CMAKE_CURRENT_BINARY_DIR}/whisper/ggml-base.en-q5_1.bin COPY_ON_ERROR SYMBOLIC)
if(WIN32)
  add_custom_command(TARGET facecad POST_BUILD COMMAND ${CMAKE_COMMAND} -E copy_if_different
    ${WHISPER_MODEL} $<TARGET_FILE_DIR:facecad>/whisper/ggml-base.en-q5_1.bin)
endif()
if(APPLE)
  # An app like any other: its icon in the Dock and the Finder, and a sentence
  # for the system to show when it first asks for the microphone.
  target_sources(facecad PRIVATE facecad.icns ${WHISPER_MODEL})
  set_source_files_properties(facecad.icns PROPERTIES MACOSX_PACKAGE_LOCATION Resources)
  set_source_files_properties(${WHISPER_MODEL} PROPERTIES MACOSX_PACKAGE_LOCATION Resources/whisper)
  set_target_properties(facecad PROPERTIES MACOSX_BUNDLE ON
    MACOSX_BUNDLE_INFO_PLIST ${CMAKE_CURRENT_SOURCE_DIR}/Info.plist.in)
endif()
install(TARGETS facecad RUNTIME DESTINATION bin BUNDLE DESTINATION .)
install(FILES ${WHISPER_MODEL} DESTINATION share/facecad/whisper)
