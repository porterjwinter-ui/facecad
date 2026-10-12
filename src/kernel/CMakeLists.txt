add_library(fckernel
  Identity.cpp
  Watch.cpp
  Features.cpp
  Document.cpp
  Interop.cpp
  SketchShape.cpp
  Serialize.cpp
  SketchDXF.cpp
  SketchProject.cpp
  Surfaces.cpp
  Form.cpp
  Parts.cpp
  Fits.cpp
  Fasteners.cpp
  MeshOps.cpp
  MeshIO.cpp
  MeshSteps.cpp
  Drawing.cpp
  DrawingExport.cpp
  Cam.cpp
  CamTools.cpp
  CamPath.cpp
  CamEdit.cpp
  CamFiles.cpp
  CamSetup.cpp
  CamGeometry.cpp
)
target_include_directories(fckernel PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
# OCC_CATCH_SIGNALS turns a signal inside OCCT into an exception (Linux needs
# the long-jump form, which this selects).
target_compile_definitions(fckernel PUBLIC OCC_CONVERT_SIGNALS)
target_link_libraries(fckernel PUBLIC occt fcsketch)
