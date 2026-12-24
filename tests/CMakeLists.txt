add_executable(test_kernel test_kernel.cpp)
target_link_libraries(test_kernel PRIVATE fckernel)
add_test(NAME kernel COMMAND test_kernel)

add_executable(test_interop test_interop.cpp)
target_link_libraries(test_interop PRIVATE fckernel)
# It imports OpenCASCADE's sample shapes: /usr/share/opencascade/data/occ on
# the machine this was written on, the test's own default. Elsewhere they are
# looked for under the prefix that OpenCASCADE is installed in. (A package may
# leave them out; the test says so and checks the rest.)
if(NOT FACECAD_LOCAL AND OpenCASCADE_INSTALL_PREFIX)
  find_path(FACECAD_OCCT_SAMPLES CrankArm.brep
            PATHS "${OpenCASCADE_INSTALL_PREFIX}/share/opencascade/data/occ"
                  "${OpenCASCADE_INSTALL_PREFIX}/share/opencascade/data"
                  "${OpenCASCADE_INSTALL_PREFIX}/data/occ"
            NO_DEFAULT_PATH)
endif()
if(FACECAD_OCCT_SAMPLES)
  add_test(NAME interop COMMAND test_interop "${FACECAD_OCCT_SAMPLES}")
else()
  add_test(NAME interop COMMAND test_interop)
endif()

add_executable(test_sketch test_sketch.cpp)
target_link_libraries(test_sketch PRIVATE fcsketch)
add_test(NAME sketch COMMAND test_sketch)

add_executable(test_diagnosis test_diagnosis.cpp)
target_link_libraries(test_diagnosis PRIVATE fcsketch)
add_test(NAME diagnosis COMMAND test_diagnosis)

add_executable(test_sketch2solid test_sketch2solid.cpp)
target_link_libraries(test_sketch2solid PRIVATE fckernel)
add_test(NAME sketch2solid COMMAND test_sketch2solid)

add_executable(test_project test_project.cpp)
target_link_libraries(test_project PRIVATE fckernel)
add_test(NAME project COMMAND test_project)

add_executable(test_sweeppath test_sweeppath.cpp)
target_link_libraries(test_sweeppath PRIVATE fckernel)
add_test(NAME sweeppath COMMAND test_sweeppath)

add_executable(test_thread test_thread.cpp)
target_link_libraries(test_thread PRIVATE fckernel)
add_test(NAME thread COMMAND test_thread)

if(TARGET facecad_py)
  add_test(NAME python
           COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_python.py)
  set_tests_properties(python PROPERTIES
    ENVIRONMENT "PYTHONPATH=$<TARGET_FILE_DIR:facecad_py>")
endif()

add_executable(test_serialize test_serialize.cpp)
target_link_libraries(test_serialize PRIVATE fckernel)
add_test(NAME serialize COMMAND test_serialize)

add_executable(test_stress test_stress.cpp)
target_link_libraries(test_stress PRIVATE fckernel)
add_test(NAME stress COMMAND test_stress)

add_executable(test_fillet test_fillet.cpp)
target_link_libraries(test_fillet PRIVATE fckernel)
add_test(NAME fillet COMMAND test_fillet)

# The app's own end-to-end UI test. It runs through gate/headless.sh so it
# renders to the private Xvfb display and never opens a window.
if(TARGET facecad AND UNIX AND NOT APPLE)
  add_test(NAME ui COMMAND ${CMAKE_SOURCE_DIR}/gate/headless.sh
                           $<TARGET_FILE:facecad> --selftest)
endif()

add_executable(test_ops test_ops.cpp)
target_link_libraries(test_ops PRIVATE fckernel)
add_test(NAME ops COMMAND test_ops)

# Needs QtGui only, so it lives outside the kernel tests and exists only when
# the application is being built.
if(TARGET facecad)
  add_executable(test_pathdata test_pathdata.cpp ${CMAKE_SOURCE_DIR}/src/app/PathData.cpp)
  target_include_directories(test_pathdata PRIVATE ${CMAKE_SOURCE_DIR}/src/app)
  target_link_libraries(test_pathdata PRIVATE Qt6::Core Qt6::Gui)
  add_test(NAME pathdata COMMAND test_pathdata)
  if(FACECAD_LOCAL)
    set_tests_properties(pathdata PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen;LD_LIBRARY_PATH=${LOCAL_PREFIX}/lib64")
  else()
    set_tests_properties(pathdata PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
  endif()

  # The plugin runner: manifests, kept values, and running a plugin on a file.
  add_executable(test_plugins test_plugins.cpp ${CMAKE_SOURCE_DIR}/src/app/Plugins.cpp)
  target_include_directories(test_plugins PRIVATE ${CMAKE_SOURCE_DIR}/src/app)
  target_link_libraries(test_plugins PRIVATE Qt6::Core)
  add_test(NAME plugins COMMAND test_plugins)
  if(FACECAD_LOCAL)
    set_tests_properties(plugins PROPERTIES ENVIRONMENT "LD_LIBRARY_PATH=${LOCAL_PREFIX}/lib64")
  endif()
endif()

add_executable(test_document test_document.cpp)
target_link_libraries(test_document PRIVATE fckernel)
add_test(NAME document COMMAND test_document)

add_executable(test_fits test_fits.cpp)
target_link_libraries(test_fits PRIVATE fckernel)
add_test(NAME fits COMMAND test_fits)

add_executable(test_review test_review.cpp)
target_link_libraries(test_review PRIVATE fckernel)
add_test(NAME review COMMAND test_review)

add_executable(test_parts test_parts.cpp)
target_link_libraries(test_parts PRIVATE fckernel)
add_test(NAME parts COMMAND test_parts)

add_executable(test_meshops test_meshops.cpp)
target_link_libraries(test_meshops PRIVATE fckernel)
add_test(NAME meshops COMMAND test_meshops)

add_executable(test_drawing test_drawing.cpp)
target_link_libraries(test_drawing PRIVATE fckernel)
add_test(NAME drawing COMMAND test_drawing)

add_executable(test_cam test_cam.cpp)
target_link_libraries(test_cam PRIVATE fckernel)
add_test(NAME cam COMMAND test_cam)
