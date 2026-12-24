cmake_minimum_required(VERSION 3.24)
project(facecad LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# Static kernel libs get linked into the Python extension module, which is
# shared, so everything must be position-independent.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
# Programs find the libraries built beside them relative to themselves, so
# the project folder can be moved without breaking them.
set(CMAKE_BUILD_RPATH_USE_ORIGIN ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

# Where OpenCASCADE, Qt 6, Eigen and Boost come from.
#
# Anywhere: from whatever CMake can find -- a package manager's packages, a
# conda environment, -DCMAKE_PREFIX_PATH=... (README.md has the commands for
# Linux, macOS and Windows).
#
# On the machine this was written on they were unpacked from distro RPMs into
# a user prefix without root (dnf download + rpm2cpio); runtime .so files
# still come from /usr/lib64. When that prefix is there it is used, as it
# always was.
set(LOCAL_PREFIX "$ENV{HOME}/.local/occt/usr" CACHE PATH "unprivileged dev prefix")
set(OCCT_SO_DIR  "$ENV{HOME}/.local/lib/occt-so" CACHE PATH "unversioned OCCT .so symlinks")
option(FACECAD_USE_LOCAL_PREFIX "Take OpenCASCADE, Qt and Eigen from LOCAL_PREFIX when it is there" ON)
set(FACECAD_LOCAL OFF)
if(FACECAD_USE_LOCAL_PREFIX AND EXISTS "${LOCAL_PREFIX}/include/opencascade/BRepOffset_MakeOffset.hxx")
  set(FACECAD_LOCAL ON)
endif()

set(OCCT_LIBS
  TKernel TKMath TKBRep TKGeomBase TKGeomAlgo TKG2d TKG3d
  TKTopAlgo TKPrim TKBO TKBool TKFillet TKOffset TKFeat TKShHealing
  TKMesh TKService TKV3d TKOpenGl
  TKDESTEP TKDEIGES TKDESTL TKXSBase
  TKHLR)

add_library(occt INTERFACE)
# Eigen and Boost, header-only both: the sketch solver's, and the app's.
add_library(fcdeps INTERFACE)
if(FACECAD_LOCAL)
  set(OCCT_INCLUDE_DIR "${LOCAL_PREFIX}/include/opencascade")
  target_include_directories(occt INTERFACE "${OCCT_INCLUDE_DIR}")
  target_link_directories(occt INTERFACE "${OCCT_SO_DIR}")
  target_link_libraries(occt INTERFACE ${OCCT_LIBS})
  target_link_options(occt INTERFACE "-Wl,-rpath,/usr/lib64")
  target_include_directories(fcdeps INTERFACE "${LOCAL_PREFIX}/include/eigen3" "${LOCAL_PREFIX}/include")
else()
  # 7.8 renamed the data-exchange toolkits (TKSTEP -> TKDESTEP ...); the
  # names above are the new ones.
  find_package(OpenCASCADE CONFIG REQUIRED)
  if(OpenCASCADE_VERSION VERSION_LESS 7.8)
    message(FATAL_ERROR "OpenCASCADE ${OpenCASCADE_VERSION} found; 7.8 or newer is needed")
  endif()
  # 8.0 took out what the kernel's time limit is built on (an exception thrown
  # from a signal, Standard_Failure::Jump) and renamed more besides. Not yet.
  if(NOT OpenCASCADE_VERSION VERSION_LESS 8.0)
    message(FATAL_ERROR "OpenCASCADE ${OpenCASCADE_VERSION} found; 7.8 or 7.9 is needed (8 is not supported yet)")
  endif()
  target_include_directories(occt INTERFACE ${OpenCASCADE_INCLUDE_DIR})
  target_link_directories(occt INTERFACE ${OpenCASCADE_LIBRARY_DIR})
  target_link_libraries(occt INTERFACE ${OCCT_LIBS})
  # They are linked by name from that folder, so the programs are told to look
  # there when they run too: a conda environment need not be activated for
  # that, and macOS looks nowhere it has not been told of.
  if(NOT WIN32)
    list(APPEND CMAKE_BUILD_RPATH "${OpenCASCADE_LIBRARY_DIR}")
  endif()
  find_package(Eigen3 REQUIRED NO_MODULE)
  find_package(Boost REQUIRED)
  target_link_libraries(fcdeps INTERFACE Eigen3::Eigen)
  if(TARGET Boost::headers)
    target_link_libraries(fcdeps INTERFACE Boost::headers)
  else()
    target_link_libraries(fcdeps INTERFACE Boost::boost)
  endif()
  # A program and the libraries it loads, side by side: Windows looks for a
  # DLL beside the program and nowhere a build tree would put it.
  if(WIN32)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
    set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
    # <windows.h>, which OpenCASCADE's headers bring into every file that
    # reads them, makes macros of near, far, small, min and max -- all names
    # here. One header read in front of each of those files gives them back
    # (src/WindowsNames.hpp says how). It goes with OpenCASCADE: the sketch
    # solver, which never sees <windows.h>, is left alone. And M_PI and its
    # like are asked for, which Microsoft's <cmath> keeps back otherwise.
    add_compile_definitions(NOMINMAX _USE_MATH_DEFINES)
    if(MSVC)
      target_compile_options(occt INTERFACE "/FI${CMAKE_SOURCE_DIR}/src/WindowsNames.hpp")
    else()
      target_compile_options(occt INTERFACE "SHELL:-include \"${CMAKE_SOURCE_DIR}/src/WindowsNames.hpp\"")
    endif()
  endif()
  # conda-forge's clang on macOS marks as unavailable whatever its own libc++
  # has and the one that came with the oldest macOS it aims at had not: here,
  # reading and writing a double with std::from_chars and std::to_chars. A
  # program built in a conda environment runs with conda's libc++, which has
  # them, so the mark is lifted -- conda-forge's own advice for this. Only
  # there: with Apple's compiler the mark tells the truth.
  if(APPLE AND DEFINED ENV{CONDA_PREFIX})
    string(FIND "${CMAKE_CXX_COMPILER}" "$ENV{CONDA_PREFIX}/" FACECAD_CONDA_COMPILER)
    if(FACECAD_CONDA_COMPILER EQUAL 0)
      add_compile_definitions(_LIBCPP_DISABLE_AVAILABILITY)
    endif()
  endif()
endif()

add_subdirectory(third_party/planegcs)
add_subdirectory(src/sketch)
add_subdirectory(src/kernel)

option(FACECAD_BUILD_APP "Build the Qt6 application" ON)
if(FACECAD_BUILD_APP)
  if(FACECAD_LOCAL)
    list(PREPEND CMAKE_PREFIX_PATH "${LOCAL_PREFIX}/lib64/cmake")
  endif()
  find_package(Qt6 6.5 COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets QUIET)
  # The chrome is drawn with Qt Quick (src/app/qml): the same Qt, unpacked
  # into LOCAL_PREFIX beside the rest.
  find_package(Qt6 6.5 COMPONENTS Qml Quick QuickWidgets QUIET)
  # Qt6 runtime was extracted into LOCAL_PREFIX alongside the headers so the
  # ABI matches exactly; make the binary find it at runtime.
  if(FACECAD_LOCAL)
    set(CMAKE_BUILD_RPATH  "${LOCAL_PREFIX}/lib64;/usr/lib64")
    set(CMAKE_INSTALL_RPATH "${LOCAL_PREFIX}/lib64;/usr/lib64")
  endif()
  if(Qt6_FOUND)
    # Speech to text (third_party/whisper): inside the program, on the
    # processor, with nothing to install.
    enable_language(C)
    add_subdirectory(third_party/whisper EXCLUDE_FROM_ALL)
    add_subdirectory(src/app)
  else()
    message(WARNING "Qt6 not found - building kernel only")
  endif()
endif()

option(FACECAD_BUILD_PYTHON "Build the Python module" ON)
if(FACECAD_BUILD_PYTHON)
  add_subdirectory(src/python)
endif()

enable_testing()
add_subdirectory(tests)
