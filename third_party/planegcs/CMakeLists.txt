# planegcs, lifted from FreeCAD (LGPL-2.1-or-later,
# (c) 2011 Konstantinos Poulios). FreeCAD-specific includes are satisfied by
# shim/ rather than by patching the solver, so upstream fixes remain easy to
# pull in. ONE change to the sources, marked "facecad:" where it is made:
# GCS.cpp System::solve(Algorithm, bool) returns the worst status of the
# decoupled components again (it had come to return the last one's).
#
# Built SHARED to keep the LGPL boundary explicit and unambiguous.
add_library(planegcs SHARED
  App/planegcs/GCS.cpp
  App/planegcs/Constraints.cpp
  App/planegcs/Geo.cpp
  App/planegcs/SubSystem.cpp
  App/planegcs/qp_eq.cpp
)
target_include_directories(planegcs PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/App/planegcs
  ${CMAKE_CURRENT_SOURCE_DIR}/shim
)
# Eigen and Boost: see the top CMakeLists.txt.
target_link_libraries(planegcs PUBLIC fcdeps)
target_compile_definitions(planegcs PRIVATE EIGEN_NO_DEBUG)
# Upstream uses std::unreachable and fmt-style logging.
target_compile_features(planegcs PUBLIC cxx_std_23)
# Upstream carries warnings we are not going to fix in vendored code.
if(NOT MSVC)
  target_compile_options(planegcs PRIVATE -w)
endif()
set_target_properties(planegcs PROPERTIES POSITION_INDEPENDENT_CODE ON)
