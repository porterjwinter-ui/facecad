add_library(fcsketch Sketch.cpp Diagnosis.cpp)
target_include_directories(fcsketch PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(fcsketch PUBLIC planegcs)
target_compile_features(fcsketch PUBLIC cxx_std_23)
