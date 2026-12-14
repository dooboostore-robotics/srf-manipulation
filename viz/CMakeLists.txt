# Viewer plugin (Qt). Built only where srf_viz::qt and srf_manipulation::srf_manipulation exist, so this folder can be added from
# srf-manipulation's own CMakeLists (after srf-viz) or straight from an app viewer:
#   add_subdirectory(<srf-manipulation>/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_manipulation_viz)
# Adding it twice is safe (the target is defined once). See README "Viewer plugins".
if(TARGET srf_viz::qt AND TARGET srf_manipulation::srf_manipulation AND NOT TARGET srf_manipulation_viz_qt)
  add_library(srf_manipulation_viz_qt STATIC qt/manipulator_plugin.cpp)
  add_library(srf_manipulation::viz_qt ALIAS srf_manipulation_viz_qt)
  set_target_properties(srf_manipulation_viz_qt PROPERTIES AUTOMOC ON)
  target_include_directories(srf_manipulation_viz_qt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/qt)
  target_link_libraries(srf_manipulation_viz_qt PUBLIC srf_viz::qt srf_manipulation::srf_manipulation)
  target_compile_options(srf_manipulation_viz_qt PRIVATE -Wall -Wextra -Wpedantic)
endif()
