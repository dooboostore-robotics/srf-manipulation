# Viewer plugins (Qt · web). Each library is built only where its srf-viz target and srf_manipulation::srf_manipulation exist, so this
# folder can be added from srf-manipulation's own CMakeLists (after srf-viz) or straight from an app viewer:
#   add_subdirectory(<srf-manipulation>/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_manipulation_viz)
# Adding it twice is safe (the targets are defined once). See README "Viewer plugins".
if(TARGET srf_viz::qt AND TARGET srf_manipulation::srf_manipulation AND NOT TARGET srf_manipulation_viz_qt)
  add_library(srf_manipulation_viz_qt STATIC qt/manipulator_plugin.cpp qt/moveit_plugin.cpp)
  add_library(srf_manipulation::viz_qt ALIAS srf_manipulation_viz_qt)
  set_target_properties(srf_manipulation_viz_qt PROPERTIES AUTOMOC ON)
  target_include_directories(srf_manipulation_viz_qt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/qt)
  target_link_libraries(srf_manipulation_viz_qt PUBLIC srf_viz::qt srf_manipulation::srf_manipulation)
  target_compile_options(srf_manipulation_viz_qt PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(TARGET srf_viz::web AND TARGET srf_manipulation::srf_manipulation AND NOT TARGET srf_manipulation_viz_web)
  add_library(srf_manipulation_viz_web STATIC web/srf_manipulation_web_plugins.cpp)
  add_library(srf_manipulation::viz_web ALIAS srf_manipulation_viz_web)
  target_include_directories(srf_manipulation_viz_web PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/web)
  target_link_libraries(srf_manipulation_viz_web PUBLIC srf_viz::web srf_manipulation::srf_manipulation)
  target_compile_definitions(srf_manipulation_viz_web PRIVATE SRF_MANIPULATION_VIZ_WEB_WWW="${CMAKE_CURRENT_SOURCE_DIR}/web/www")
  target_compile_options(srf_manipulation_viz_web PRIVATE -Wall -Wextra -Wpedantic)
endif()

srf_engine_translations(srf_manipulation_viz_core srf_manipulation_viz_qt srf_manipulation_viz_web)  # ../artifacts/lang
