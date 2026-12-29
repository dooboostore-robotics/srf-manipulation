cmake_minimum_required(VERSION 3.25)
project(srf_manipulation VERSION 0.0.1 LANGUAGES CXX)

# A parent's SRF_BUILD_TESTS (e.g. an app that turns tests off before add_subdirectory) decides the default.
set(_srf_manipulation_tests_default ${PROJECT_IS_TOP_LEVEL})
if(NOT PROJECT_IS_TOP_LEVEL AND DEFINED SRF_BUILD_TESTS)
  set(_srf_manipulation_tests_default ${SRF_BUILD_TESTS})
endif()

# srf_engine::srf_engine comes from the parent project, or from a srf-engine checkout (default: next to this repo).
if(NOT TARGET srf_engine::srf_engine)
  set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout (fetched from GitHub when missing)")
  set(SRF_ENGINE_GIT_TAG "main" CACHE STRING "srf-engine branch or tag to fetch when there is no checkout")
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  if(EXISTS "${SRF_ENGINE_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_ENGINE_DIR} srf_engine_build)
  else()  # not next to this repo: fetch it once on the first configure
    include(FetchContent)
    FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG ${SRF_ENGINE_GIT_TAG} GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_engine)
  endif()
endif()

# srf_tf::srf_tf (where the robot stands in the 3D map): from the parent project, or a srf-tf checkout next to this repo.
if(NOT TARGET srf_tf::srf_tf)
  set(SRF_TF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-tf" CACHE PATH "srf-tf checkout (fetched from GitHub when missing)")
  if(EXISTS "${SRF_TF_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_TF_DIR} srf_tf_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_tf GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-tf.git GIT_TAG main GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_tf)
  endif()
endif()

option(SRF_MANIPULATION_BUILD_TESTS "Build srf_manipulation tests" ${_srf_manipulation_tests_default})

# MoveIt-style arm planning (move_group, planner and executor nodes, kinematics / planner / controller-manager
# plugins), the arm servo, the URDF arm chain (FK, IK, trajectory timing) they share and the move_action wire codec.
add_library(srf_manipulation STATIC
  src/codecs.cpp
  src/arm_chain.cpp
  src/nodes/arm_servo_node.cpp
  src/kinematics/arm_chain_kinematics.cpp
  src/kinematics/kinematics_base.cpp
  src/planners/cartesian_planner.cpp
  src/controllers/controller_manager_plugins.cpp
  src/planners/joint_space_planner.cpp
  src/kinematics/kinematics_plugins.cpp
  src/nodes/move_group_node.cpp
  src/nodes/moveit_planner_node.cpp
  src/nodes/moveit_executor_node.cpp
  src/planners/planner_manager.cpp
  src/planners/planner_plugins.cpp
  src/planners/rrt_connect_planner.cpp
  src/planners/trajopt_opencl.cpp  # compiled only when srf_engine has OpenCL (SRF_ENGINE_HAS_OPENCL)
  src/planners/trajopt_planner.cpp
  src/planning_scene.cpp
  src/self_collision.cpp
  src/controllers/simple_controller_manager.cpp
)
add_library(srf_manipulation::srf_manipulation ALIAS srf_manipulation)
target_include_directories(srf_manipulation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(srf_manipulation PUBLIC srf_engine::srf_engine srf_tf::srf_tf)
# The codec reuses srf-engine's field helpers (src/net/codecs/codec_util.hpp, header-only) so the bytes match the engine's.
get_target_property(_srf_manipulation_engine_dir srf_engine SOURCE_DIR)
target_include_directories(srf_manipulation PRIVATE ${_srf_manipulation_engine_dir}/src/net/codecs)
target_compile_options(srf_manipulation PRIVATE -Wall -Wextra -Wpedantic)
srf_engine_translations(srf_manipulation)  # artifacts/lang

if(SRF_MANIPULATION_BUILD_TESTS)
  # srf_control::srf_control (controller_manager and its controllers, for the tests only): from the parent project, or a srf-control checkout next to this repo.
  if(NOT TARGET srf_control::srf_control)
    set(SRF_CONTROL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-control" CACHE PATH "srf-control checkout (fetched from GitHub when missing)")
    if(EXISTS "${SRF_CONTROL_DIR}/CMakeLists.txt")
      add_subdirectory(${SRF_CONTROL_DIR} srf_control_build)
    else()
      include(FetchContent)
      FetchContent_Declare(srf_control GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-control.git GIT_TAG main GIT_SHALLOW TRUE)
      FetchContent_MakeAvailable(srf_control)
    endif()
  endif()
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(srf_manipulation_tests tests/test_joint_counts.cpp tests/test_manipulation.cpp tests/test_moveit_codecs.cpp tests/test_planning_scene.cpp tests/test_self_collision.cpp tests/test_trajopt.cpp ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(srf_manipulation_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests src/planners)
  target_link_libraries(srf_manipulation_tests PRIVATE srf_manipulation::srf_manipulation srf_control::srf_control)
  target_compile_options(srf_manipulation_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_manipulation_tests COMMAND srf_manipulation_tests)
endif()

# Viewer plugins (optional): built only when the srf-viz targets exist (srf-viz added before srf-manipulation).
# App viewers built elsewhere add viz/ themselves — see README "Viewer plugins".
add_subdirectory(viz)
