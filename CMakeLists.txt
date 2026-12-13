cmake_minimum_required(VERSION 3.21)
project(nav_goal LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED YES)
set(CMAKE_CXX_EXTENSIONS OFF)
if(MSVC)
  add_compile_options(/W4 /utf-8)
else()
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_library(nav_goal src/model.cpp src/scenes.cpp src/footprint.cpp src/motion.cpp src/rotation.cpp
                     src/dense.cpp src/seeds.cpp src/roadmap.cpp src/sparsify.cpp src/route.cpp
                     src/map.cpp src/fusion.cpp src/observation.cpp src/index.cpp src/repair.cpp src/prune.cpp src/frontier.cpp
                     src/local.cpp src/navigator.cpp src/lattice.cpp src/baselines.cpp)
target_include_directories(nav_goal PUBLIC include)
if(NOT PROJECT_IS_TOP_LEVEL)
  return()  # A parent project (e.g. ros2/nav_goal_ros) only needs the core.
endif()

add_executable(mvp apps/mvp.cpp)
target_link_libraries(mvp PRIVATE nav_goal)
add_executable(replay apps/replay.cpp)
target_link_libraries(replay PRIVATE nav_goal)

add_executable(compare apps/compare.cpp)
target_link_libraries(compare PRIVATE nav_goal)

add_executable(ablate apps/ablate.cpp)
target_link_libraries(ablate PRIVATE nav_goal)

add_executable(benchmark apps/benchmark.cpp)
target_link_libraries(benchmark PRIVATE nav_goal)
target_compile_definitions(benchmark PRIVATE
  BENCH_COMPILER="${CMAKE_CXX_COMPILER_ID}-${CMAKE_CXX_COMPILER_VERSION}"
  BENCH_BUILD="$<CONFIG>")

enable_testing()
find_package(Python3 3.9 REQUIRED COMPONENTS Interpreter)
# Adding tests/T1_scenes.cpp or tests/T1_scenes.py registers a standalone test.
file(GLOB suites CONFIGURE_DEPENDS "tests/[TX][0-9]*_*.cpp" "tests/[TX][0-9]*_*.py")
foreach(suite IN LISTS suites)
  get_filename_component(name "${suite}" NAME_WE)
  if(suite MATCHES "\\.cpp$")
    add_executable(${name} "${suite}")
    target_link_libraries(${name} PRIVATE nav_goal)
    if(name STREQUAL "X2_ros_adapter")
      target_sources(${name} PRIVATE ros2/nav_goal_ros/src/adapter.cpp)
      target_include_directories(${name} PRIVATE ros2/nav_goal_ros/include apps)
      target_compile_definitions(${name} PRIVATE SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")
    endif()
    add_test(NAME ${name} COMMAND $<TARGET_FILE:${name}>)
  elseif(name STREQUAL "T18_ablation")
    add_test(NAME ${name} COMMAND "${Python3_EXECUTABLE}" "${suite}" $<TARGET_FILE:ablate>)
  elseif(name STREQUAL "T19_benchmark")
    add_test(NAME ${name} COMMAND "${Python3_EXECUTABLE}" "${suite}" $<TARGET_FILE:benchmark>)
  elseif(name STREQUAL "T17_baselines")
    add_test(NAME ${name} COMMAND "${Python3_EXECUTABLE}" "${suite}" $<TARGET_FILE:compare>)
  elseif(name STREQUAL "T16_replay" OR name STREQUAL "T16_valley")
    add_test(NAME ${name} COMMAND "${Python3_EXECUTABLE}" "${suite}" $<TARGET_FILE:replay>)
  elseif(name STREQUAL "T9_mvp")
    add_test(NAME ${name} COMMAND "${Python3_EXECUTABLE}" "${suite}" $<TARGET_FILE:mvp>)
  else()
    add_test(NAME ${name} COMMAND "${Python3_EXECUTABLE}" "${suite}")
  endif()
  set_tests_properties(${name} PROPERTIES TIMEOUT 120)
endforeach()
