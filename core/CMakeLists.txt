cmake_minimum_required(VERSION 3.16)
project(measurepro_core VERSION 0.2.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(measurepro
  src/gate.cpp
  src/plane_fit.cpp
  src/floorplan.cpp
  src/tiers.cpp
  src/pose_graph.cpp
  src/zones.cpp
  src/floor_merge.cpp
  src/synthetic.cpp
  src/validation.cpp
  src/export.cpp
  capi/measurepro_c.cpp
)
target_include_directories(measurepro PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/capi)
target_link_libraries(measurepro PUBLIC Eigen3::Eigen)
target_compile_options(measurepro PRIVATE -Wall -Wextra -Wpedantic)

option(MEASUREPRO_BUILD_TESTS "Build unit tests" ON)
option(MEASUREPRO_BUILD_TOOLS "Build synthetic benchmark tool" ON)

if(MEASUREPRO_BUILD_TESTS)
  enable_testing()
  set(MP_TESTS gate plane_fit floorplan pose_graph zones floor_merge validation export capi)
  foreach(t ${MP_TESTS})
    add_executable(test_${t} tests/test_${t}.cpp)
    target_link_libraries(test_${t} PRIVATE measurepro)
    target_compile_options(test_${t} PRIVATE -Wall -Wextra)
    add_test(NAME ${t} COMMAND test_${t})
  endforeach()
  add_executable(test_capi_c tests/test_capi_c.c)
  target_link_libraries(test_capi_c PRIVATE measurepro)
  set_target_properties(test_capi_c PROPERTIES LINKER_LANGUAGE CXX)
  add_test(NAME capi_c COMMAND test_capi_c)
endif()

if(MEASUREPRO_BUILD_TOOLS)
  add_executable(mp_bench tools/mp_bench.cpp)
  target_link_libraries(mp_bench PRIVATE measurepro)
endif()
