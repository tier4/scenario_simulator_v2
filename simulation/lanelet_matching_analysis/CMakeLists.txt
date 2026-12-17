cmake_minimum_required(VERSION 3.16.3)

project(lanelet_matching_analysis CXX)

# This package is deliberately excluded from the colcon workspace (see COLCON_IGNORE).
# It is a plain CMake project that links against the *installed* traffic_simulator, so that
# it can be built against an arbitrary checked-out revision without touching the product build.
#
#   source <ws>/install/setup.bash
#   cmake -S . -B <build-dir> -DCMAKE_BUILD_TYPE=Release
#   cmake --build <build-dir> -j

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  # -Wno-deprecated-declarations matches traffic_simulator: its public headers still call
  # lanelet::utils::getLaneletLength2d, so every translation unit that includes them warns.
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-deprecated-declarations)
endif()

# traffic_simulator is built with this definition; Boost headers it exposes need it too.
add_definitions("-DBOOST_ALLOW_DEPRECATED_HEADERS")

# ament_cmake is required only because traffic_simulator's exported config uses ament macros.
find_package(ament_cmake REQUIRED)

# Must precede anything that pulls in lanelet2: lanelet2's toolchain ships a competing
# FindTinyXML2 that sets TinyXML2_FOUND without TINYXML2_LIBRARY, which makes
# tinyxml2_vendor-extras.cmake abort when it later tries to synthesize the imported target.
find_package(tinyxml2_vendor REQUIRED)

find_package(traffic_simulator REQUIRED)
find_package(traffic_simulator_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)
find_package(lanelet2_core REQUIRED)
find_package(lanelet2_matching REQUIRED)
find_package(Boost REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json QUIET)

add_library(lma_core STATIC
  src/binary_format.cpp
  src/cli.cpp
  src/config.cpp
  src/evaluate.cpp
  src/grid.cpp
  src/lanelet_region.cpp
  src/schema.cpp
)

# The git revision is read at run time from this directory rather than baked in at configure
# time: the workflow is "check out A, build, dump; check out B, build, dump", and a value frozen
# when CMake last ran would mislabel the second dump.
target_compile_definitions(lma_core PUBLIC
  LMA_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
  LMA_BUILD_TYPE="${CMAKE_BUILD_TYPE}"
)

target_include_directories(lma_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${traffic_simulator_INCLUDE_DIRS}
)

target_link_libraries(lma_core PUBLIC
  ${traffic_simulator_LIBRARIES}
  ${traffic_simulator_msgs_LIBRARIES}
  OpenSSL::Crypto
  yaml-cpp
)

ament_target_dependencies(lma_core PUBLIC
  traffic_simulator
  traffic_simulator_msgs
  geometry_msgs
  rclcpp
  lanelet2_core
  lanelet2_matching
)

function(lma_add_executable name)
  add_executable(${name} ${ARGN})
  # Plain (non-keyword) signature on purpose: ament_target_dependencies() uses the plain form
  # internally, and CMake forbids mixing the two on one target.
  target_link_libraries(${name} lma_core)
endfunction()

lma_add_executable(lm_dump src/lm_dump.cpp)
lma_add_executable(lm_map_export src/lm_map_export.cpp)

install(TARGETS lm_dump lm_map_export RUNTIME DESTINATION bin)
