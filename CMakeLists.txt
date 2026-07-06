cmake_minimum_required(VERSION 3.10)
project(gtsam_sfuise CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Use the locally-built GTSAM (from source) instead of the broken apt package.
# The apt-installed GTSAM has a broken CMake config (missing CppUnitLite).
set(GTSAM_DIR "/home/mehtii/gtsam/build" CACHE PATH "Path to GTSAM build dir")
find_package(GTSAM REQUIRED)

# Find Boost (required by GTSAM headers)
find_package(Boost REQUIRED)

# Include directories
include_directories(
  ${CMAKE_SOURCE_DIR}
  ${GTSAM_INCLUDE_DIR}
  ${Boost_INCLUDE_DIRS}
  ${CMAKE_SOURCE_DIR}/symforce_repo/gen/cpp
)

file(GLOB_RECURSE SYM_CC "symforce_repo/gen/cpp/sym/*.cc")

# Main executable
add_executable(gtsam_sfuise
  main.cpp
  ${SYM_CC}
)

target_link_libraries(gtsam_sfuise
  gtsam
  ${Boost_LIBRARIES}
)
