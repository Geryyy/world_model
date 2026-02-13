cmake_minimum_required(VERSION 3.16)
project(world_model LANGUAGES CXX)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ------------------------------------------------------------
# Dependencies
# ------------------------------------------------------------

find_package(Eigen3 REQUIRED)

# ------------------------------------------------------------
# Core library
# ------------------------------------------------------------

add_library(world_model
  src/pose_math.cpp
  src/data_association.cpp
  src/world_model.cpp
)

target_include_directories(world_model
  PUBLIC
    include
)

target_link_libraries(world_model
  PUBLIC
    Eigen3::Eigen
)

# ------------------------------------------------------------
# Standalone demo
# ------------------------------------------------------------

add_executable(demo_standalone
  examples/demo_standalone.cpp
)

target_link_libraries(demo_standalone
  world_model
)

# ------------------------------------------------------------
# Tests (standalone executables)
# ------------------------------------------------------------

add_executable(test_association
  tests/test_association.cpp
)

target_link_libraries(test_association
  world_model
)

add_executable(test_persistence
  tests/test_persistence.cpp
)

target_link_libraries(test_persistence
  world_model
)

# ------------------------------------------------------------
# (Optional) Group targets nicely in IDEs
# ------------------------------------------------------------

set_target_properties(world_model PROPERTIES FOLDER "lib")
set_target_properties(demo_standalone PROPERTIES FOLDER "examples")
set_target_properties(test_association PROPERTIES FOLDER "tests")
set_target_properties(test_persistence PROPERTIES FOLDER "tests")
