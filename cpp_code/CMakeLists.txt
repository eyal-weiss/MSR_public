cmake_minimum_required(VERSION 3.10)
project(MSR_CPP)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Enable debug symbols
set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_CXX_FLAGS_DEBUG "-g -O0")

# Include directories
include_directories(${PROJECT_SOURCE_DIR}/include)

# Automatically find all .cpp files in src directory
file(GLOB SOURCE_FILES "src/*.cpp")

# Ensure roadmap_collision_detection.cpp is included
list(APPEND SOURCE_FILES "src/roadmap_collision_detection.cpp")

# Exclude template implementation files (they are included by headers)
list(FILTER SOURCE_FILES EXCLUDE REGEX ".*parallel_motion_planner\\.cpp$")

# Create library
add_library(msr_cpp STATIC ${SOURCE_FILES})

# Add subdirectories
add_subdirectory(examples)

# tests/ holds the two C++ test programs used by tests/verification/. Guard so that
# the planner and examples build regardless of whether the directory is present.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/CMakeLists.txt")
    add_subdirectory(tests)
endif()