#!/bin/bash
# Compilation script for MSR C++ code (main executable and library, excluding tests)
# This script compiles the main MSR C++ library and the msr_main executable

set -e  # Exit on error

# Get the workspace root directory (script is now in the root)
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$SCRIPT_DIR"
CPP_DIR="$WORKSPACE_DIR/cpp_code"
BUILD_DIR="$CPP_DIR/build"

echo "=================================================="
echo "MSR C++ Compilation Script"
echo "=================================================="
echo "Workspace: $WORKSPACE_DIR"
echo "C++ Source: $CPP_DIR"
echo "Build Directory: $BUILD_DIR"
echo "=================================================="

# Check if cpp_code directory exists
if [ ! -d "$CPP_DIR" ]; then
    echo "ERROR: C++ code directory not found at $CPP_DIR"
    exit 1
fi

# Create build directory if it doesn't exist
if [ ! -d "$BUILD_DIR" ]; then
    echo "Creating build directory..."
    mkdir -p "$BUILD_DIR"
fi

# Navigate to build directory
cd "$BUILD_DIR"

# Configure with CMake if needed (check if CMakeCache.txt exists)
if [ ! -f "CMakeCache.txt" ]; then
    echo "Configuring CMake..."
    cmake ..
    echo "CMake configuration complete."
else
    echo "CMake already configured. Skipping configuration."
fi

# Build the main library (msr_cpp) and main executable (msr_main)
echo ""
echo "Building msr_cpp library..."
cmake --build . --target msr_cpp -- -j$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 4)

echo ""
echo "Building msr_main executable..."
cmake --build . --target msr_main -- -j$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 4)

echo ""
echo "=================================================="
echo "Compilation completed successfully!"
echo "=================================================="
echo "Library: $BUILD_DIR/libmsr_cpp.a"
echo "Executable: $BUILD_DIR/examples/msr_main"
echo "=================================================="
