"""
Common utilities for MSR tests.

This module provides shared functionality for finding and compiling C++ test binaries.
"""

import os
import subprocess


def find_and_compile_cpp_binary(binary_name, test_cpp_filename=None, verbose=False):
    """
    Find or compile a C++ test binary using CMake.

    This function searches for a compiled binary in standard locations. If not found,
    it automatically compiles the binary using CMake build system.

    Args:
        binary_name (str): Name of the binary executable (e.g., 'forward_kinematics_test')
        test_cpp_filename (str, optional): Name of the test .cpp file if different from binary_name
        verbose (bool): Print compilation messages

    Returns:
        str: Absolute path to the compiled binary

    Raises:
        RuntimeError: If compilation fails or binary cannot be found/created
    """
    if test_cpp_filename is None:
        test_cpp_filename = f"{binary_name}.cpp"

    module_dir = os.path.dirname(__file__)
    workspace_dir = os.path.abspath(os.path.join(module_dir, '../..'))

    # Search paths - prioritize cpp_code/build/tests/ as per project conventions
    candidates = [
        os.path.join(workspace_dir, 'cpp_code', 'build', 'tests', binary_name),
        os.path.join(workspace_dir, 'cpp_code', 'build', binary_name),
        os.path.join(module_dir, '..', 'cpp_code', 'build', 'tests', binary_name),
        os.path.join(module_dir, '..', 'cpp_code', 'build', binary_name),
        os.path.join(module_dir, '..', '..', 'cpp_code', 'build', 'tests', binary_name),
        os.path.join(module_dir, 'cpp_code', 'build', 'tests', binary_name),
        os.path.join(os.getcwd(), 'cpp_code', 'build', 'tests', binary_name),
        os.path.join(os.getcwd(), 'cpp_code', 'build', binary_name),
    ]

    # Check if binary already exists
    for candidate in candidates:
        candidate_path = os.path.normpath(os.path.abspath(candidate))
        if os.path.exists(candidate_path) and os.access(candidate_path, os.X_OK):
            return candidate_path

    # Binary not found, compile it using CMake
    if verbose:
        print(f"Binary '{binary_name}' not found. Compiling using CMake...")

    cpp_dir = os.path.join(workspace_dir, 'cpp_code')
    build_dir = os.path.join(cpp_dir, 'build')
    tests_dir = os.path.join(cpp_dir, 'tests')
    test_cpp_path = os.path.join(tests_dir, test_cpp_filename)

    # Verify the test .cpp file exists
    if not os.path.exists(test_cpp_path):
        raise RuntimeError(
            f"Test source file not found: {test_cpp_path}\n"
            f"Cannot compile {binary_name}"
        )

    # Create build directory if it doesn't exist
    os.makedirs(build_dir, exist_ok=True)

    # Run CMake configure if needed (to pick up new targets)
    cmake_cache = os.path.join(build_dir, 'CMakeCache.txt')
    cmake_lists = os.path.join(cpp_dir, 'tests', 'CMakeLists.txt')

    # Check if we need to reconfigure CMake
    needs_reconfigure = False
    if not os.path.exists(cmake_cache):
        needs_reconfigure = True
    elif os.path.exists(cmake_lists):
        # Reconfigure if CMakeLists.txt is newer than cache
        if os.path.getmtime(cmake_lists) > os.path.getmtime(cmake_cache):
            needs_reconfigure = True
            if verbose:
                print("CMakeLists.txt updated, reconfiguring CMake...")

    if needs_reconfigure:
        if verbose:
            print("Running CMake configuration...")
        result = subprocess.run(
            ['cmake', '..'],
            cwd=build_dir,
            capture_output=True,
            text=True
        )
        if result.returncode != 0:
            raise RuntimeError(
                f"CMake configuration failed:\n"
                f"stdout: {result.stdout}\n"
                f"stderr: {result.stderr}"
            )

    # Build the specific target using CMake
    if verbose:
        print(f"Building target '{binary_name}'...")

    result = subprocess.run(
        ['cmake', '--build', '.', '--target', binary_name, '--', '-j4'],
        cwd=build_dir,
        capture_output=True,
        text=True
    )

    if result.returncode != 0:
        raise RuntimeError(
            f"CMake build failed for target '{binary_name}':\n"
            f"stdout: {result.stdout}\n"
            f"stderr: {result.stderr}"
        )

    # Verify the binary was created
    expected_paths = [
        os.path.join(build_dir, 'tests', binary_name),
        os.path.join(build_dir, binary_name),
    ]

    for path in expected_paths:
        if os.path.exists(path) and os.access(path, os.X_OK):
            if verbose:
                print(f"Successfully compiled: {path}")
            return os.path.abspath(path)

    raise RuntimeError(
        f"Compilation succeeded but binary not found at expected locations:\n" +
        "\n".join(f"  - {p}" for p in expected_paths)
    )
