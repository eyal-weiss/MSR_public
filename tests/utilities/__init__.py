"""
Test utilities module.

Provides common utilities for MSR tests:
- generate_test_configs: Generate random robot configurations for testing
- utils: C++ binary compilation and discovery utilities
"""

from .generate_test_configs import (
    generate_random_configurations,
    save_configurations_to_file
)

from .utils import find_and_compile_cpp_binary

__all__ = [
    'generate_random_configurations',
    'save_configurations_to_file',
    'find_and_compile_cpp_binary',
]
