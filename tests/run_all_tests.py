"""
Unified test runner for MSR testing module.

Runs all verification and performance tests with standardized output.
"""

import sys
import os
import argparse
from pathlib import Path
from datetime import datetime

# Add project root to path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))


def find_test_files(test_type="all"):
    """
    Find all test files in verification and performance directories.

    Args:
        test_type: "verification", "performance", or "all"

    Returns:
        List of test file paths
    """
    test_dir = Path(__file__).parent
    test_files = []

    if test_type in ["verification", "all"]:
        verification_dir = test_dir / "verification"
        if verification_dir.exists():
            test_files.extend(verification_dir.glob("test_*.py"))

    if test_type in ["performance", "all"]:
        performance_dir = test_dir / "performance"
        if performance_dir.exists():
            test_files.extend(performance_dir.glob("test_*.py"))

    return sorted(test_files)


def find_scenario_files(scenario_path):
    """
    Find all scenario JSON files from a path (file or directory).

    Args:
        scenario_path: Path to scenario file or directory

    Returns:
        List of scenario file paths
    """
    scenario_path = Path(scenario_path)

    if scenario_path.is_file():
        return [scenario_path]
    elif scenario_path.is_dir():
        return sorted(scenario_path.glob("*.json"))
    else:
        raise ValueError(f"Scenario path not found: {scenario_path}")


def run_test_file(test_file, scenarios, args_dict):
    """
    Run a single test file with one or more scenarios.

    Args:
        test_file: Path to test file
        scenarios: List of scenario file paths
        args_dict: Dictionary of additional arguments

    Returns:
        tuple: (success, test_name, num_scenarios)
    """
    import subprocess

    test_name = test_file.stem
    print(f"\n{'='*70}")
    print(f"Running test: {test_name}")
    print(f"Testing {len(scenarios)} scenario(s)")
    print(f"{'='*70}")

    all_success = True
    for scenario in scenarios:
        print(f"\n  Scenario: {scenario.name}")

        # Build command
        cmd = [sys.executable, str(test_file), "--scenario", str(scenario)]

        # Add additional arguments
        for key, value in args_dict.items():
            if value is not None:
                cmd.extend([f"--{key}", str(value)])

        try:
            result = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                timeout=300  # 5 minute timeout
            )

            # Print output
            print(result.stdout)
            if result.stderr:
                print("STDERR:", result.stderr, file=sys.stderr)

            if result.returncode != 0:
                all_success = False

        except subprocess.TimeoutExpired:
            print(f"  ERROR: Test timed out after 5 minutes")
            all_success = False
        except Exception as e:
            print(f"  ERROR: Failed to run test: {e}")
            all_success = False

    return all_success, test_name, len(scenarios)


def main():
    # Default to Benchmark_Scenarios directory
    default_scenarios = Path(__file__).parent / "Benchmark_Scenarios"

    parser = argparse.ArgumentParser(
        description="Run all MSR tests",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Run all tests with benchmark scenarios (default)
  python run_all_tests.py

  # Run only verification tests
  python run_all_tests.py --type verification

  # Run tests with specific scenario file
  python run_all_tests.py --scenarios Scenarios/test2.json

  # Run tests with scenario folder
  python run_all_tests.py --scenarios Scenarios/

  # Run tests with custom parameters
  python run_all_tests.py --num-configs 20 --scales 0.5 1.0 1.5 2.0
        """
    )

    parser.add_argument(
        "--scenarios",
        type=str,
        default=str(default_scenarios),
        help="Path to scenario JSON file or directory (default: tests/Benchmark_Scenarios)"
    )

    parser.add_argument(
        "--type",
        type=str,
        choices=["verification", "performance", "all"],
        default="all",
        help="Type of tests to run"
    )

    parser.add_argument(
        "--num-configs",
        type=int,
        help="Number of configurations to test (for FK test)"
    )

    parser.add_argument(
        "--num-sequences",
        type=int,
        help="Number of sequences to test (for collision test)"
    )

    parser.add_argument(
        "--scales",
        type=float,
        nargs='+',
        help="Scale values to test (for FK test)"
    )

    parser.add_argument(
        "--max-length",
        type=int,
        help="Maximum sequence length (for collision test)"
    )

    args = parser.parse_args()

    # Find test files
    test_files = find_test_files(args.type)

    if not test_files:
        print(f"No test files found for type: {args.type}")
        return 1

    # Find scenario files
    try:
        scenario_files = find_scenario_files(args.scenarios)
        if not scenario_files:
            print(f"No scenario files found in: {args.scenarios}")
            return 1
    except Exception as e:
        print(f"Error finding scenarios: {e}")
        return 1

    print(f"MSR Test Runner")
    print(f"{'='*70}")
    print(f"Timestamp: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
    print(f"Test type: {args.type}")
    print(f"Scenarios: {args.scenarios}")
    print(f"Found {len(test_files)} test(s), {len(scenario_files)} scenario(s)")
    print(f"{'='*70}")

    # Prepare arguments dictionary
    args_dict = {}
    if args.num_configs is not None:
        args_dict['num-configs'] = args.num_configs
    if args.num_sequences is not None:
        args_dict['num-sequences'] = args.num_sequences
    if args.max_length is not None:
        args_dict['max-length'] = args.max_length
    if args.scales is not None:
        args_dict['scales'] = ' '.join(map(str, args.scales))

    # Run tests
    results = []
    for test_file in test_files:
        success, test_name, num_scenarios = run_test_file(test_file, scenario_files, args_dict)
        results.append((test_name, success, num_scenarios))

    # Print summary
    print(f"\n{'='*70}")
    print(f"TEST SUMMARY")
    print(f"{'='*70}")

    passed = sum(1 for _, success, _ in results if success)
    total = len(results)
    total_scenarios = sum(num for _, _, num in results)

    for test_name, success, num_scenarios in results:
        status = "✓ PASS" if success else "✗ FAIL"
        print(f"  {status}  {test_name} ({num_scenarios} scenario(s))")

    print(f"{'='*70}")
    print(f"Total: {passed}/{total} tests passed ({passed/total*100:.1f}%)")
    print(f"Total scenarios tested: {total_scenarios}")
    print(f"{'='*70}")

    return 0 if passed == total else 1


if __name__ == "__main__":
    sys.exit(main())
