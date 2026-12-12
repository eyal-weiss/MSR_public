#!/usr/bin/env python3
"""
Run all verification tests and generate a summary CSV.

By default, runs tests on all benchmark scenarios. Can also accept:
- A specific scenario file
- A directory of scenario files
"""

import sys
import os
import argparse
import subprocess
import csv
from pathlib import Path
from datetime import datetime
import json
import re

# Add project root to path
repo_root = Path(__file__).parent.parent
sys.path.insert(0, str(repo_root))


def find_scenario_files(scenario_path):
    """Find all scenario JSON files from a path (file or directory)."""
    scenario_path = Path(scenario_path)

    if scenario_path.is_file():
        return [scenario_path]
    elif scenario_path.is_dir():
        scenarios = sorted(scenario_path.glob("*.json"))
        if not scenarios:
            # Try subdirectories
            scenarios = sorted(scenario_path.rglob("*.json"))
        return scenarios
    else:
        raise ValueError(f"Scenario path not found: {scenario_path}")


def find_verification_tests():
    """Find all verification test files."""
    test_dir = Path(__file__).parent
    return sorted(test_dir.glob("test_*.py"))


def parse_test_output(stdout, test_name):
    """
    Parse test output to extract summary statistics.
    
    Returns:
        dict with keys: total_tests, passed_tests, failed_tests, percentage
    """
    result = {
        'total_tests': 0,
        'passed_tests': 0,
        'failed_tests': 0,
        'percentage': 0.0,
        'state_tests': 0,
        'edge_tests': 0
    }
    
    # Look for "Test Summary: X/Y passed (Z%)"
    summary_pattern = r'Test Summary:\s*(\d+)/(\d+)\s+passed\s*\((\d+\.?\d*)%\)'
    match = re.search(summary_pattern, stdout)
    
    if match:
        result['passed_tests'] = int(match.group(1))
        result['total_tests'] = int(match.group(2))
        result['percentage'] = float(match.group(3))
        result['failed_tests'] = result['total_tests'] - result['passed_tests']
    
    # Look for state/edge test counts (collision detection specific)
    state_pattern = r'State tests:\s*(\d+)'
    edge_pattern = r'Edge tests:\s*(\d+)'
    
    state_match = re.search(state_pattern, stdout)
    edge_match = re.search(edge_pattern, stdout)
    
    if state_match:
        result['state_tests'] = int(state_match.group(1))
    if edge_match:
        result['edge_tests'] = int(edge_match.group(1))
    
    return result


def run_test_on_scenario(test_file, scenario_file, args_dict):
    """
    Run a single test file on a single scenario.
    
    Returns:
        dict with test results
    """
    test_name = test_file.stem
    scenario_name = scenario_file.stem
    
    print(f"  Running {test_name} on {scenario_name}...", end=" ", flush=True)
    
    # Build command
    cmd = [sys.executable, str(test_file), "--scenario", str(scenario_file)]
    
    # Add additional arguments
    for key, value in args_dict.items():
        if value is not None:
            if isinstance(value, list):
                cmd.append(f"--{key}")
                cmd.extend([str(v) for v in value])
            else:
                cmd.extend([f"--{key}", str(value)])
    
    try:
        result = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=600  # 10 minute timeout
        )
        
        # Parse output
        stats = parse_test_output(result.stdout, test_name)
        
        success = result.returncode == 0 and stats['percentage'] == 100.0
        
        if success:
            print(f"✓ PASS ({stats['passed_tests']}/{stats['total_tests']})")
        else:
            print(f"✗ FAIL ({stats['passed_tests']}/{stats['total_tests']})")
        
        return {
            'test_name': test_name,
            'scenario_name': scenario_name,
            'success': success,
            'returncode': result.returncode,
            'stdout': result.stdout,
            'stderr': result.stderr,
            **stats
        }
        
    except subprocess.TimeoutExpired:
        print("✗ TIMEOUT")
        return {
            'test_name': test_name,
            'scenario_name': scenario_name,
            'success': False,
            'returncode': -1,
            'stdout': '',
            'stderr': 'Test timed out after 10 minutes',
            'total_tests': 0,
            'passed_tests': 0,
            'failed_tests': 0,
            'percentage': 0.0
        }
    except Exception as e:
        print(f"✗ ERROR: {e}")
        return {
            'test_name': test_name,
            'scenario_name': scenario_name,
            'success': False,
            'returncode': -1,
            'stdout': '',
            'stderr': str(e),
            'total_tests': 0,
            'passed_tests': 0,
            'failed_tests': 0,
            'percentage': 0.0
        }


def write_summary_csv(results, output_file):
    """Write test results to a CSV file."""
    if not results:
        return
    
    with open(output_file, 'w', newline='') as f:
        fieldnames = [
            'Test Name',
            'Scenario',
            'Status',
            'Total Tests',
            'Passed',
            'Failed',
            'Pass Rate (%)',
            'State Tests',
            'Edge Tests',
            'Return Code'
        ]
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        
        for result in results:
            writer.writerow({
                'Test Name': result['test_name'],
                'Scenario': result['scenario_name'],
                'Status': 'PASS' if result['success'] else 'FAIL',
                'Total Tests': result['total_tests'],
                'Passed': result['passed_tests'],
                'Failed': result['failed_tests'],
                'Pass Rate (%)': f"{result['percentage']:.1f}",
                'State Tests': result.get('state_tests', ''),
                'Edge Tests': result.get('edge_tests', ''),
                'Return Code': result['returncode']
            })


def print_summary(results):
    """Print a summary of all test results."""
    print("\n" + "="*80)
    print("VERIFICATION TEST SUMMARY")
    print("="*80)
    
    # Group by test name
    tests_by_name = {}
    for result in results:
        test_name = result['test_name']
        if test_name not in tests_by_name:
            tests_by_name[test_name] = []
        tests_by_name[test_name].append(result)
    
    total_scenarios = 0
    total_passed = 0
    
    for test_name, test_results in sorted(tests_by_name.items()):
        print(f"\n{test_name}:")
        
        scenarios_passed = sum(1 for r in test_results if r['success'])
        total_scenarios += len(test_results)
        total_passed += scenarios_passed
        
        avg_percentage = sum(r['percentage'] for r in test_results) / len(test_results)
        total_tests = sum(r['total_tests'] for r in test_results)
        passed_tests = sum(r['passed_tests'] for r in test_results)
        
        print(f"  Scenarios: {scenarios_passed}/{len(test_results)} passed")
        print(f"  Total test cases: {passed_tests}/{total_tests} passed ({avg_percentage:.1f}% average)")
        
        # Show per-scenario breakdown
        for result in test_results:
            status = "✓" if result['success'] else "✗"
            print(f"    {status} {result['scenario_name']}: {result['passed_tests']}/{result['total_tests']} ({result['percentage']:.1f}%)")
    
    print("\n" + "="*80)
    print(f"Overall: {total_passed}/{total_scenarios} scenario runs passed")
    print("="*80)


def main():
    # Default to Benchmark_Scenarios directory
    default_scenarios = Path(__file__).parent.parent / "tests" / "Benchmark_Scenarios"
    
    # If benchmark scenarios don't exist or are empty, use main Scenarios directory
    if not default_scenarios.exists() or not list(default_scenarios.glob("*.json")):
        default_scenarios = Path(__file__).parent.parent / "Scenarios"
    
    parser = argparse.ArgumentParser(
        description="Run all verification tests and generate summary CSV",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Run all verification tests with benchmark scenarios (default)
  python run_all_verification_tests.py

  # Run with specific scenario file
  python run_all_verification_tests.py --scenarios Scenarios/test1.json

  # Run with scenario folder
  python run_all_verification_tests.py --scenarios Scenarios/

  # Run with custom parameters
  python run_all_verification_tests.py --num-configs 50 --scales 0.5 1.0 2.0

  # Specify output file
  python run_all_verification_tests.py --output my_results.csv
        """
    )
    
    parser.add_argument(
        "--scenarios",
        type=str,
        default=str(default_scenarios),
        help=f"Path to scenario JSON file or directory (default: {default_scenarios})"
    )
    
    parser.add_argument(
        "--output",
        type=str,
        help="Output CSV file path (default: auto-generated with timestamp)"
    )
    
    parser.add_argument(
        "--num-configs",
        type=int,
        help="Number of configurations to test (for forward kinematics test)"
    )
    
    parser.add_argument(
        "--num-sequences",
        type=int,
        help="Number of sequences to test (for collision detection test)"
    )
    
    parser.add_argument(
        "--scales",
        type=float,
        nargs='+',
        help="Scale values to test (for forward kinematics test)"
    )
    
    parser.add_argument(
        "--max-length",
        type=int,
        help="Maximum sequence length (for collision detection test)"
    )
    
    args = parser.parse_args()
    
    # Find test files
    test_files = find_verification_tests()
    if not test_files:
        print("ERROR: No verification test files found")
        return 1
    
    # Find scenario files
    try:
        scenario_files = find_scenario_files(args.scenarios)
        if not scenario_files:
            print(f"ERROR: No scenario files found in: {args.scenarios}")
            return 1
    except Exception as e:
        print(f"ERROR: {e}")
        return 1
    
    print("="*80)
    print("Running All Verification Tests")
    print("="*80)
    print(f"Tests found: {len(test_files)}")
    print(f"Scenarios found: {len(scenario_files)}")
    print(f"Total test runs: {len(test_files) * len(scenario_files)}")
    print("="*80)
    
    # Build args dict for tests
    args_dict = {}
    if args.num_configs:
        args_dict['num-configs'] = args.num_configs
    if args.num_sequences:
        args_dict['num-sequences'] = args.num_sequences
    if args.scales:
        args_dict['scales'] = args.scales
    if args.max_length:
        args_dict['max-length'] = args.max_length
    
    # Determine output directory for individual test results
    if args.output:
        # If output file is specified, use its parent directory for individual test results
        output_file = Path(args.output)
        output_dir = output_file.parent
    else:
        # Create timestamped directory
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        results_dir = Path(__file__).parent.parent / "tests" / "test_results"
        results_dir.mkdir(parents=True, exist_ok=True)
        output_dir = results_dir / f"verification_run_{timestamp}"
        output_dir.mkdir(exist_ok=True)
        output_file = output_dir / "verification_summary.csv"
    
    # Add output directory to args_dict so all tests save to the same folder
    args_dict['output-dir'] = str(output_dir)
    
    # Run all tests
    all_results = []
    
    for test_file in test_files:
        print(f"\n{test_file.stem}:")
        for scenario_file in scenario_files:
            result = run_test_on_scenario(test_file, scenario_file, args_dict)
            all_results.append(result)
    
    # Write CSV
    write_summary_csv(all_results, output_file)
    print(f"\n\nResults saved to: {output_file}")
    
    # Print summary
    print_summary(all_results)
    
    # Return success if all tests passed
    all_passed = all(r['success'] for r in all_results)
    return 0 if all_passed else 1


if __name__ == "__main__":
    sys.exit(main())
