#!/usr/bin/env python3
"""
Run all performance tests and generate a summary CSV.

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


def find_performance_tests():
    """Find all performance test files."""
    test_dir = Path(__file__).parent
    return sorted(test_dir.glob("test_*.py"))


def parse_performance_output(stdout, test_name):
    """
    Parse performance test output to extract metrics.
    
    Returns:
        dict with performance metrics
    """
    result = {
        'mean_runtime': None,
        'mean_nodes_expanded': None,
        'mean_solution_cost': None,
        'success_rate': None,
        'num_runs': 0
    }
    
    # Look for mean values in output
    # Common patterns from performance tests
    runtime_pattern = r'Mean.*runtime.*?:\s*([\d.]+)'
    nodes_pattern = r'Mean.*nodes.*?:\s*([\d.]+)'
    cost_pattern = r'Mean.*cost.*?:\s*([\d.]+)'
    success_pattern = r'Success rate.*?:\s*([\d.]+)%'
    runs_pattern = r'(\d+)\s+runs?'
    
    runtime_match = re.search(runtime_pattern, stdout, re.IGNORECASE)
    nodes_match = re.search(nodes_pattern, stdout, re.IGNORECASE)
    cost_match = re.search(cost_pattern, stdout, re.IGNORECASE)
    success_match = re.search(success_pattern, stdout, re.IGNORECASE)
    runs_match = re.search(runs_pattern, stdout, re.IGNORECASE)
    
    if runtime_match:
        result['mean_runtime'] = float(runtime_match.group(1))
    if nodes_match:
        result['mean_nodes_expanded'] = float(nodes_match.group(1))
    if cost_match:
        result['mean_solution_cost'] = float(cost_match.group(1))
    if success_match:
        result['success_rate'] = float(success_match.group(1))
    if runs_match:
        result['num_runs'] = int(runs_match.group(1))
    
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
            timeout=1800  # 30 minute timeout for performance tests
        )
        
        # Parse output
        metrics = parse_performance_output(result.stdout, test_name)
        
        success = result.returncode == 0
        
        if success:
            runtime_str = f"{metrics['mean_runtime']:.3f}s" if metrics['mean_runtime'] else "N/A"
            print(f"✓ DONE (mean runtime: {runtime_str})")
        else:
            print(f"✗ FAIL")
        
        return {
            'test_name': test_name,
            'scenario_name': scenario_name,
            'success': success,
            'returncode': result.returncode,
            'stdout': result.stdout,
            'stderr': result.stderr,
            **metrics
        }
        
    except subprocess.TimeoutExpired:
        print("✗ TIMEOUT")
        return {
            'test_name': test_name,
            'scenario_name': scenario_name,
            'success': False,
            'returncode': -1,
            'stdout': '',
            'stderr': 'Test timed out after 30 minutes',
            'mean_runtime': None,
            'mean_nodes_expanded': None,
            'mean_solution_cost': None,
            'success_rate': None,
            'num_runs': 0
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
            'mean_runtime': None,
            'mean_nodes_expanded': None,
            'mean_solution_cost': None,
            'success_rate': None,
            'num_runs': 0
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
            'Runs',
            'Mean Runtime (s)',
            'Mean Nodes Expanded',
            'Mean Solution Cost',
            'Success Rate (%)',
            'Return Code'
        ]
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        
        for result in results:
            writer.writerow({
                'Test Name': result['test_name'],
                'Scenario': result['scenario_name'],
                'Status': 'PASS' if result['success'] else 'FAIL',
                'Runs': result['num_runs'],
                'Mean Runtime (s)': f"{result['mean_runtime']:.4f}" if result['mean_runtime'] is not None else '',
                'Mean Nodes Expanded': f"{result['mean_nodes_expanded']:.1f}" if result['mean_nodes_expanded'] is not None else '',
                'Mean Solution Cost': f"{result['mean_solution_cost']:.2f}" if result['mean_solution_cost'] is not None else '',
                'Success Rate (%)': f"{result['success_rate']:.1f}" if result['success_rate'] is not None else '',
                'Return Code': result['returncode']
            })


def print_summary(results):
    """Print a summary of all test results."""
    print("\n" + "="*80)
    print("PERFORMANCE TEST SUMMARY")
    print("="*80)
    
    # Group by test name
    tests_by_name = {}
    for result in results:
        test_name = result['test_name']
        if test_name not in tests_by_name:
            tests_by_name[test_name] = []
        tests_by_name[test_name].append(result)
    
    total_scenarios = 0
    total_completed = 0
    
    for test_name, test_results in sorted(tests_by_name.items()):
        print(f"\n{test_name}:")
        
        scenarios_completed = sum(1 for r in test_results if r['success'])
        total_scenarios += len(test_results)
        total_completed += scenarios_completed
        
        # Calculate averages across scenarios (only for successful runs)
        successful_results = [r for r in test_results if r['success']]
        if successful_results:
            avg_runtime = sum(r['mean_runtime'] for r in successful_results if r['mean_runtime'] is not None) / len(successful_results)
            avg_nodes = sum(r['mean_nodes_expanded'] for r in successful_results if r['mean_nodes_expanded'] is not None) / len(successful_results) if any(r['mean_nodes_expanded'] is not None for r in successful_results) else None
            
            print(f"  Scenarios: {scenarios_completed}/{len(test_results)} completed")
            print(f"  Average runtime: {avg_runtime:.4f}s")
            if avg_nodes is not None:
                print(f"  Average nodes expanded: {avg_nodes:.1f}")
        else:
            print(f"  Scenarios: {scenarios_completed}/{len(test_results)} completed")
            print(f"  No successful runs to compute averages")
        
        # Show per-scenario breakdown
        for result in test_results:
            status = "✓" if result['success'] else "✗"
            runtime_str = f"{result['mean_runtime']:.4f}s" if result['mean_runtime'] is not None else "N/A"
            print(f"    {status} {result['scenario_name']}: {runtime_str}")
    
    print("\n" + "="*80)
    print(f"Overall: {total_completed}/{total_scenarios} scenario runs completed")
    print("="*80)


def main():
    # Default to Benchmark_Scenarios directory
    default_scenarios = Path(__file__).parent.parent/ "Benchmark_Scenarios"
    
    # If benchmark scenarios don't exist or are empty, use main Scenarios directory
    if not default_scenarios.exists() or not list(default_scenarios.glob("*.json")):
        default_scenarios = Path(__file__).parent.parent / "Scenarios"
    
    parser = argparse.ArgumentParser(
        description="Run all performance tests and generate summary CSV",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Run all performance tests with benchmark scenarios (default)
  python run_all_performance_tests.py

  # Run with specific scenario file
  python run_all_performance_tests.py --scenarios Scenarios/test1.json

  # Run with scenario folder
  python run_all_performance_tests.py --scenarios Scenarios/

  # Run with custom number of runs
  python run_all_performance_tests.py --num-runs 100

  # Specify output file
  python run_all_performance_tests.py --output my_results.csv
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
        "--num-runs",
        type=int,
        help="Number of runs per test"
    )
    
    parser.add_argument(
        "--timeout",
        type=int,
        help="Timeout in seconds per test run"
    )
    
    args = parser.parse_args()
    
    # Find test files
    test_files = find_performance_tests()
    if not test_files:
        print("ERROR: No performance test files found")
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
    print("Running All Performance Tests")
    print("="*80)
    print(f"Tests found: {len(test_files)}")
    print(f"Scenarios found: {len(scenario_files)}")
    print(f"Total test runs: {len(test_files) * len(scenario_files)}")
    print("="*80)
    
    # Build args dict for tests
    args_dict = {}
    if args.num_runs:
        args_dict['num-runs'] = args.num_runs
    if args.timeout:
        args_dict['timeout'] = args.timeout
    
    # Run all tests
    all_results = []
    
    for test_file in test_files:
        print(f"\n{test_file.stem}:")
        for scenario_file in scenario_files:
            result = run_test_on_scenario(test_file, scenario_file, args_dict)
            all_results.append(result)
    
    # Generate output filename if not specified
    if args.output:
        output_file = Path(args.output)
    else:
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        results_dir = Path(__file__).parent.parent / "tests" / "test_results"
        results_dir.mkdir(parents=True, exist_ok=True)
        output_file = results_dir / f"performance_summary_{timestamp}.csv"
    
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
