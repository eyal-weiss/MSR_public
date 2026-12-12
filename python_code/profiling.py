#!/usr/bin/env python3
"""
Standalone C++ Profiler for MSR Motion Planning

This module provides profiling functionality that can be used from the GUI or command line.
It runs the C++ motion planner with perf profiling enabled and generates JSON results.

Usage:
    python3 -m python_code.profiling <scenario_file.json>

    Or from Python:
    from python_code.profiling import run_cpp_profiling
    results = run_cpp_profiling("Scenarios/test2.json")
"""

import os
import sys
import json
import shutil
from datetime import datetime
from typing import Optional, Tuple

# Get workspace directory
WORKSPACE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROFILING_DATA_DIR = os.path.join(WORKSPACE_DIR, "tests", "profiling_data")


def run_cpp_profiling(scenario_path: str, max_nodes: int = -1, profiler_type: str = 'perf') -> Tuple[bool, Optional[str], str]:
    """
    Run C++ motion planner with profiling enabled.

    Args:
        scenario_path: Path to scenario JSON file
        max_nodes: Maximum nodes to expand (-1 = use JSON value)
        profiler_type: Type of profiler ('perf', 'callgrind', 'gprof')
                      - 'perf': Sampling-based, low overhead, no call counts
                      - 'callgrind': Detailed call graph with call counts (slowest)
                      - 'gprof': Function-level profiling with call counts

    Returns:
        Tuple of (success, results_json_path, message)
    """
    try:
        print(f"[Profiling] Starting profiling for: {scenario_path}")

        # Verify scenario exists
        if not os.path.exists(scenario_path):
            return False, None, f"Scenario file not found: {scenario_path}"

        # Load scenario
        with open(scenario_path, 'r') as f:
            scenario_data = json.load(f)

        scenario_name = os.path.splitext(os.path.basename(scenario_path))[0]

        # Get results folder
        results_folder = scenario_data.get('run_parameters', {}).get('results_folder', 'results')
        if not os.path.isabs(results_folder):
            results_folder = os.path.join(WORKSPACE_DIR, results_folder)
        os.makedirs(results_folder, exist_ok=True)

        # Create profiling data folder
        os.makedirs(PROFILING_DATA_DIR, exist_ok=True)

        # Modify scenario if max_nodes specified
        if max_nodes > 0:
            if 'run_parameters' not in scenario_data:
                scenario_data['run_parameters'] = {}
            scenario_data['run_parameters']['max_nodes'] = max_nodes

        # Ensure C++ is selected
        if 'run_parameters' not in scenario_data:
            scenario_data['run_parameters'] = {}
        scenario_data['run_parameters']['use_cpp'] = True

        # Save modified scenario to temp file
        temp_scenario_path = os.path.join(results_folder, f'temp_profiling_{scenario_name}.json')
        with open(temp_scenario_path, 'w') as f:
            json.dump(scenario_data, f, indent=2)

        print(f"[Profiling] Temp scenario saved to: {temp_scenario_path}")

        # Use the cpp_wrapper to run with profiling
        # Add workspace to path
        if WORKSPACE_DIR not in sys.path:
            sys.path.insert(0, WORKSPACE_DIR)

        from python_code.cpp_wrapper import CPPMotionPlanner

        print(f"[Profiling] Initializing CPPMotionPlanner with profiling enabled (profiler: {profiler_type})")
        wrapper = CPPMotionPlanner(
            enable_profiling=True,
            profiler_type=profiler_type,
            force_compile=False
        )

        print(f"[Profiling] Running profiler...")
        result = wrapper.solve(scenario_data)

        print(f"[Profiling] Profiling complete")
        print(f"[Profiling] Success: {result.get('success', False)}")
        print(f"[Profiling] Nodes expanded: {result.get('nodes_expanded', 0)}")

        # Get profiling data from the wrapper
        print(f"[Profiling] Parsing profiling data...")
        profiling_data = wrapper.get_profiling_data()

        if 'error' in profiling_data:
            # Clean up temp file
            if os.path.exists(temp_scenario_path):
                os.remove(temp_scenario_path)
            return False, None, f"Profiling parsing failed: {profiling_data['error']}"

        # Create complete profiling results
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        profiling_results = {
            'scenario_name': scenario_name,
            'timestamp': timestamp,
            'preprocess_time': 0,
            'solve_time': result.get('time', 0),
            'total_time': result.get('time', 0),
            'all_function_data': profiling_data.get('function_data', []),
            'nodes_expanded': result.get('nodes_expanded', 0),
            'solution_cost': result.get('cost', float('inf')),
            'success': result.get('success', False),
            'profiling_type': 'cpp',
            'profiler': profiling_data.get('profiler', 'perf')
        }

        # Save to profiling_data directory
        profiling_json_path = os.path.join(
            PROFILING_DATA_DIR,
            f'cpp_results_{scenario_name}_{timestamp}.json'
        )
        with open(profiling_json_path, 'w') as f:
            json.dump(profiling_results, f, indent=2)

        print(f"[Profiling] Raw profiling data saved to: {profiling_json_path}")

        # Also copy to results folder
        dest_path = os.path.join(results_folder, f'profiling_{scenario_name}_{timestamp}.json')
        shutil.copy(profiling_json_path, dest_path)

        print(f"[Profiling] Results copied to: {dest_path}")

        # Clean up temp file
        if os.path.exists(temp_scenario_path):
            os.remove(temp_scenario_path)

        return True, dest_path, f"Profiling completed successfully"

    except Exception as e:
        import traceback
        error_msg = f"Profiling failed: {str(e)}\n{traceback.format_exc()}"
        print(f"[Profiling] ERROR: {error_msg}")
        return False, None, error_msg


def main():
    """Command line interface for profiling"""
    if len(sys.argv) < 2:
        print("Usage: python3 -m python_code.profiling <scenario_file.json> [max_nodes] [profiler_type]")
        print("\nExample:")
        print("  python3 -m python_code.profiling Scenarios/test2.json")
        print("  python3 -m python_code.profiling Scenarios/test2.json 10000")
        print("  python3 -m python_code.profiling Scenarios/test2.json 10000 callgrind")
        print("\nProfiler types: perf (default), callgrind, gprof")
        sys.exit(1)

    scenario_path = sys.argv[1]
    max_nodes = int(sys.argv[2]) if len(sys.argv) > 2 else -1
    profiler_type = sys.argv[3] if len(sys.argv) > 3 else 'perf'

    success, results_path, message = run_cpp_profiling(scenario_path, max_nodes, profiler_type)

    if success:
        print(f"\n✅ SUCCESS: {message}")
        print(f"📊 Results: {results_path}")

        # Show summary
        if results_path and os.path.exists(results_path):
            with open(results_path, 'r') as f:
                data = json.load(f)

            print(f"\n📈 Summary:")
            print(f"   Total functions: {len(data.get('all_function_data', []))}")
            print(f"   Scenario: {data.get('scenario_name', 'Unknown')}")
            if 'solve_time' in data:
                print(f"   Solve time: {data['solve_time']:.3f}s")

        sys.exit(0)
    else:
        print(f"\n❌ FAILED: {message}")
        sys.exit(1)


if __name__ == '__main__':
    main()
