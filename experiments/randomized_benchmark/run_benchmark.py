#!/usr/bin/env python3
"""Run all randomized benchmark scenarios and collect results.

Executes the C++ planner on each scenario in parallel, parses output,
and produces a summary CSV + console table.

Usage:
    python3 run_benchmark.py                              # Run 20-link scenarios
    python3 run_benchmark.py --scenario-prefix rand40     # Run 40-link scenarios
    python3 run_benchmark.py --summary-only               # Re-display from CSV
    python3 run_benchmark.py --workers 2                  # Limit parallelism
"""

import json
import os
import re
import csv
import sys
import time
import argparse
import subprocess
import tempfile
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor, as_completed

# ── Paths ───────────────────────────────────────────────────────────────
SCRIPT_DIR = Path(__file__).parent
SCENARIO_DIR = SCRIPT_DIR / "scenarios"
RESULTS_DIR = SCRIPT_DIR / "results"
REPO_ROOT = SCRIPT_DIR.parent.parent
CPP_BINARY = REPO_ROOT / "cpp_code" / "build" / "examples" / "msr_main"

TIMEOUT_SECONDS = 300    # 5 min per scenario
MAX_WORKERS = 4          # ~half of 8 cores

FIELDNAMES = [
    "scenario", "num_obstacles", "goal_x", "goal_y",
    "solved", "cost", "nodes_expanded", "runtime_s",
    "memory_mb", "nodes_per_sec",
]


# ── Single-run execution ───────────────────────────────────────────────

def run_scenario(scenario_path: Path) -> dict:
    """Run C++ planner on one scenario, return parsed metrics."""
    # Load scenario to extract metadata
    with open(scenario_path) as f:
        data = json.load(f)

    num_obs = len(data.get("environment", {}).get("obstacles", []))
    goal = data.get("goal", {}).get("position", [0, 0, 0])

    # Override for benchmark consistency: disable animation/path saving
    data.setdefault("run_parameters", {})
    data["run_parameters"]["save_path"] = False
    data["run_parameters"]["save_animation"] = False
    data["run_parameters"]["max_runtime_seconds"] = TIMEOUT_SECONDS

    # Write temp file
    with tempfile.NamedTemporaryFile(
        mode='w', suffix='.json', delete=False, dir='/tmp'
    ) as tmp:
        json.dump(data, tmp, indent=2)
        tmp_path = tmp.name

    metrics = {
        "scenario": scenario_path.stem,
        "num_obstacles": num_obs,
        "goal_x": round(goal[0], 1),
        "goal_y": round(goal[1], 1),
        "solved": False,
        "cost": float('inf'),
        "nodes_expanded": 0,
        "runtime_s": 0.0,
        "memory_mb": 0.0,
        "nodes_per_sec": 0.0,
    }

    try:
        t0 = time.time()
        result = subprocess.run(
            [str(CPP_BINARY), tmp_path],
            capture_output=True, text=True,
            timeout=TIMEOUT_SECONDS + 60,
        )
        wall_time = time.time() - t0
        output = result.stdout + result.stderr
    except subprocess.TimeoutExpired:
        wall_time = TIMEOUT_SECONDS + 60
        output = ""
    except Exception as e:
        wall_time = 0.0
        output = f"ERROR: {e}"
    finally:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass

    metrics["runtime_s"] = round(wall_time, 3)

    # Parse C++ output
    for line in output.split('\n'):
        line = line.strip()

        if line.startswith("cost:"):
            try:
                cost = float(line.split(":", 1)[1].strip())
                metrics["cost"] = cost
                if cost < float('inf'):
                    metrics["solved"] = True
            except (ValueError, IndexError):
                pass

        elif "nodes expanded" in line.lower():
            try:
                metrics["nodes_expanded"] = int(line.split(":")[-1].strip())
            except (ValueError, IndexError):
                pass

        elif ("memory" in line.lower()
              and "max_memory" not in line.lower()
              and "max memory" not in line.lower()):
            try:
                val = re.search(r'[\d.]+', line.split(":")[-1])
                if val:
                    metrics["memory_mb"] = float(val.group())
            except (ValueError, AttributeError):
                pass

    if metrics["runtime_s"] > 0 and metrics["nodes_expanded"] > 0:
        metrics["nodes_per_sec"] = round(
            metrics["nodes_expanded"] / metrics["runtime_s"], 0
        )

    return metrics


# ── Summary & Display ──────────────────────────────────────────────────

def print_summary(results):
    """Print a formatted summary table."""
    solved_count = sum(1 for r in results if r["solved"])
    total = len(results)

    print()
    print("=" * 100)
    print(f"  RANDOMIZED BENCHMARK RESULTS — {solved_count}/{total} solved")
    print("=" * 100)

    hdr = (f"{'Scenario':<20} {'Obs':>4} {'Goal':>16} "
           f"{'Solved':>7} {'Cost':>9} {'Nodes':>10} "
           f"{'Time (s)':>10} {'Mem (MB)':>10} {'N/s':>10}")
    print(hdr)
    print("-" * 100)

    for r in results:
        goal_str = f"({r['goal_x']:>6.0f},{r['goal_y']:>6.0f})"
        solved_str = "YES" if r["solved"] else "FAIL"
        cost_str = f"{r['cost']:>9.1f}" if r["solved"] else f"{'—':>9}"
        nodes_str = f"{r['nodes_expanded']:>10}" if r["nodes_expanded"] else f"{'—':>10}"
        time_str = f"{r['runtime_s']:>9.2f}s"
        mem_str = f"{r['memory_mb']:>9.1f}" if r["memory_mb"] else f"{'—':>10}"
        nps_str = f"{r['nodes_per_sec']:>9.0f}" if r["nodes_per_sec"] else f"{'—':>10}"

        print(f"{r['scenario']:<20} {r['num_obstacles']:>4} {goal_str:>16} "
              f"{solved_str:>7} {cost_str} {nodes_str} "
              f"{time_str} {mem_str} {nps_str}")

    print("-" * 100)

    # Aggregate stats
    solved_results = [r for r in results if r["solved"]]
    if solved_results:
        avg_time = sum(r["runtime_s"] for r in solved_results) / len(solved_results)
        avg_cost = sum(r["cost"] for r in solved_results) / len(solved_results)
        avg_nodes = sum(r["nodes_expanded"] for r in solved_results) / len(solved_results)
        print(f"\nSolved instances:  {len(solved_results)}/{total}  "
              f"({100 * len(solved_results) / total:.0f}%)")
        print(f"Avg runtime:       {avg_time:.2f}s")
        print(f"Avg cost:          {avg_cost:.1f}")
        print(f"Avg nodes:         {avg_nodes:.0f}")
    else:
        print(f"\nNo instances solved out of {total}.")

    failed = [r for r in results if not r["solved"]]
    if failed:
        print(f"\nFailed scenarios:  {', '.join(r['scenario'] for r in failed)}")

    print("=" * 100)


def save_csv(results, csv_path):
    """Write results to CSV."""
    with open(csv_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=FIELDNAMES)
        writer.writeheader()
        for r in results:
            writer.writerow({k: r[k] for k in FIELDNAMES})
    print(f"\nResults saved to: {csv_path}")


# ── Main ───────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="Run randomized MSR benchmark")
    parser.add_argument("--summary-only", action="store_true",
                        help="Re-display summary from existing CSV")
    parser.add_argument("--workers", type=int, default=MAX_WORKERS,
                        help=f"Parallel workers (default: {MAX_WORKERS})")
    parser.add_argument("--scenario-prefix", type=str, default="rand20",
                        help="Glob prefix for scenario files (default: rand20)")
    args = parser.parse_args()

    prefix = args.scenario_prefix
    # Normalize: ensure we match files starting with the prefix
    if not prefix.endswith("_"):
        prefix_glob = prefix + "_"
    else:
        prefix_glob = prefix

    RESULTS_DIR.mkdir(exist_ok=True)
    # CSV named after the prefix for separate result sets
    csv_name = prefix.rstrip("_") + "_benchmark.csv"
    csv_path = RESULTS_DIR / csv_name

    if args.summary_only:
        if not csv_path.exists():
            print(f"No results file found at {csv_path}")
            sys.exit(1)
        with open(csv_path, newline='') as f:
            reader = csv.DictReader(f)
            results = []
            for row in reader:
                row["num_obstacles"] = int(row["num_obstacles"])
                row["goal_x"] = float(row["goal_x"])
                row["goal_y"] = float(row["goal_y"])
                row["solved"] = row["solved"] == "True"
                row["cost"] = float(row["cost"])
                row["nodes_expanded"] = int(row["nodes_expanded"])
                row["runtime_s"] = float(row["runtime_s"])
                row["memory_mb"] = float(row["memory_mb"])
                row["nodes_per_sec"] = float(row["nodes_per_sec"])
                results.append(row)
        print_summary(results)
        return

    # Verify binary
    if not CPP_BINARY.exists():
        print(f"C++ binary not found at {CPP_BINARY}")
        print("Build with: ./compile_cpp.sh")
        sys.exit(1)

    # Collect scenarios
    scenario_files = sorted(SCENARIO_DIR.glob(prefix_glob + "*.json"))
    if not scenario_files:
        print(f"No scenarios found in {SCENARIO_DIR}/")
        print("Generate them first: python3 generate_scenarios.py")
        sys.exit(1)

    print(f"Running {len(scenario_files)} scenarios with {args.workers} workers")
    print(f"Binary: {CPP_BINARY}")
    print(f"Timeout: {TIMEOUT_SECONDS}s per scenario")
    print()

    # Run in parallel
    results = []
    t_start = time.time()

    with ProcessPoolExecutor(max_workers=args.workers) as executor:
        future_to_name = {
            executor.submit(run_scenario, sf): sf.stem
            for sf in scenario_files
        }
        for future in as_completed(future_to_name):
            name = future_to_name[future]
            try:
                result = future.result()
                status = "SOLVED" if result["solved"] else "FAILED"
                print(f"  [{status}] {name}  "
                      f"({result['runtime_s']:.1f}s, "
                      f"{result['nodes_expanded']} nodes)")
                results.append(result)
            except Exception as e:
                print(f"  [ERROR] {name}: {e}")

    total_time = time.time() - t_start
    print(f"\nTotal wall time: {total_time:.1f}s")

    # Sort by scenario name for consistent output
    results.sort(key=lambda r: r["scenario"])

    save_csv(results, csv_path)
    print_summary(results)


if __name__ == "__main__":
    main()
