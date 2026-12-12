#!/usr/bin/env python3
"""
MSR Comprehensive Experiment Runner
====================================

Experiment 1 — Old vs New:
    Config 1 (old_baseline):  Old binary (commit 9d2c70d) with Euclidean heuristic
    Config 5 (new_full):      New binary with all optimizations

Experiment 2 — Ablation (progressive feature addition on new binary):
    Config 2 (new_euclidean):   Euclidean heuristic, no lazy collision, no subgoals
    Config 3 (new_+heuristic):  ObstacleAware heuristic, no lazy collision, no subgoals
    Config 4 (new_+lazy):       ObstacleAware + lazy collision, no subgoals
    Config 5 (new_full):        ObstacleAware + lazy + subgoals + adaptive refinement

Note: Configs 1 vs 2 isolates the hardcoded collision detection optimizations
(skip geometry-preserving actions, partial link checking) that exist in the
new binary but not in the old one.

Features:
    - Parallel execution (4 workers)
    - Resume support via progress.json (survives interruptions)
    - Incremental CSV writing (results saved as they complete)
    - Summary statistics and comparison tables

Usage:
    python3 experiment_runner.py
    Binaries must exist at /tmp/msr_main_{old,new}.
    Scenarios must be in ./scenarios/.
"""

import json
import os
import subprocess
import sys
import time
import csv
import re
import tempfile
from collections import OrderedDict
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from datetime import datetime


# ============================================================
# Paths
# ============================================================

SCRIPT_DIR = Path(__file__).parent
SCENARIO_DIR = SCRIPT_DIR / "scenarios"
RESULTS_DIR = SCRIPT_DIR / "results"
PROGRESS_FILE = SCRIPT_DIR / "progress.json"

OLD_BINARY = "/tmp/msr_main_old"
NEW_BINARY = "/tmp/msr_main_new"


# ============================================================
# Experiment Parameters
# ============================================================

TIMEOUT_SECONDS = 300   # 5 minutes per run
REPETITIONS = 3         # 3 runs per (config, scenario, weight)
MAX_PARALLEL = 4        # ~half of 8 cores
WEIGHTS = [1, 3, 10]    # optimal, moderate weighted, aggressive weighted

# Node-count parsing for hierarchical runs (subgoal decomposition). The planner
# prints one "- Nodes expanded: N" line per A* episode, including episodes that
# fail and are discarded by adaptive refinement. Its RESULT block
# ("nodes_expanded: N") sums only the episodes kept in the final plan. True
# records the sum over ALL episodes, i.e. the total search effort. False restores
# the original parsing, which keeps the LAST episode only; that is how
# results/raw_results.csv and summary.csv were produced, so use False to
# regenerate those files exactly. Single-search runs are unaffected. See REPRODUCE.md.
COUNT_ALL_EPISODES = True

# CSV field names
FIELDNAMES = [
    "config", "scenario", "weight", "rep",
    "cost", "nodes_expanded", "runtime_s", "memory_mb",
    "goal_found", "nodes_per_sec",
]

# Common overrides applied to ALL configurations for consistency
BASE_OVERRIDES = {
    "max_runtime_seconds": TIMEOUT_SECONDS,
    "save_path": False,
    "save_animation": False,
    "anytime_search": False,
    "use_progressive_restriction": False,
    "collision_cache_flag": True,
    "max_memory_mb": 25000,
    "max_nodes": 10000000,
}


# ============================================================
# Experiment Configurations
# ============================================================
# Ordered by progressive feature addition.
# Config 5 participates in both experiments (old-vs-new AND ablation).

CONFIGS = OrderedDict([
    ("1_old_baseline", {
        "desc": "Old planner (9d2c70d): Euclidean, no collision opts",
        "binary": OLD_BINARY,
        "overrides": {
            "Astar_heuristic": "Euclidean",
        },
    }),
    ("2_new_euclidean", {
        "desc": "New binary + Euclidean (collision opts on, no lazy, no subgoals)",
        "binary": NEW_BINARY,
        "overrides": {
            "Astar_heuristic": "Euclidean",
            "lazy_collision_detection": False,
            "use_automatic_subgoals": False,
            "segment_timeout_seconds": 0,
        },
    }),
    ("3_new_+heuristic", {
        "desc": "New binary + ObstacleAware heuristic (no lazy, no subgoals)",
        "binary": NEW_BINARY,
        "overrides": {
            "Astar_heuristic": "ObstacleAware",
            "lazy_collision_detection": False,
            "use_automatic_subgoals": False,
            "segment_timeout_seconds": 0,
        },
    }),
    ("4_new_+lazy", {
        "desc": "New binary + OA heuristic + lazy collision (no subgoals)",
        "binary": NEW_BINARY,
        "overrides": {
            "Astar_heuristic": "ObstacleAware",
            "lazy_collision_detection": True,
            "use_automatic_subgoals": False,
            "segment_timeout_seconds": 0,
        },
    }),
    ("5_new_full", {
        "desc": "Full: OA + lazy + subgoals + adaptive refinement + Laplacian smoothing",
        "binary": NEW_BINARY,
        "overrides": {
            "Astar_heuristic": "ObstacleAware",
            "lazy_collision_detection": True,
            "use_automatic_subgoals": True,
            "segment_timeout_seconds": 15,
        },
    }),
])


# ============================================================
# Core Execution
# ============================================================

def run_single(binary_path, scenario_path, weight, config_overrides):
    """Run a single benchmark instance. Returns dict of metrics."""
    # Load scenario JSON
    with open(scenario_path) as f:
        data = json.load(f)

    if "run_parameters" not in data:
        data["run_parameters"] = {}

    # Apply base overrides, then config-specific overrides, then weight
    data["run_parameters"].update(BASE_OVERRIDES)
    data["run_parameters"].update(config_overrides)
    data["run_parameters"]["Astar_weight"] = weight

    # Ensure non-interactive mode: disable roadmap and parallel execution
    # (some Scenarios/ files have these enabled)
    if "roadmap" not in data:
        data["roadmap"] = {}
    data["roadmap"]["use_roadmap"] = False
    data["roadmap"]["solve_for_roadmap"] = False

    if "parallel_parameters" not in data:
        data["parallel_parameters"] = {}
    data["parallel_parameters"]["use_parallel_runner"] = False

    # Write temp scenario file
    with tempfile.NamedTemporaryFile(
        mode='w', suffix='.json', delete=False, dir='/tmp'
    ) as tmp:
        json.dump(data, tmp, indent=2)
        tmp_path = tmp.name

    metrics = {
        "cost": float('inf'),
        "nodes_expanded": 0,
        "runtime_s": 0.0,
        "memory_mb": 0.0,
        "goal_found": False,
        "nodes_per_sec": 0.0,
    }

    try:
        start_time = time.time()
        result = subprocess.run(
            [binary_path, tmp_path],
            capture_output=True, text=True,
            timeout=TIMEOUT_SECONDS + 60,  # generous buffer for process overhead
        )
        wall_time = time.time() - start_time
        output = result.stdout + result.stderr
    except subprocess.TimeoutExpired:
        wall_time = TIMEOUT_SECONDS + 60
        output = ""
    except Exception:
        wall_time = 0.0
        output = ""
    finally:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass

    metrics["runtime_s"] = wall_time

    # Parse C++ planner output
    episode_nodes = []  # one "- Nodes expanded: N" line per A* episode
    for line in output.split('\n'):
        line_stripped = line.strip()

        if line_stripped.startswith("cost:"):
            try:
                cost = float(line_stripped.split(":", 1)[1].strip())
                metrics["cost"] = cost
                if cost < float('inf'):
                    metrics["goal_found"] = True
            except (ValueError, IndexError):
                pass

        elif "Nodes expanded" in line_stripped or "nodes expanded" in line_stripped:
            try:
                metrics["nodes_expanded"] = int(
                    line_stripped.split(":")[-1].strip()
                )
                if line_stripped.startswith("- Nodes expanded:"):
                    episode_nodes.append(metrics["nodes_expanded"])
            except (ValueError, IndexError):
                pass

        elif ("memory" in line_stripped.lower()
              and "max_memory" not in line_stripped.lower()
              and "max memory" not in line_stripped.lower()):
            try:
                val = re.search(r'[\d.]+', line_stripped.split(":")[-1])
                if val:
                    metrics["memory_mb"] = float(val.group())
            except (ValueError, AttributeError):
                pass

    if COUNT_ALL_EPISODES and episode_nodes:
        metrics["nodes_expanded"] = sum(episode_nodes)

    # Compute throughput
    if metrics["runtime_s"] > 0 and metrics["nodes_expanded"] > 0:
        metrics["nodes_per_sec"] = (
            metrics["nodes_expanded"] / metrics["runtime_s"]
        )

    return metrics


def run_task(args):
    """Worker function for parallel execution."""
    config_name, scenario_name, scenario_path, weight, rep, binary, overrides = args
    metrics = run_single(binary, scenario_path, weight, overrides)
    return {
        "config": config_name,
        "scenario": scenario_name,
        "weight": weight,
        "rep": rep,
        **metrics,
    }


# ============================================================
# Progress Tracking (Resume Support)
# ============================================================

def make_run_key(config_name, scenario_name, weight, rep):
    """Unique key for each (config, scenario, weight, rep) run."""
    return f"{config_name}|{scenario_name}|w{weight}|r{rep}"


def load_progress():
    """Load set of completed run keys from progress file."""
    if PROGRESS_FILE.exists():
        try:
            with open(PROGRESS_FILE) as f:
                data = json.load(f)
            return set(data.get("completed_runs", []))
        except (json.JSONDecodeError, KeyError):
            return set()
    return set()


def save_progress(completed_keys):
    """Save completed run keys to progress file."""
    with open(PROGRESS_FILE, 'w') as f:
        json.dump({
            "completed_runs": sorted(completed_keys),
            "updated_at": datetime.now().isoformat(),
        }, f)


def append_result_csv(result, csv_path):
    """Append a single result row to the raw CSV file (incremental save)."""
    file_exists = csv_path.exists() and csv_path.stat().st_size > 0
    with open(csv_path, 'a', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=FIELDNAMES)
        if not file_exists:
            writer.writeheader()
        writer.writerow({k: result[k] for k in FIELDNAMES})


# ============================================================
# Summary & Comparison Tables
# ============================================================

def load_all_results(csv_path):
    """Read all results from the raw CSV."""
    results = []
    with open(csv_path, newline='') as f:
        reader = csv.DictReader(f)
        for row in reader:
            row["weight"] = int(row["weight"])
            row["rep"] = int(row["rep"])
            row["cost"] = float(row["cost"])
            row["nodes_expanded"] = int(row["nodes_expanded"])
            row["runtime_s"] = float(row["runtime_s"])
            row["memory_mb"] = float(row["memory_mb"])
            row["goal_found"] = row["goal_found"] == "True"
            row["nodes_per_sec"] = float(row["nodes_per_sec"])
            results.append(row)
    return results


def group_results(results):
    """Group results by (config, scenario, weight). Returns dict of lists."""
    groups = {}
    for r in results:
        key = (r["config"], r["scenario"], r["weight"])
        groups.setdefault(key, []).append(r)
    return groups


def median_val(values):
    """Return the median of a sorted list."""
    s = sorted(values)
    return s[len(s) // 2]


def generate_summary(raw_csv_path):
    """Generate summary CSV and print comparison tables."""
    results = load_all_results(raw_csv_path)
    groups = group_results(results)

    # --- Write summary CSV (median across reps) ---
    summary_csv = RESULTS_DIR / "summary.csv"
    summary_fields = [
        "config", "scenario", "weight",
        "median_cost", "median_nodes", "median_runtime_s",
        "median_memory_mb", "median_nodes_per_sec", "solved_ratio",
    ]

    with open(summary_csv, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=summary_fields)
        writer.writeheader()

        for key in sorted(groups.keys()):
            runs = groups[key]
            config_name, scenario_name, weight = key
            solved = sum(1 for r in runs if r["goal_found"])

            writer.writerow({
                "config": config_name,
                "scenario": scenario_name,
                "weight": weight,
                "median_cost": f"{median_val([r['cost'] for r in runs]):.2f}",
                "median_nodes": median_val([r["nodes_expanded"] for r in runs]),
                "median_runtime_s": f"{median_val([r['runtime_s'] for r in runs]):.3f}",
                "median_memory_mb": f"{median_val([r['memory_mb'] for r in runs]):.1f}",
                "median_nodes_per_sec": f"{median_val([r['nodes_per_sec'] for r in runs]):.0f}",
                "solved_ratio": f"{solved}/{len(runs)}",
            })

    print(f"\nSummary saved to: {summary_csv}")

    # --- Print and save comparison tables ---
    output_lines = []

    output_lines += format_old_vs_new(groups)
    output_lines += format_ablation(groups)
    output_lines += format_solvability(groups)

    # Print to stdout
    for line in output_lines:
        print(line)

    # Save to file
    tables_file = RESULTS_DIR / "comparison_tables.txt"
    with open(tables_file, 'w') as f:
        f.write('\n'.join(output_lines) + '\n')
    print(f"\nComparison tables saved to: {tables_file}")


def format_old_vs_new(groups):
    """Format Experiment 1: Old vs New comparison table."""
    lines = []
    lines.append("")
    lines.append("=" * 145)
    lines.append("EXPERIMENT 1: OLD PLANNER vs NEW PLANNER (median across 3 runs)")
    lines.append("  Old = commit 9d2c70d (Euclidean heuristic, no collision optimizations)")
    lines.append("  New = current HEAD (ObstacleAware + lazy collision + subgoals + adaptive refinement)")
    lines.append("=" * 145)

    hdr = (f"{'Scenario':<38} {'W':>2} | "
           f"{'Old Cost':>9} {'New Cost':>9} | "
           f"{'Old Nodes':>10} {'New Nodes':>10} | "
           f"{'Old Time':>9} {'New Time':>9} {'Speedup':>8} | "
           f"{'Old N/s':>9} {'New N/s':>9}")
    lines.append(hdr)
    lines.append("-" * 145)

    scenarios = sorted(set(k[1] for k in groups.keys()))
    for scenario in scenarios:
        for weight in WEIGHTS:
            old_key = ("1_old_baseline", scenario, weight)
            new_key = ("5_new_full", scenario, weight)

            if old_key not in groups or new_key not in groups:
                continue

            old_runs = groups[old_key]
            new_runs = groups[new_key]

            oc = median_val([r["cost"] for r in old_runs])
            nc = median_val([r["cost"] for r in new_runs])
            on = median_val([r["nodes_expanded"] for r in old_runs])
            nn = median_val([r["nodes_expanded"] for r in new_runs])
            ot = median_val([r["runtime_s"] for r in old_runs])
            nt = median_val([r["runtime_s"] for r in new_runs])
            onps = median_val([r["nodes_per_sec"] for r in old_runs])
            nnps = median_val([r["nodes_per_sec"] for r in new_runs])

            old_solved = any(r["goal_found"] for r in old_runs)
            new_solved = any(r["goal_found"] for r in new_runs)

            if not old_solved and not new_solved:
                speedup_str = "  both TO"
            elif not old_solved:
                speedup_str = "    inf x"
            elif not new_solved:
                speedup_str = "   0.0x !"
            elif nt > 0.001:
                speedup_str = f"{ot / nt:>7.1f}x"
            else:
                speedup_str = "    inf x"

            oc_str = f"{oc:>9.1f}" if old_solved else f"{'TO':>9}"
            nc_str = f"{nc:>9.1f}" if new_solved else f"{'TO':>9}"
            on_str = f"{on:>10}" if old_solved else f"{'TO':>10}"
            nn_str = f"{nn:>10}" if new_solved else f"{'TO':>10}"
            ot_str = f"{ot:>8.2f}s" if old_solved else f"{'TO':>9}"
            nt_str = f"{nt:>8.2f}s" if new_solved else f"{'TO':>9}"

            lines.append(
                f"{scenario:<38} {weight:>2} | "
                f"{oc_str} {nc_str} | "
                f"{on_str} {nn_str} | "
                f"{ot_str} {nt_str} {speedup_str} | "
                f"{onps:>8.0f} {nnps:>8.0f}"
            )
        lines.append("")

    lines.append("=" * 145)
    return lines


def format_ablation(groups):
    """Format Experiment 2: Ablation study table."""
    ablation_configs = [
        "2_new_euclidean", "3_new_+heuristic", "4_new_+lazy", "5_new_full"
    ]
    short_names = {
        "2_new_euclidean": "Euclidean",
        "3_new_+heuristic": "+OA Heur",
        "4_new_+lazy": "+Lazy CD",
        "5_new_full": "+Subgoals",
    }

    lines = []
    lines.append("")
    lines.append("=" * 140)
    lines.append("EXPERIMENT 2: ABLATION STUDY — Progressive Feature Addition (median across 3 runs)")
    lines.append("  All use the NEW binary (collision opts always-on). Features added left to right.")
    lines.append("  Euclidean:   Euclidean heuristic, no lazy collision, no subgoals")
    lines.append("  +OA Heur:    + ObstacleAware heuristic")
    lines.append("  +Lazy CD:    + Lazy collision detection")
    lines.append("  +Subgoals:   + Hierarchical decomposition + adaptive refinement")
    lines.append("=" * 140)

    # Header — Nodes
    hdr1 = f"{'Scenario':<38} {'W':>2} |"
    for cfg in ablation_configs:
        hdr1 += f"  {short_names[cfg]:>10} "
    hdr1 += "|"
    for cfg in ablation_configs:
        hdr1 += f"  {short_names[cfg]:>10} "

    lines.append(f"{'':41}| {'Nodes Expanded':^50}| {'Runtime (s)':^50}")
    lines.append(hdr1)
    lines.append("-" * 140)

    scenarios = sorted(set(k[1] for k in groups.keys()))
    for scenario in scenarios:
        for weight in WEIGHTS:
            row_nodes = f"{scenario:<38} {weight:>2} |"
            row_times = f"{'':41}|"

            for cfg in ablation_configs:
                key = (cfg, scenario, weight)
                if key in groups:
                    runs = groups[key]
                    solved = any(r["goal_found"] for r in runs)
                    if solved:
                        n = median_val([r["nodes_expanded"] for r in runs])
                        row_nodes += f"  {n:>10} "
                    else:
                        row_nodes += f"  {'timeout':>10} "
                else:
                    row_nodes += f"  {'N/A':>10} "

            row_nodes += "|"

            for cfg in ablation_configs:
                key = (cfg, scenario, weight)
                if key in groups:
                    runs = groups[key]
                    solved = any(r["goal_found"] for r in runs)
                    if solved:
                        t = median_val([r["runtime_s"] for r in runs])
                        row_nodes += f"  {t:>9.2f}s "
                    else:
                        row_nodes += f"  {'timeout':>10} "
                else:
                    row_nodes += f"  {'N/A':>10} "

            lines.append(row_nodes)
        lines.append("")

    lines.append("=" * 140)
    return lines


def format_solvability(groups):
    """Format solvability overview: which configs solve which scenarios."""
    all_configs = list(CONFIGS.keys())
    short = {
        "1_old_baseline": "Old",
        "2_new_euclidean": "Eucl",
        "3_new_+heuristic": "+OA",
        "4_new_+lazy": "+Lazy",
        "5_new_full": "Full",
    }

    lines = []
    lines.append("")
    lines.append("=" * 100)
    lines.append("SOLVABILITY OVERVIEW (solved/3 reps per weight)")
    lines.append("=" * 100)

    hdr = f"{'Scenario':<38} {'W':>2} |"
    for cfg in all_configs:
        hdr += f" {short[cfg]:>5}"
    lines.append(hdr)
    lines.append("-" * 100)

    scenarios = sorted(set(k[1] for k in groups.keys()))
    for scenario in scenarios:
        for weight in WEIGHTS:
            row = f"{scenario:<38} {weight:>2} |"
            for cfg in all_configs:
                key = (cfg, scenario, weight)
                if key in groups:
                    runs = groups[key]
                    solved = sum(1 for r in runs if r["goal_found"])
                    row += f" {solved:>2}/{len(runs)}"
                else:
                    row += f"  {'N/A':>4}"
            lines.append(row)
        lines.append("")

    lines.append("=" * 100)
    return lines


# ============================================================
# Main
# ============================================================

def main():
    print(f"\n{'=' * 60}")
    print("MSR Comprehensive Experiment Runner")
    print(f"{'=' * 60}")

    # --- Verify binaries ---
    for binary, name in [(OLD_BINARY, "old"), (NEW_BINARY, "new")]:
        if not os.path.isfile(binary):
            print(f"ERROR: {name} binary not found at {binary}")
            print("Run run_all_experiments.sh first to build binaries.")
            sys.exit(1)
        if not os.access(binary, os.X_OK):
            print(f"ERROR: {name} binary not executable: {binary}")
            sys.exit(1)
    print("  Binaries: OK")

    # --- Collect scenarios ---
    if not SCENARIO_DIR.exists():
        print(f"ERROR: Scenario directory not found: {SCENARIO_DIR}")
        sys.exit(1)

    scenarios = sorted(f.name for f in SCENARIO_DIR.glob("*.json"))
    if not scenarios:
        print(f"ERROR: No JSON scenarios in {SCENARIO_DIR}")
        sys.exit(1)
    print(f"  Scenarios: {len(scenarios)}")

    os.makedirs(RESULTS_DIR, exist_ok=True)

    # --- Load progress (resume support) ---
    completed_keys = load_progress()

    # --- Build task list ---
    tasks = []
    for config_name, config in CONFIGS.items():
        for scenario_file in scenarios:
            scenario_name = scenario_file.replace('.json', '')
            scenario_path = str(SCENARIO_DIR / scenario_file)
            for weight in WEIGHTS:
                for rep in range(1, REPETITIONS + 1):
                    key = make_run_key(config_name, scenario_name, weight, rep)
                    if key not in completed_keys:
                        tasks.append((
                            config_name, scenario_name, scenario_path,
                            weight, rep, config["binary"], config["overrides"],
                        ))

    total_expected = len(CONFIGS) * len(scenarios) * len(WEIGHTS) * REPETITIONS
    already = len(completed_keys)

    print(f"\n  Configurations:")
    for name, cfg in CONFIGS.items():
        print(f"    {name}: {cfg['desc']}")
    print(f"  Weights: {WEIGHTS}")
    print(f"  Repetitions: {REPETITIONS}")
    print(f"  Timeout: {TIMEOUT_SECONDS}s per run")
    print(f"  Parallel workers: {MAX_PARALLEL}")
    print(f"  Total runs: {total_expected}")
    print(f"  Already completed: {already}")
    print(f"  Remaining: {len(tasks)}")
    print(f"{'=' * 60}\n")

    # --- Execute runs ---
    raw_csv = RESULTS_DIR / "raw_results.csv"

    if not tasks:
        print("All runs already completed! Generating summary...")
    else:
        completed = already
        start_time = time.time()

        with ProcessPoolExecutor(max_workers=MAX_PARALLEL) as executor:
            futures = {executor.submit(run_task, task): task for task in tasks}

            for future in as_completed(futures):
                completed += 1
                result = future.result()

                # Save incrementally
                append_result_csv(result, raw_csv)
                key = make_run_key(
                    result["config"], result["scenario"],
                    result["weight"], result["rep"]
                )
                completed_keys.add(key)
                save_progress(completed_keys)

                # Progress output
                status = "SOLVED" if result["goal_found"] else "TIMEOUT"
                elapsed = time.time() - start_time
                done_this_session = completed - already
                remaining = len(tasks) - done_this_session
                if done_this_session > 0:
                    eta_s = (elapsed / done_this_session) * remaining
                    eta_str = f"{eta_s / 3600:.1f}h"
                else:
                    eta_str = "?"

                print(
                    f"[{completed}/{total_expected}] "
                    f"{result['config']:<22} | "
                    f"{result['scenario']:<38} | "
                    f"w={result['weight']:>2} r{result['rep']} | "
                    f"nodes={result['nodes_expanded']:>8} | "
                    f"t={result['runtime_s']:>7.2f}s | "
                    f"{status:<7} | ETA: {eta_str}"
                )

        total_time = time.time() - start_time
        print(f"\nExecution complete in {total_time:.0f}s ({total_time / 3600:.1f}h)")

    # --- Generate summary ---
    if raw_csv.exists() and raw_csv.stat().st_size > 0:
        generate_summary(raw_csv)
    else:
        print("No results to summarize.")

    print(f"\nAll done! Results in: {RESULTS_DIR}/")


if __name__ == "__main__":
    main()
