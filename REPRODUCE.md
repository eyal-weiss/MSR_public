# Reproducing the Experiments

This document describes how to reproduce all experiments reported in the paper. Table and
section numbers follow the arXiv version of the paper.

## Prerequisites

- **C++ compiler** with C++17 support (GCC 9+ or Clang 10+)
- **CMake** 3.10+
- **Python** 3.8+
- **Python packages**: `pip install shapely matplotlib numpy heapdict imageio pandas pyyaml psutil`

## Building

Build the C++ planner from the repository root:

```bash
./compile_cpp.sh
```

This produces the executable at `cpp_code/build/examples/msr_main`.

## Quick Smoke Test

Verify the build works by running a single scenario:

```bash
# C++ planner
cpp_code/build/examples/msr_main Scenarios/test1.json

# Python planner
python3 -m python_code.run Scenarios test1.json
```

---

## Experiment 1: Comprehensive Benchmark (Tables 2, 4, 5, 6 & 7)

**Directory:** `experiments/comprehensive_experiments_2026/`

This experiment runs five planner configurations on 44 scenarios (5–100 links; the
`bench_*` scenarios span 20–75 links), at three A\* weights (w ∈ {1, 3, 10}), 3 repetitions each. It contains two experiments
that share configuration 5:

| Config | Binary | What it is | Used for |
|---|---|---|---|
| `1_old_baseline` | **baseline**, built from `baseline_9d2c70d/` | The planner before any of the paper's interventions (commit `9d2c70d`): Euclidean heuristic, eager collision checking, no collision tiers, no subgoals | **Table 5, *Baseline* column** |
| `2_new_euclidean` | current, built from `cpp_code/` | Euclidean heuristic, eager collision checking (Tiers 1–2 on), no lazy evaluation, no subgoals | Table 2 (Euclidean row), Table 6 (*Eucl.* column) |
| `3_new_+heuristic` | current | + obstacle-aware heuristic | Table 2 (obstacle-aware row), Table 4 (*W.o. lazy*), Table 6 (*+OA*) |
| `4_new_+lazy` | current | + lazy collision detection (Tier 3) | Table 4 (*With lazy*), Table 6 (*+Lazy*) |
| `5_new_full` | current | + subgoal decomposition, adaptive refinement, Laplacian smoothing | **Table 5, *Full* column**, Table 6 (*+Sub.*) |

- *Experiment 1 (old vs. new, Table 5):* configuration 1 vs. configuration 5.
- *Experiment 2 (ablation, Table 6):* configurations 2 → 5, all on the current binary.

Configurations 1 and 2 both use the Euclidean heuristic but are **not** interchangeable.
Configuration 1 lacks the collision tiers, and it also predates implementation changes
(state representation, forward-kinematics caching, edge collision checking) that alter
the search itself: its node counts differ from configuration 2's on most scenarios.

### Reproducing

```bash
bash experiments/comprehensive_experiments_2026/run_all_experiments.sh
```

The wrapper builds the current binary (`/tmp/msr_main_new`, from `cpp_code/`) and the
baseline binary (`/tmp/msr_main_old`, from the source snapshot in `baseline_9d2c70d/`,
see its README). It then runs `experiment_runner.py`, which needs both binaries.

> **Before a fresh run**, move the shipped `results/` directory aside. The runner appends
> to `results/raw_results.csv` and computes medians over every row it finds there, so
> new runs would otherwise be mixed with the pre-computed ones.

This takes several hours (some 75-link scenarios run up to 5 minutes each, across multiple configurations). Results are written incrementally to `results/`.

> **Node counts of hierarchical runs (configuration 5).** With subgoal decomposition the
> planner runs one A\* episode per subgoal and prints a `- Nodes expanded:` line per
> episode. That includes episodes that fail and are then discarded when adaptive
> refinement backtracks. The `nodes_expanded:` value in its final RESULT block sums only
> the episodes kept in the final plan. The runner now records the **sum over all
> episodes**, i.e. the total search effort (`COUNT_ALL_EPISODES = True` in
> `experiment_runner.py`).
>
> The pre-computed results below were produced with the original parsing, which kept the
> **last episode only**. This affects only multi-episode configuration-5 runs; costs,
> runtimes and all other configurations are unaffected. In the Table 5 scenarios it
> changes three entries, none of which involves backtracking:
> - 30-link wall, w=3: 24 recorded, 762 total
> - 30-link wall, w=1: 977 recorded, 1,315 total
> - 35 links, 1 obstacle, w=3: 28 recorded, 29 total
>
> Set `COUNT_ALL_EPISODES = False` to regenerate the pre-computed files exactly.

### Pre-computed Results

The `results/` directory contains our pre-computed results:
- `summary.csv` — Median metrics (cost, nodes, runtime, memory) per scenario/config
- `raw_results.csv` — All individual runs (3 repetitions per config)
- `comparison_tables.txt` — Formatted comparison tables

---

## Experiment 1b: Flat vs. Hierarchical Search (Table 3)

**Directory:** `experiments/table3_flat_vs_hierarchical/`

The 50-link, two-barrier scenario shown in the hierarchical-decomposition figure
(`scenarios/scenario_50links_2barriers.json`). It compares flat search (configuration
`4_new_+lazy`) with hierarchical decomposition (configuration `5_new_full`) at
w ∈ {1, 3, 10}. The script reuses the comprehensive suite's runner, so overrides,
timeout and parsing are identical.

```bash
./compile_cpp.sh && cp cpp_code/build/examples/msr_main /tmp/msr_main_new
cd experiments/table3_flat_vs_hierarchical
python3 run_table3.py --binary /tmp/msr_main_new
```

About 15 minutes, dominated by the flat runs, which run until they fail. Two settings
differ from the comprehensive suite, and both affect only those expected-to-fail flat
runs:
- The memory cap is 16,000 MB, the RAM of the machine the paper's experiments ran on,
  instead of a nominal 25,000 MB that machine could not reach. Flat runs execute one at
  a time so the cap fits in RAM.
- There is 1 repetition, since the planner is deterministic.

The pre-computed results of this experiment were measured on a different, faster machine
(11th-gen Intel Core i7-1165G7) than the other experiments; the planner runs roughly
4.5–5 times faster on it. Their runtimes are therefore not comparable with those of the
other tables, while node counts and costs are. At w = 10 the hierarchical node count
varies between runs (1.29–1.37M), because two attempts at the final segment are cut off
by the 15 s segment timeout before adaptive refinement succeeds.

### Pre-computed Results

- `results/table3.txt` — Table 3 layout
- `results/summary.csv`, `results/raw_results.csv` — Same format as Experiment 1
- `results/run_info.json` — Binary and scenario checksums, machine, all overrides
- `outputs/*.txt.gz` — Full planner output of every run, including each solution's actions and states

---

## Experiment 2: Sampling-Based Baseline Comparison (Sec. 8, "Robustness and baselines", and Appendix F)

**Directory:** `experiments/rrt_benchmark/`

This experiment runs a discrete RRT planner (adapted for the MSR action space) on all scenarios solved by the baseline A\* planner, demonstrating that sampling-based planning is ineffective on this problem.

### Reproducing

From the repository root:

```bash
python3 experiments/rrt_benchmark/run_rrt_benchmark.py
```

Each scenario has a 5-minute timeout. The full run takes up to 50 minutes (most 35+ link scenarios timeout). Results are saved to `experiments/rrt_benchmark/results/rrt_benchmark_results.json`.

**Note:** The RRT planner uses the Python implementation. No C++ build is needed for this experiment.

### Pre-computed Results

`results/rrt_benchmark_results.json` contains per-scenario outcomes (solved/timeout/OOM, actions, cost, runtime) alongside the A\* baseline numbers for comparison.

---

## Experiment 3: Randomized Scenario Evaluation (Sec. 8, "Robustness and baselines", and Appendix F)

**Directory:** `experiments/randomized_benchmark/`

This experiment evaluates the full planner on 45 randomly generated scenarios (15 each for 20, 40, and 60 links) with 2–8 obstacles at seeded pseudo-random positions.

### Regenerating Scenarios

The scenarios are already provided. The 40- and 60-link sets can be regenerated exactly:

```bash
cd experiments/randomized_benchmark
python3 generate_scenarios.py --links 40
python3 generate_scenarios.py --links 60
```

The shipped 20-link set (`rand20_*.json`) was produced by an earlier version of the generator
and is **not** reproduced by it. Running `generate_scenarios.py` with its default of 20 links
writes a different 20-link set under the prefix `rand_`, and leaves the shipped files untouched.

### Reproducing

From the repository root, build the C++ planner first (`./compile_cpp.sh`), then:

```bash
cd experiments/randomized_benchmark

# 20-link scenarios (prefix: rand20, the default)
python3 run_benchmark.py

# 40-link scenarios
python3 run_benchmark.py --scenario-prefix rand40

# 60-link scenarios
python3 run_benchmark.py --scenario-prefix rand60
```

Each set takes 10–30 minutes depending on difficulty. Results are saved as CSV files in `results/`.

### Pre-computed Results

- `results/rand20_benchmark.csv` — 20-link results (scenario names in this file use the earlier prefix `rand_`)
- `results/rand40_benchmark.csv` — 40-link results
- `results/rand60_benchmark.csv` — 60-link results

---

## Running a Single Scenario

To run the C++ planner on any scenario JSON file:

```bash
cpp_code/build/examples/msr_main path/to/scenario.json
```

To run the Python planner (including the RRT planner):

```bash
python3 -m python_code.run path/to/scenario_dir scenario_file.json
```

To use the RRT planner, set `"planner": "RRT"` and `"use_cpp": false` in the scenario JSON.

---

## Scenario File Format

Each scenario is a JSON file specifying:
- **Robot**: number of links, geometry parameters, base position/orientation
- **Goal**: target position, orientation, and tolerances
- **Environment**: workspace bounds, clearance, obstacle list
- **Run parameters**: planner type, A\* weight, heuristic, timeout, etc.

Default values for omitted fields are loaded from `Motion_Planning_Parameters.json`.
