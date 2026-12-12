# Start here

This repository holds the source code, the scenarios, the scripts that run the experiments
and their pre-computed results for the
paper *"A Principled Methodology for Motion Planning of Novel Robots: A Case Study
on the Multi-Stable Robot."* Table and section numbers below follow the arXiv version
of the paper.

Everything needed to build the planner and to check the reported numbers is in this
repository. Apart from the Python packages listed below, nothing is downloaded.

## Where to start

| File | Purpose |
|---|---|
| `README.md` | What the software is, prerequisites, how to build and run |
| `REPRODUCE.md` | Step-by-step reproduction of every experiment in the paper |
| `APPENDIX.md` | Implementation details behind the algorithmic contributions |

## Build and smoke test (about 2 minutes)

```bash
./compile_cpp.sh                                   # builds cpp_code/build/examples/msr_main
cpp_code/build/examples/msr_main Scenarios/test1.json
```

Requires a C++17 compiler (GCC 9+ / Clang 10+), CMake 3.10+, Python 3.8+, and
`pip install shapely matplotlib numpy heapdict imageio pandas pyyaml psutil`.

## Mapping paper claims to this repository

| Paper claim | Reproduced by | Pre-computed results |
|---|---|---|
| Table 2 — Euclidean vs. obstacle-aware heuristic (30-link wall) | `Scenarios/test_wall.json` via configs 2 and 3 | `experiments/comprehensive_experiments_2026/results/` |
| Table 3 — flat vs. hierarchical search (50 links, 2 barriers) | `experiments/table3_flat_vs_hierarchical/` (`scenario_50links_2barriers.json`), configs 4 and 5 | `experiments/table3_flat_vs_hierarchical/results/` |
| Table 4 — lazy collision detection throughput | configs 3 and 4 | `experiments/comprehensive_experiments_2026/results/` |
| Tables 5 and 7 — end-to-end baseline vs. full planner | `experiments/comprehensive_experiments_2026/`; the *Baseline* column is config `1_old_baseline` (built from `baseline_9d2c70d/`), the *Full* column is config `5_new_full` | `results/summary.csv`, `results/raw_results.csv` |
| Table 6 — progressive ablation | same run, configs 2 → 5 | `results/comparison_tables.txt` |
| Sec. 8 and Appendix F — randomized environments (87% / 73% / 47%) | `experiments/randomized_benchmark/` | `results/rand20_benchmark.csv`, `rand40_benchmark.csv`, `rand60_benchmark.csv` |
| Sec. 8 and Appendix F — RRT baseline | `experiments/rrt_benchmark/` | `results/rrt_benchmark_results.json` |

Configurations, as defined in
`experiments/comprehensive_experiments_2026/experiment_runner.py`:

1. `1_old_baseline` — the planner before any of the paper's interventions (commit
   `9d2c70d`; Euclidean heuristic, eager collision checking, no collision tiers, no
   subgoals). It is built from the source snapshot in `baseline_9d2c70d/`. This is the
   *Baseline Planner* of Sec. 8 and the **Baseline column of Table 5**.
2. `2_new_euclidean` — current binary: Euclidean heuristic, eager collision checking
   (Tiers 1–2 on), no lazy evaluation, no subgoals. Starting point of the ablation
   (Table 6) and the Euclidean row of Table 2.
3. `3_new_+heuristic` — obstacle-aware heuristic
4. `4_new_+lazy` — obstacle-aware heuristic + lazy collision detection
5. `5_new_full` — the above + subgoal decomposition, adaptive refinement, Laplacian
   smoothing. This is the *Full Planner* as defined in Sec. 8 of the paper.

Table 5 compares configuration 1 with configuration 5 (old vs. new planner). Tables 2, 4
and 6 use configurations 2–5, which are selected by feature flags on the single binary
built from `cpp_code/`. Configurations 1 and 2 are not interchangeable (see
`REPRODUCE.md`).

## A note on `run_all_experiments.sh`

The wrapper builds both binaries the runner needs: the current planner from `cpp_code/`
and the baseline planner from `baseline_9d2c70d/`. Inside a git checkout that still has
commit `9d2c70d`, `USE_BASELINE_SNAPSHOT=0` makes it build the baseline through
`git worktree` instead. Then it launches the runner:

```bash
bash experiments/comprehensive_experiments_2026/run_all_experiments.sh
```

Move the shipped `results/` aside before a fresh run (see `REPRODUCE.md`).

## Determinism

Planner runs are deterministic given a scenario file, as long as no wall-clock limit is
reached (see Appendix H of the paper). Where randomness is used —
randomized scenario generation and the RRT baseline — it is seeded: the `random_seed`
field in the run configuration (default `42`) is threaded through collision detection,
the planner building blocks and the hierarchical planner. Randomized scenarios are
provided pre-generated. The 40- and 60-link sets can be regenerated exactly with
`experiments/randomized_benchmark/generate_scenarios.py`; the 20-link set came from an
earlier version of that script and is provided as files only (see `REPRODUCE.md`).

## Runtimes

- Experiment 1 (comprehensive benchmark): several hours
- Experiment 2 (RRT baseline): up to ~50 minutes; most 35+ link scenarios time out by design
- Experiment 3 (randomized): 10–30 minutes per link-count group

Pre-computed results are included for all of these, so no long run is required to check
the reported numbers.
