# Multi-Stable Robot (MSR) Motion Planning Simulator

Motion planning for multi-stable robots (MSRs) — chain-like robots built from bistable elements with a single internal pneumatic actuator. The planner operates over a discrete configuration space and combines A\*-based search with domain-specific heuristics, lazy collision detection, and hierarchical subgoal decomposition.

Dual C++ (performance) and Python (flexibility) implementations are provided, along with a Tkinter-based GUI for visualization.

## Prerequisites

- C++ compiler with C++17 support (GCC 9+ or Clang 10+)
- CMake 3.10+
- Python 3.8+
- Python packages: `pip install shapely matplotlib numpy heapdict imageio pandas pyyaml psutil`

## Building

```bash
./compile_cpp.sh
```

This produces the executable at `cpp_code/build/examples/msr_main`.

## Running

**GUI mode:**
```bash
./launch_gui.sh
```

**Command line (C++ planner):**
```bash
cpp_code/build/examples/msr_main Scenarios/test1.json
```

**Command line (Python planner):**
```bash
python3 -m python_code.run Scenarios test1.json
```

## Repository Structure

```
cpp_code/               C++ planner (src/, include/, CMakeLists.txt)
baseline_9d2c70d/       Source snapshot of the pre-intervention planner (Table 5 Baseline column)
python_code/            Python planner and GUI
  Algorithms/           A*, MHA*, RRT planners, building blocks, collision detection
  Environment/          Workspace, obstacles
  GUI_Code/             Tkinter GUI tabs
Scenarios/              Sample scenario files (JSON)
experiments/            Experiment scripts, scenarios, and pre-computed results
  comprehensive_experiments_2026/   Paper benchmark (Tables 2, 4, 5, 6 & 7)
  table3_flat_vs_hierarchical/      Flat vs. hierarchical search (Table 3)
  rrt_benchmark/                    Sampling-based baseline comparison
  randomized_benchmark/             Random scenario evaluation
tests/                  Verification tests (Python vs. C++: forward kinematics, link geometry)
scripts/plotting/       Plot helpers used by the GUI
Motion_Planning_Parameters.json   Default planner configuration
```

## Reproducing Experiments

See [REPRODUCE.md](REPRODUCE.md) for step-by-step instructions to reproduce all experiments reported in the paper.
[START_HERE.md](START_HERE.md) maps each reported result to the script and result file behind it, and
[APPENDIX.md](APPENDIX.md) gives implementation details.

## Tests

```bash
python3 tests/run_all_tests.py --type verification --scenarios Scenarios/test1.json --num-configs 300
```

This compares the Python and C++ implementations of forward kinematics and of the link geometry on
random configurations. The first run compiles two small C++ test programs. Without `--num-configs`
each test uses 10,000 configurations, which can exceed the runner's limit of 5 minutes per test.

## Paper

Eyal Weiss, Yoav Harpaz, Lior Salem and Oren Salzman. *A Principled Methodology for Motion Planning of
Novel Robots: A Case Study on the Multi-Stable Robot.* 2026. [arXiv:2612.03681](https://arxiv.org/abs/2612.03681)

Citation data is in [CITATION.cff](CITATION.cff).

## Notes

- Developed and tested on Linux. On Windows the GUI's "Run in external terminal" launcher is untested.
- GUI: three features (the Batch Run tab, the Profiling tab and the "Update scenarios" button) depend on
  helper scripts that this release does not include.
- Debugging is opt-in: the `--debug` flag and the GUI's Debug button attach `debugpy`, which then listens
  on localhost port 5678 (only when `debugpy` is installed). Nothing else in this repository opens a
  network port.
- A collision-grid cache is a pickle file, and the Python planner reads one when its path is passed on
  the command line. Load only cache files you created with this software.
- Running the experiments creates temporary files, including compiled planner binaries, under `/tmp`.
- AI coding agents: follow [AGENTS.md](AGENTS.md).

## License

MIT. See [LICENSE](LICENSE).
