# Baseline planner (commit `9d2c70d`)

This directory holds the planner **as it was before any of the paper's interventions**.
It is a snapshot of commit `9d2c70d`, produced with
`git archive 9d2c70d cpp_code compile_cpp.sh`, with two changes that do not touch the
planner: four compiled test executables under `cpp_code/tests/` are left out, and an
absolute scenario path in two test programs (`cpp_code/tests/run.cpp` and
`cpp_code/tests/test_collision_comparison.cpp`) is replaced by a relative one. It backs
configuration `1_old_baseline`, which is the **Baseline** column of the end-to-end
comparison table (Table 5) and of the extended 12-scenario version of that table (Table 7).

This planner is A\* with the Euclidean heuristic and eager collision checking, with no
collision-detection tiers, no lazy evaluation and no subgoal decomposition. It also
predates later implementation changes to state representation, forward-kinematics
caching and edge collision checking. That is why its node counts differ from those of
configuration `2_new_euclidean` (the ablation's starting point, on the current binary),
even though both use the Euclidean heuristic.

## Build

```bash
bash baseline_9d2c70d/build_baseline.sh /tmp/msr_main_old
```

The script builds from a temporary copy. It applies three portability patches to that
copy, and the files in this directory are never modified. The patches are a missing `#include <tuple>`,
an unused C++20 `#include <stop_token>`, and missing pthread linking. They are the same
patches the original experiment wrapper applied when it built this commit from git
history. `run_all_experiments.sh` calls this script automatically.
