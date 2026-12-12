#!/bin/bash
# ==========================================================================
# MSR Comprehensive Experiment Suite — Master Launcher
# ==========================================================================
# Runs two experiments non-stop:
#   Experiment 1: Old planner (commit 9d2c70d) vs New planner (HEAD)
#   Experiment 2: Ablation study (progressive feature addition)
#
# This script:
#   1. Builds the NEW binary from current HEAD
#   2. Builds the OLD binary from the baseline commit: from the source snapshot
#      in baseline_9d2c70d/ when present (release archives), otherwise via
#      git worktree (development repository with full history)
#   3. Copies all scenario files to the experiment directory
#   4. Launches the Python experiment runner
#
# Usage: bash run_all_experiments.sh
#   Run from any directory — paths are resolved automatically.
#   The script is fully non-interactive (no prompts, no confirmations).
# ==========================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
OLD_COMMIT="9d2c70d"
WORKTREE_DIR="/tmp/msr_old_worktree_$$"
# Source snapshot of OLD_COMMIT shipped with release archives (no git history).
# Set USE_BASELINE_SNAPSHOT=0 to force the git-worktree build instead.
BASELINE_SNAPSHOT_DIR="$WORKSPACE_DIR/baseline_$OLD_COMMIT"
USE_BASELINE_SNAPSHOT="${USE_BASELINE_SNAPSHOT:-1}"

# Cleanup worktree on exit (success or failure)
cleanup() {
    if [ -d "$WORKTREE_DIR" ]; then
        git -C "$WORKSPACE_DIR" worktree remove "$WORKTREE_DIR" --force 2>/dev/null || true
        rm -rf "$WORKTREE_DIR" 2>/dev/null || true
    fi
}
trap cleanup EXIT

echo "=========================================================================="
echo "MSR Comprehensive Experiment Suite"
echo "=========================================================================="
echo "Workspace:      $WORKSPACE_DIR"
echo "Experiment dir: $SCRIPT_DIR"
echo "Old commit:     $OLD_COMMIT"
echo "Started at:     $(date)"
echo "=========================================================================="

# -------------------------------------------------------
# Phase 1: Build NEW binary from current HEAD
# -------------------------------------------------------
echo ""
echo "[Phase 1/4] Building NEW binary (current HEAD)..."
cd "$WORKSPACE_DIR"
bash compile_cpp.sh

if [ ! -f "cpp_code/build/examples/msr_main" ]; then
    echo "ERROR: NEW binary not found after compilation"
    exit 1
fi

cp cpp_code/build/examples/msr_main /tmp/msr_main_new
chmod +x /tmp/msr_main_new
echo "NEW binary ready: /tmp/msr_main_new"

# -------------------------------------------------------
# Phase 2: Build OLD binary from baseline commit
# -------------------------------------------------------
echo ""
echo "[Phase 2/4] Building OLD binary (commit $OLD_COMMIT)..."

if [ "$USE_BASELINE_SNAPSHOT" = "1" ] && [ -f "$BASELINE_SNAPSHOT_DIR/build_baseline.sh" ]; then
    echo "  Using source snapshot: $BASELINE_SNAPSHOT_DIR"
    bash "$BASELINE_SNAPSHOT_DIR/build_baseline.sh" /tmp/msr_main_old
else
# Create a worktree at the old commit (doesn't touch working directory)
git -C "$WORKSPACE_DIR" worktree remove "$WORKTREE_DIR" --force 2>/dev/null || true
rm -rf "$WORKTREE_DIR" 2>/dev/null || true
git -C "$WORKSPACE_DIR" worktree add "$WORKTREE_DIR" "$OLD_COMMIT" --detach

cd "$WORKTREE_DIR"

# Patch: old code has minor portability issues with this compiler
# 1. Missing #include <tuple> in header
HEADER_FILE="cpp_code/include/msr_kinematic_model.hpp"
if ! grep -q '#include <tuple>' "$HEADER_FILE"; then
    sed -i '/#include <array>/a #include <tuple>' "$HEADER_FILE"
    echo "  Patched $HEADER_FILE: added #include <tuple>"
fi
# 2. Unused #include <stop_token> (C++20, not available on GCC 9)
MAIN_FILE="cpp_code/src/main.cpp"
if grep -q '#include <stop_token>' "$MAIN_FILE"; then
    sed -i '/#include <stop_token>/d' "$MAIN_FILE"
    echo "  Patched $MAIN_FILE: removed unused #include <stop_token>"
fi
# 3. Missing pthread linking in old examples/CMakeLists.txt
EXAMPLES_CMAKE="cpp_code/examples/CMakeLists.txt"
if ! grep -q 'Threads::Threads' "$EXAMPLES_CMAKE"; then
    sed -i 's/target_link_libraries(msr_main msr_cpp)/find_package(Threads REQUIRED)\ntarget_link_libraries(msr_main msr_cpp Threads::Threads)/' "$EXAMPLES_CMAKE"
    echo "  Patched $EXAMPLES_CMAKE: added pthread linking"
fi

bash compile_cpp.sh

if [ ! -f "cpp_code/build/examples/msr_main" ]; then
    echo "ERROR: OLD binary not found after compilation"
    exit 1
fi

cp cpp_code/build/examples/msr_main /tmp/msr_main_old
chmod +x /tmp/msr_main_old
echo "OLD binary ready: /tmp/msr_main_old"

# Clean up worktree immediately (don't wait for trap)
cd "$WORKSPACE_DIR"
git -C "$WORKSPACE_DIR" worktree remove "$WORKTREE_DIR" --force 2>/dev/null || true
fi

# -------------------------------------------------------
# Phase 3: Prepare scenario files
# -------------------------------------------------------
echo ""
echo "[Phase 3/4] Preparing scenario files..."
SCENARIO_DIR="$SCRIPT_DIR/scenarios"
mkdir -p "$SCENARIO_DIR"

# Copy comprehensive benchmark scenarios (19 files)
COMP_BENCH="$WORKSPACE_DIR/experiments/comprehensive_benchmark/scenarios"
if [ -d "$COMP_BENCH" ]; then
    cp "$COMP_BENCH"/*.json "$SCENARIO_DIR/"
    echo "  Copied comprehensive benchmark scenarios"
else
    echo "WARNING: Comprehensive benchmark scenarios not found at $COMP_BENCH"
fi

# Copy paper-specific scenarios (2 files)
PAPER_BENCH="$WORKSPACE_DIR/experiments/paper_benchmark_scenarios"
if [ -d "$PAPER_BENCH" ]; then
    for f in "C_test_wall_oa_w3.json" "test_multi_obstacle_subgoals.json"; do
        if [ -f "$PAPER_BENCH/$f" ]; then
            cp "$PAPER_BENCH/$f" "$SCENARIO_DIR/"
            echo "  Copied paper scenario: $f"
        fi
    done
else
    echo "WARNING: Paper benchmark scenarios not found at $PAPER_BENCH"
fi

# Copy Scenarios/ test files (MSR_Kinematic_Model only, excluding duplicates)
# Excluded: non-Kinematic types (test4, test7, test13, test15, test15_PartialAbstraction,
#   test23, test25, test27, test10_Partial_Abstraction, test_actuator_only, test_simple_actuator)
# Excluded duplicates: test10_Kinematic_Model (=test10), test_wall_euclidean/test_wall_oa (=test_wall)
SCENARIOS_SRC="$WORKSPACE_DIR/Scenarios"
if [ -d "$SCENARIOS_SRC" ]; then
    KINEMATIC_FILES=(
        test1.json test2.json test3.json test5.json test6.json
        test8.json test9.json test10.json test11.json test12.json
        test14.json test15_Kinematic_Model.json
        test17.json test18.json test19.json test20.json test21.json
        test22.json test24.json test26.json test28.json test29.json
        test_wall.json
    )
    COPIED=0
    for f in "${KINEMATIC_FILES[@]}"; do
        if [ -f "$SCENARIOS_SRC/$f" ]; then
            cp "$SCENARIOS_SRC/$f" "$SCENARIO_DIR/"
            COPIED=$((COPIED + 1))
        else
            echo "  WARNING: Expected scenario not found: $f"
        fi
    done
    echo "  Copied $COPIED test scenarios from Scenarios/"
else
    echo "WARNING: Scenarios directory not found at $SCENARIOS_SRC"
fi

NUM_SCENARIOS=$(ls "$SCENARIO_DIR"/*.json 2>/dev/null | wc -l)
echo "  Total scenarios: $NUM_SCENARIOS"

if [ "$NUM_SCENARIOS" -eq 0 ]; then
    echo "ERROR: No scenario files found!"
    exit 1
fi

# -------------------------------------------------------
# Phase 4: Run experiments
# -------------------------------------------------------
echo ""
echo "[Phase 4/4] Launching experiment runner..."
echo "=========================================================================="
python3 "$SCRIPT_DIR/experiment_runner.py"

echo ""
echo "=========================================================================="
echo "ALL EXPERIMENTS COMPLETED"
echo "Finished at: $(date)"
echo "Results:     $SCRIPT_DIR/results/"
echo "  raw_results.csv  — All individual runs"
echo "  summary.csv      — Median across repetitions"
echo "=========================================================================="
