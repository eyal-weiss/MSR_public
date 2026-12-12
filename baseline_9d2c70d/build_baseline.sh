#!/bin/bash
# ==========================================================================
# Build the BASELINE planner binary (configuration 1_old_baseline)
# ==========================================================================
# The sources in this directory are a snapshot of commit 9d2c70d
# (`git archive 9d2c70d cpp_code compile_cpp.sh`; README.md lists the two
# differences, neither in the planner), i.e. the planner as it was
# before any of the paper's interventions. This is the planner behind the
# *Baseline* column of the end-to-end comparison table (Table 5).
#
# The snapshot is copied to a temporary directory, the same three portability
# patches that run_all_experiments.sh has always applied are applied to that
# copy (the snapshot itself is never modified), and the binary is built there.
#
# Usage: bash build_baseline.sh [OUTPUT_BINARY]      (default: /tmp/msr_main_old)
# ==========================================================================

set -e

SNAPSHOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUTPUT_BINARY="${1:-/tmp/msr_main_old}"
BUILD_COPY="$(mktemp -d /tmp/msr_baseline_build_XXXXXX)"

cleanup() { rm -rf "$BUILD_COPY" 2>/dev/null || true; }
trap cleanup EXIT

cp -r "$SNAPSHOT_DIR/cpp_code" "$SNAPSHOT_DIR/compile_cpp.sh" "$BUILD_COPY/"
cd "$BUILD_COPY"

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
    echo "ERROR: baseline binary not found after compilation"
    exit 1
fi

cp cpp_code/build/examples/msr_main "$OUTPUT_BINARY"
chmod +x "$OUTPUT_BINARY"
echo "BASELINE binary ready: $OUTPUT_BINARY"
