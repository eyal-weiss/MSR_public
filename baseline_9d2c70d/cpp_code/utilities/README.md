# Utilities Directory

This directory contains utility and development tools that are not part of the core MSR codebase.

## Contents

### profiler.hpp
A lightweight C++ profiling utility for performance measurement during development.

**Usage:**
```cpp
#include "../utilities/profiler.hpp"

// Enable profiling
Profiler::enable();

// Profile a function
void myFunction() {
    PROFILE_FUNCTION();
    // ... function code ...
}

// Profile a specific scope
{
    PROFILE_SCOPE("custom_operation");
    // ... code to profile ...
}

// Print or save results
Profiler::print_stats();
Profiler::save_to_file("profiling_results.csv");
```

**Features:**
- RAII-based scoped timing with `ScopedTimer`
- Convenient macros: `PROFILE_FUNCTION()` and `PROFILE_SCOPE(name)`
- Aggregated statistics (calls, total time, average time)
- CSV export for analysis
- Enable/disable at runtime with zero overhead when disabled

**Note:** This is a development tool and should not be included in production builds. For production profiling, use system profilers like `perf`, `callgrind`, or `gprof` as documented in the profiling guides.
