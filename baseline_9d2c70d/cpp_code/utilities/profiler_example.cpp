/**
 * Example usage of the profiler utility
 *
 * To compile and run:
 *   g++ -std=c++17 -I../include profiler_example.cpp -o profiler_example
 *   ./profiler_example
 */

#include "profiler.hpp"
#include <iostream>
#include <thread>
#include <chrono>

void fast_function() {
    PROFILE_FUNCTION();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
}

void slow_function() {
    PROFILE_FUNCTION();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
}

void nested_function() {
    PROFILE_FUNCTION();

    {
        PROFILE_SCOPE("inner_operation");
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    fast_function();
}

int main() {
    std::cout << "Profiler Example\n";
    std::cout << "================\n\n";

    // Enable profiling
    Profiler::enable();

    // Run some functions multiple times
    for (int i = 0; i < 10; ++i) {
        fast_function();
    }

    for (int i = 0; i < 5; ++i) {
        slow_function();
    }

    for (int i = 0; i < 3; ++i) {
        nested_function();
    }

    // Print results to console
    Profiler::print_stats();

    // Save results to file
    Profiler::save_to_file("profiler_results.csv");

    std::cout << "\nProfiling complete!\n";
    return 0;
}
