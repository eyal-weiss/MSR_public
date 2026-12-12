#ifndef PROFILER_HPP
#define PROFILER_HPP

#include <chrono>
#include <string>
#include <map>
#include <vector>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <iomanip>

class Profiler {
public:
    struct FunctionStats {
        int calls = 0;
        double total_time = 0.0;  // in seconds
        std::string name;

        double avg_time() const {
            return calls > 0 ? total_time / calls : 0.0;
        }
    };

private:
    static std::map<std::string, FunctionStats> function_stats;
    static bool enabled;

public:
    static void enable() { enabled = true; }
    static void disable() { enabled = false; }
    static bool is_enabled() { return enabled; }

    static void record(const std::string& function_name, double time_seconds) {
        if (!enabled) return;

        auto& stats = function_stats[function_name];
        stats.name = function_name;
        stats.calls++;
        stats.total_time += time_seconds;
    }

    static void reset() {
        function_stats.clear();
    }

    static const std::map<std::string, FunctionStats>& get_stats() {
        return function_stats;
    }

    static void save_to_file(const std::string& filename) {
        std::ofstream file(filename);
        if (!file.is_open()) {
            std::cerr << "Failed to open profiling output file: " << filename << std::endl;
            return;
        }

        // Write header
        file << "Function,Calls,TotalTime(s),AvgTime(ms),Percentage(%)\n";

        // Calculate total time
        double total_time = 0.0;
        for (const auto& pair : function_stats) {
            total_time += pair.second.total_time;
        }

        // Sort by total time (descending)
        std::vector<std::pair<std::string, FunctionStats>> sorted_stats(
            function_stats.begin(), function_stats.end()
        );
        std::sort(sorted_stats.begin(), sorted_stats.end(),
            [](const auto& a, const auto& b) {
                return a.second.total_time > b.second.total_time;
            });

        // Write data
        for (const auto& pair : sorted_stats) {
            const auto& stats = pair.second;
            double percentage = total_time > 0 ? (stats.total_time / total_time) * 100.0 : 0.0;

            file << stats.name << ","
                 << stats.calls << ","
                 << std::fixed << std::setprecision(6) << stats.total_time << ","
                 << std::fixed << std::setprecision(3) << (stats.avg_time() * 1000.0) << ","
                 << std::fixed << std::setprecision(2) << percentage << "\n";
        }

        file.close();
        std::cout << "Profiling results saved to: " << filename << std::endl;
    }

    static void print_stats() {
        std::cout << "\n=== PROFILING RESULTS ===" << std::endl;
        std::cout << std::left << std::setw(40) << "Function"
                  << std::right << std::setw(10) << "Calls"
                  << std::setw(15) << "Total(s)"
                  << std::setw(15) << "Avg(ms)" << std::endl;
        std::cout << std::string(80, '-') << std::endl;

        // Sort by total time
        std::vector<std::pair<std::string, FunctionStats>> sorted_stats(
            function_stats.begin(), function_stats.end()
        );
        std::sort(sorted_stats.begin(), sorted_stats.end(),
            [](const auto& a, const auto& b) {
                return a.second.total_time > b.second.total_time;
            });

        for (const auto& pair : sorted_stats) {
            const auto& stats = pair.second;
            std::cout << std::left << std::setw(40) << stats.name
                      << std::right << std::setw(10) << stats.calls
                      << std::setw(15) << std::fixed << std::setprecision(6) << stats.total_time
                      << std::setw(15) << std::fixed << std::setprecision(3) << (stats.avg_time() * 1000.0)
                      << std::endl;
        }
        std::cout << "=== END PROFILING RESULTS ===" << std::endl;
    }
};

// Timer class for RAII-style profiling
class ScopedTimer {
private:
    std::string function_name;
    std::chrono::high_resolution_clock::time_point start_time;

public:
    ScopedTimer(const std::string& name)
        : function_name(name), start_time(std::chrono::high_resolution_clock::now()) {}

    ~ScopedTimer() {
        if (Profiler::is_enabled()) {
            auto end_time = std::chrono::high_resolution_clock::now();
            std::chrono::duration<double> elapsed = end_time - start_time;
            Profiler::record(function_name, elapsed.count());
        }
    }
};

// Macro for easy profiling
#define PROFILE_FUNCTION() ScopedTimer _profiler_timer(__FUNCTION__)
#define PROFILE_SCOPE(name) ScopedTimer _profiler_timer_##__LINE__(name)

// Initialize static members
std::map<std::string, Profiler::FunctionStats> Profiler::function_stats;
bool Profiler::enabled = false;

#endif // PROFILER_HPP
