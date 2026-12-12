#include "motion_planner.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <vector>
#include <string>
#include <chrono>

/**
 * A* Comparison Test Binary
 *
 * Tests A* from a given start configuration to the goal defined in the scenario file.
 * Captures detailed expansion data (state, f-value, g-value, h-value, parent, action) via callback.
 *
 * Usage:
 *   astar_comparison_test <scenario_file> <start_config> <max_expansions> <output_json>
 *
 * Example:
 *   astar_comparison_test test.json "C C E BR BL" 100 output.json
 */

// Struct to store expansion details
struct ExpansionData {
    std::string state;
    double f_value;
    double g_value;
    double h_value;
    std::string parent_state;
    std::string action;
};

// Helper function to convert compact state to string representation
std::string stateToString(const CompactState_MSR& compact_state) {
    // Reconstruct robot from compact state
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(compact_state);
    
    std::ostringstream oss;
    const auto& config = robot.get_link_states();
    oss << "[";
    for (size_t i = 0; i < config.size(); ++i) {
        if (i > 0) oss << ", ";
        oss << "'" << config[i] << "'";
    }
    oss << "] @act=" << robot.actuator.current_link;
    oss << " orient=" << (robot.actuator.is_oriented_right ? "R" : "L");
    return oss.str();
}

// Helper function to escape JSON strings
std::string escapeJson(const std::string& s) {
    std::ostringstream o;
    for (char c : s) {
        switch (c) {
            case '"': o << "\\\""; break;
            case '\\': o << "\\\\"; break;
            case '\b': o << "\\b"; break;
            case '\f': o << "\\f"; break;
            case '\n': o << "\\n"; break;
            case '\r': o << "\\r"; break;
            case '\t': o << "\\t"; break;
            default:
                o << c;
        }
    }
    return o.str();
}

int main(int argc, char* argv[]) {
    if (argc < 5) {
        std::cerr << "Usage: " << argv[0] << " <scenario_file> <start_config> <max_expansions> <output_json>" << std::endl;
        return 1;
    }

    std::string scenario_file = argv[1];
    std::string start_str = argv[2];
    int max_expansions = std::stoi(argv[3]);
    std::string output_file = argv[4];

    // Parse start config
    std::vector<std::string> start_config;
    std::istringstream start_iss(start_str);
    std::string token;
    while (start_iss >> token) {
        start_config.push_back(token);
    }

    // Load scenario
    std::ifstream file(scenario_file);
    if (!file.is_open()) {
        std::cerr << "Error: Could not open scenario file: " << scenario_file << std::endl;
        return 1;
    }

    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string json_str = buffer.str();

    auto config = MotionPlannerConfig::fromJsonString(json_str);

    // Override max_nodes for expansion limit
    config.max_nodes = max_expansions;

    // Create planner with the scenario's goal
    MotionPlannerMSR planner(config);

    // Set start configuration
    MSR_Kinematic_Model start_robot = planner.getInitialRobot();
    start_robot.set_link_states(start_config);
    start_robot.forward_kinematics();
    planner.setInitialRobot(start_robot);

    // Storage for expansions
    std::vector<ExpansionData> expansions;

    // Set expansion callback to capture data
    planner.setExpansionCallback(
        [&expansions, &planner](const Node<CompactState_MSR, Actions_MSR>& node, double f_val, double g_val, double h_val) {
            ExpansionData data;
            data.state = stateToString(node.state);
            data.f_value = f_val;
            data.g_value = g_val;
            data.h_value = h_val;

            // Get parent state if available
            if (node.parent) {
                data.parent_state = stateToString(node.parent->state);
            } else {
                data.parent_state = "None";
            }

            // Get action string
            data.action = planner.actionToString(node.action);

            expansions.push_back(data);
        }
    );

    // Run planner
    auto start_time = std::chrono::high_resolution_clock::now();
    auto result = planner.solve();
    auto end_time = std::chrono::high_resolution_clock::now();

    double planning_time = std::chrono::duration<double, std::milli>(end_time - start_time).count();

    // Get results
    int total_expansions = planner.getExpandedNodes();
    bool path_found = (result != nullptr);

    // Write output JSON
    std::ofstream out(output_file);
    if (!out) {
        std::cerr << "Error: Could not open output file: " << output_file << std::endl;
        return 1;
    }

    out.setf(std::ios::fixed);
    out << std::setprecision(6);

    out << "{\n";
    out << "  \"expansions\": [\n";

    // Output each expansion
    for (size_t i = 0; i < expansions.size(); ++i) {
        const auto& exp = expansions[i];
        out << "    {\n";
        out << "      \"state\": \"" << escapeJson(exp.state) << "\",\n";
        out << "      \"f_value\": " << exp.f_value << ",\n";
        out << "      \"g_value\": " << exp.g_value << ",\n";
        out << "      \"h_value\": " << exp.h_value << ",\n";
        out << "      \"parent_state\": ";
        if (exp.parent_state == "None") {
            out << "null";
        } else {
            out << "\"" << escapeJson(exp.parent_state) << "\"";
        }
        out << ",\n";
        out << "      \"action\": \"" << escapeJson(exp.action) << "\"\n";
        out << "    }";
        if (i < expansions.size() - 1) {
            out << ",";
        }
        out << "\n";
    }

    out << "  ],\n";
    out << "  \"total_expansions\": " << total_expansions << ",\n";
    out << "  \"path_found\": " << (path_found ? "true" : "false") << ",\n";
    out << "  \"planning_time\": " << planning_time << "\n";
    out << "}\n";

    out.close();

    return 0;
}
