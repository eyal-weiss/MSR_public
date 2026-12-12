#include "motion_planner.hpp"
#include "building_blocks.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <vector>
#include <string>
#include <cmath>

/**
 * Forward Kinematics Comparison Test Binary
 *
 * Computes forward kinematics for a given configuration and outputs detailed results.
 *
 * Usage:
 *   fk_comparison_test <scenario_file> <config> <output_json>
 *
 * Example:
 *   fk_comparison_test test.json "C C E BR BL" output.json
 */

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
            default: o << c;
        }
    }
    return o.str();
}

int main(int argc, char* argv[]) {
    if (argc < 4) {
        std::cerr << "Usage: " << argv[0] << " <scenario_file> <config> <output_json>" << std::endl;
        return 1;
    }

    std::string scenario_file = argv[1];
    std::string config_str = argv[2];
    std::string output_file = argv[3];

    // Parse configuration
    std::vector<std::string> config;
    std::istringstream config_iss(config_str);
    std::string token;
    while (config_iss >> token) {
        config.push_back(token);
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

    auto scenario_config = MotionPlannerConfig::fromJsonString(json_str);

    // Create robot
    MSR_Kinematic_Model robot(scenario_config);

    // Set configuration
    try {
        robot.set_link_states(config);
    } catch (const std::exception& e) {
        std::cerr << "Error setting link states: " << e.what() << std::endl;
        return 1;
    }

    // Compute forward kinematics
    auto [end_pos, transform, all_positions] = robot.forward_kinematics();

    // Extract orientation (first column of rotation matrix)
    std::array<double, 3> end_orient = {
        transform[0][0],
        transform[1][0],
        transform[2][0]
    };

    // Get goal from scenario
    std::array<double, 3> goal_position = scenario_config.goal_position;
    std::array<double, 3> goal_orientation = scenario_config.goal_orientation;

    // Calculate distances
    double dx = end_pos[0] - goal_position[0];
    double dy = end_pos[1] - goal_position[1];
    double dz = end_pos[2] - goal_position[2];
    double euclidean_dist = std::sqrt(dx*dx + dy*dy + dz*dz);

    // Calculate angular distance
    double dot = end_orient[0]*goal_orientation[0] + end_orient[1]*goal_orientation[1] + end_orient[2]*goal_orientation[2];
    double mag1 = std::sqrt(end_orient[0]*end_orient[0] + end_orient[1]*end_orient[1] + end_orient[2]*end_orient[2]);
    double mag2 = std::sqrt(goal_orientation[0]*goal_orientation[0] + goal_orientation[1]*goal_orientation[1] + goal_orientation[2]*goal_orientation[2]);
    double cos_angle = dot / (mag1 * mag2);
    cos_angle = std::max(-1.0, std::min(1.0, cos_angle));
    double angular_dist = std::acos(cos_angle);

    // Calculate heuristic components (matching BuildingBlocks::heuristic)
    // Use static MSR parameters that were initialized when robot was created
    double length_of_extension = 2 * MSR_Kinematic_Model::ldyn;
    double bend_angle = MSR_Kinematic_Model::bent_link_angle;
    double inv_length_of_extension = (length_of_extension != 0.0) ? (1.0 / length_of_extension) : (1.0 / 100.0);
    double inv_bend_angle = (bend_angle != 0.0) ? (1.0 / bend_angle) : (1.0 / (M_PI / 2.0));

    double min_num_bends = std::round(std::abs(angular_dist) * inv_bend_angle * 10.0) / 10.0;
    double min_extensions = std::round(euclidean_dist * inv_length_of_extension * 10.0) / 10.0;
    double h_value = (min_num_bends + min_extensions) * 2.0;

    // Write results to JSON
    std::ofstream out(output_file);
    if (!out.is_open()) {
        std::cerr << "Error: Could not open output file: " << output_file << std::endl;
        return 1;
    }

    out << std::fixed << std::setprecision(15);
    out << "{\n";
    out << "  \"end_position\": [" << end_pos[0] << ", " << end_pos[1] << ", " << end_pos[2] << "],\n";
    out << "  \"end_orientation\": [" << end_orient[0] << ", " << end_orient[1] << ", " << end_orient[2] << "],\n";
    out << "  \"euclidean_dist\": " << euclidean_dist << ",\n";
    out << "  \"angular_dist\": " << angular_dist << ",\n";
    out << "  \"min_bends\": " << min_num_bends << ",\n";
    out << "  \"min_extensions\": " << min_extensions << ",\n";
    out << "  \"h_value\": " << h_value << "\n";
    out << "}\n";

    out.close();

    return 0;
}
