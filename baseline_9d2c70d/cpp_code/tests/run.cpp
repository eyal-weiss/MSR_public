#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include "motion_planner.hpp"

int main() {
    // JSON file path - update this to your scenario file
    std::string json_file_path = "Scenarios/test1_collision_test.json";

    // Load JSON file
    std::ifstream json_file(json_file_path);
    if (!json_file.is_open()) {
        std::cerr << "Error: Could not open file: " << json_file_path << std::endl;
        return 1;
    }

    // Read file contents into string
    std::stringstream buffer;
    buffer << json_file.rdbuf();
    std::string json_str = buffer.str();
    json_file.close();

    std::cout << "Loaded JSON from: " << json_file_path << std::endl;

    try {
        // Parse config and create planner
        auto config = MotionPlannerConfig::fromJsonString(json_str);
        
        // Default to MSR_Kinematic_Model (most tests use this)
        MotionPlannerMSR planner(config);

        // Solve
        auto result = planner.solve();

        if (!result) {
            return 1;
        }

        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}
