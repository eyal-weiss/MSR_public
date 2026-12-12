/**
 * Path Test - Test a sequence of actions for collisions
 *
 * Usage: path_test <scenario_file> <action1> <action2> ...
 *
 * Returns:
 *   0 - No collision detected
 *   1 - Collision detected
 *   2 - Error (invalid input, etc.)
 */

#include "msr_kinematic_model.hpp"
#include "msr_collision_detection.hpp"
#include "collision_detection.hpp"
#include "motion_planner.hpp"
#include "building_blocks.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>

// Simple JSON file reader
static std::string read_file_to_string(const std::string &path) {
    std::ifstream in(path);
    if (!in) {
        std::cerr << "ERROR: Could not open file: " << path << std::endl;
        return std::string();
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

// Convert string to Actions_MSR enum
static Actions_MSR str_to_action(const std::string& str) {
    if (str == "B")  return Actions_MSR::B;
    if (str == "E")  return Actions_MSR::E;
    if (str == "C")  return Actions_MSR::C;
    if (str == "O")  return Actions_MSR::O;
    if (str == "MF") return Actions_MSR::MF;
    if (str == "MB") return Actions_MSR::MB;

    throw std::runtime_error("Invalid action string: " + str);
}

int main(int argc, char* argv[]) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <scenario_file> [action1] [action2] ..." << std::endl;
        std::cerr << "Example: " << argv[0] << " scenario.json E MF B MF" << std::endl;
        std::cerr << "If no actions provided, tests initial configuration only" << std::endl;
        return 2;
    }

    std::string scenario_file = argv[1];
    std::vector<std::string> actions;

    // Collect actions from command line (optional)
    for (int i = 2; i < argc; ++i) {
        actions.push_back(argv[i]);
    }

    std::cout << "=== MSR Path Test ===" << std::endl;
    std::cout << "Scenario: " << scenario_file << std::endl;
    if (actions.empty()) {
        std::cout << "Actions: None (testing initial configuration only)" << std::endl;
    } else {
        std::cout << "Actions: ";
        for (const auto& action : actions) {
            std::cout << action << " ";
        }
        std::cout << std::endl;
    }

    try {
        // Load scenario
        std::string json_str = read_file_to_string(scenario_file);
        if (json_str.empty()) {
            std::cerr << "ERROR: Failed to read scenario file" << std::endl;
            return 2;
        }

        // Parse configuration
        MotionPlannerConfig config;
        try {
            config = MotionPlannerConfig::fromJsonString(json_str);
        } catch (const std::invalid_argument& e) {
            std::cerr << "ERROR: Invalid number format in JSON: " << e.what() << std::endl;
            std::cerr << "This usually means the JSON file has malformed numeric values." << std::endl;
            return 2;
        } catch (const std::out_of_range& e) {
            std::cerr << "ERROR: Number out of range in JSON: " << e.what() << std::endl;
            return 2;
        }

        std::cout << "\n=== Configuration ===" << std::endl;
        std::cout << "Robot: " << config.number_of_links << " links" << std::endl;
        std::cout << "Obstacles: " << config.obstacles.size() << std::endl;
        std::cout << "Clearance: " << config.clearance << std::endl;

        // Initialize collision detection
        auto collision_detector = std::make_unique<MSRCollisionDetection<MSR_Kinematic_Model>>(
            config.obstacles,
            config.borders,
            config.clearance
        );

        // Create initial robot state using config
        MSR_Kinematic_Model current_robot(config);

        std::cout << "\n=== Testing Path ===" << std::endl;

        // If no actions, just test initial configuration
        if (actions.empty()) {
            std::cout << "Testing initial configuration..." << std::endl;

            // Check if initial robot is in collision
            bool in_collision = collision_detector->collision_detection(current_robot, nullptr);

            if (in_collision) {
                std::cout << "\n=== Test Result ===" << std::endl;
                std::cout << "FAILED: Initial configuration is in collision" << std::endl;
                return 1;
            }

            std::cout << "\n=== Test Result ===" << std::endl;
            std::cout << "SUCCESS: Initial configuration is valid" << std::endl;
            return 0;
        }

        // Test each action in sequence
        for (size_t i = 0; i < actions.size(); ++i) {
            const std::string& action_str = actions[i];

            // Create previous robot state
            MSR_Kinematic_Model prev_robot = current_robot;

            // Convert string to action enum
            Actions_MSR action = str_to_action(action_str);

            // Apply action
            current_robot.do_action(action);

            std::cout << "Step " << (i + 1) << ": Action " << action_str;

            // Check for collision
            bool in_collision = collision_detector->collision_detection(current_robot, &prev_robot);

            if (in_collision) {
                std::cout << " - COLLISION DETECTED!" << std::endl;
                std::cout << "\n=== Test Result ===" << std::endl;
                std::cout << "FAILED: Collision at step " << (i + 1) << " with action " << action_str << std::endl;
                return 1;
            }

            std::cout << " - OK" << std::endl;
        }

        std::cout << "\n=== Test Result ===" << std::endl;
        std::cout << "SUCCESS: All " << actions.size() << " actions completed without collision" << std::endl;
        return 0;

    } catch (const std::exception& e) {
        std::cerr << "\nERROR: " << e.what() << std::endl;
        return 2;
    } catch (...) {
        std::cerr << "\nERROR: Unknown exception" << std::endl;
        return 2;
    }
}
