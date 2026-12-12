#include "collision_detection.hpp"
#include "motion_planner.hpp"
#include "msr_kinematic_model.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <iomanip>

int main(int argc, char const *argv[])
{
    if (argc < 4) {
        std::cerr << "Usage: " << argv[0] << " <state1> <state2> <output_json> [scenario_file]" << std::endl;
        std::cerr << "  state1, state2: space-separated link states (e.g., 'E BR C')" << std::endl;
        std::cerr << "  output_json: path for JSON output" << std::endl;
        std::cerr << "  scenario_file: optional path to scenario JSON (default: Scenarios/test1_collision_test.json)" << std::endl;
        return 1;
    }

    std::string state1_arg = argv[1];
    std::string state2_arg = argv[2];
    std::string output_path = argv[3];
    std::string scenario_file = (argc > 4) ? argv[4] : "Scenarios/test1_collision_test.json";

    // Parse states into vectors
    std::vector<std::string> state1, state2;

    for (char &c : state1_arg) if (c == ',') c = ' ';
    std::istringstream iss1(state1_arg);
    std::string token;
    while (iss1 >> token) state1.push_back(token);

    for (char &c : state2_arg) if (c == ',') c = ' ';
    std::istringstream iss2(state2_arg);
    while (iss2 >> token) state2.push_back(token);

    try {
        // Load configuration
        auto config = MotionPlannerConfig::fromJsonFile(scenario_file);

        // Create two robot instances with the states
        MSR_Kinematic_Model robot1(config);
        MSR_Kinematic_Model robot2(config);

        robot1.set_link_states(state1);
        robot2.set_link_states(state2);

        // Ensure forward kinematics is computed
        robot1.ensure_updated();
        robot2.ensure_updated();

        // Create collision detector
        MSRCollisionDetection collision_detector(
            config.obstacles,
            config.borders,
            config.clearance
        );

        // Check edge collision
        bool edge_collision = collision_detector.check_edge_collision(robot1, robot2);

        // Also check state collisions for reference
        bool state1_collision = collision_detector.is_state_in_collision(robot1);
        bool state2_collision = collision_detector.is_state_in_collision(robot2);

        // Write JSON output
        std::ofstream out(output_path);
        if (!out) {
            std::cerr << "Failed to open output file: " << output_path << std::endl;
            return 1;
        }

        out << std::setprecision(6) << std::fixed;
        out << "{\n";
        out << "  \"edge_collision\": " << (edge_collision ? "true" : "false") << ",\n";
        out << "  \"state1_collision\": " << (state1_collision ? "true" : "false") << ",\n";
        out << "  \"state2_collision\": " << (state2_collision ? "true" : "false") << "\n";
        out << "}\n";
        out.close();

        // Print to stdout
        std::cout << "Edge collision: " << (edge_collision ? "true" : "false") << std::endl;
        std::cout << "State1 collision: " << (state1_collision ? "true" : "false") << std::endl;
        std::cout << "State2 collision: " << (state2_collision ? "true" : "false") << std::endl;

        return 0;

    } catch (const std::exception &e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}
