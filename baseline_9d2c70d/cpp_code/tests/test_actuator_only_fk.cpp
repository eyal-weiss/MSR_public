#include "msr_actuator_only.hpp"
#include "json_config_parser.hpp"
#include <iostream>
#include <iomanip>
#include <cmath>

void print_state(const MSR_Actuator_Only& robot, const std::string& label) {
    std::cout << "\n" << label << ":\n";
    std::cout << "  Current link: " << robot.get_current_link() << "/" << MSR_Actuator_Only::number_of_links << "\n";
    std::cout << "  Cached position: [" << std::fixed << std::setprecision(2)
              << robot.current_position[0] << ", "
              << robot.current_position[1] << ", "
              << robot.current_position[2] << "]\n";
    std::cout << "  Cached orientation: [" << std::fixed << std::setprecision(3)
              << robot.current_orientation[0] << ", "
              << robot.current_orientation[1] << ", "
              << robot.current_orientation[2] << "]\n";
    
    // Get FK position for comparison
    auto [fk_pos, transform, all_positions] = const_cast<MSR_Actuator_Only&>(robot).forward_kinematics();
    std::cout << "  FK position: [" << std::fixed << std::setprecision(2)
              << fk_pos[0] << ", "
              << fk_pos[1] << ", "
              << fk_pos[2] << "]\n";
    
    // Extract orientation from transform
    double fk_orient_x = transform[0][0];
    double fk_orient_y = transform[1][0];
    double fk_orient_z = transform[2][0];
    std::cout << "  FK orientation: [" << std::fixed << std::setprecision(3)
              << fk_orient_x << ", "
              << fk_orient_y << ", "
              << fk_orient_z << "]\n";
    
    // Check if they match
    double pos_diff = std::sqrt(
        std::pow(robot.current_position[0] - fk_pos[0], 2) +
        std::pow(robot.current_position[1] - fk_pos[1], 2) +
        std::pow(robot.current_position[2] - fk_pos[2], 2)
    );
    double orient_diff = std::sqrt(
        std::pow(robot.current_orientation[0] - fk_orient_x, 2) +
        std::pow(robot.current_orientation[1] - fk_orient_y, 2) +
        std::pow(robot.current_orientation[2] - fk_orient_z, 2)
    );
    
    std::cout << "  Position error: " << std::scientific << std::setprecision(2) << pos_diff << "\n";
    std::cout << "  Orientation error: " << std::scientific << std::setprecision(2) << orient_diff << "\n";
    
    if (pos_diff > 1e-6 || orient_diff > 1e-6) {
        std::cout << "  ⚠️  WARNING: Cached values don't match FK!\n";
    } else {
        std::cout << "  ✓ Cached values match FK\n";
    }
}

int main() {
    // Initialize static parameters
    MSR_Actuator_Only::number_of_links = 5;
    MSR_Actuator_Only::lstat = 40.0;
    MSR_Actuator_Only::ldyn = 20.0;
    MSR_Actuator_Only::bent_link_angle = 0.52;  // ~30 degrees
    MSR_Actuator_Only::rmax = 10.0;
    MSR_Actuator_Only::rmin = 8.0;
    MSR_Actuator_Only::initial_base_position = {0.0, 0.0, 0.0};
    MSR_Actuator_Only::initial_base_orientation = {1.0, 0.0, 0.0};
    MSR_Actuator_Only::inv_length_of_extension = 1.0 / (2.0 * MSR_Actuator_Only::ldyn);
    MSR_Actuator_Only::inv_bend_angle = 1.0 / MSR_Actuator_Only::bent_link_angle;

    std::cout << "Testing MSR_Actuator_Only Forward Kinematics\n";
    std::cout << "============================================\n";
    std::cout << "Robot parameters:\n";
    std::cout << "  Links: " << MSR_Actuator_Only::number_of_links << "\n";
    std::cout << "  lstat: " << MSR_Actuator_Only::lstat << "\n";
    std::cout << "  ldyn: " << MSR_Actuator_Only::ldyn << "\n";
    std::cout << "  bent_angle: " << MSR_Actuator_Only::bent_link_angle << " rad ("
              << (MSR_Actuator_Only::bent_link_angle * 180.0 / M_PI) << " deg)\n";

    MSR_Actuator_Only robot;
    print_state(robot, "Initial state");

    // Test sequence: E, BL, E, BR, E
    std::vector<Actions_ActuatorOnly> actions = {
        Actions_ActuatorOnly::E,
        Actions_ActuatorOnly::BL,
        Actions_ActuatorOnly::E,
        Actions_ActuatorOnly::BR,
        Actions_ActuatorOnly::E
    };

    for (size_t i = 0; i < actions.size(); ++i) {
        auto action = actions[i];
        std::string action_name;
        switch (action) {
            case Actions_ActuatorOnly::C: action_name = "C"; break;
            case Actions_ActuatorOnly::E: action_name = "E"; break;
            case Actions_ActuatorOnly::BL: action_name = "BL"; break;
            case Actions_ActuatorOnly::BR: action_name = "BR"; break;
        }
        
        bool success = robot.do_action(action);
        if (!success) {
            std::cout << "\n❌ Action " << action_name << " failed!\n";
            break;
        }
        
        print_state(robot, "After action " + std::to_string(i+1) + ": " + action_name);
    }

    // Test compact state conversion
    std::cout << "\n\nTesting Compact State Conversion:\n";
    std::cout << "==================================\n";
    
    auto compact = robot.toCompactState();
    std::cout << "Compact state created:\n";
    std::cout << "  link_states: " << compact.link_states << "\n";
    std::cout << "  current_link: " << compact.current_link << "\n";
    std::cout << "  position: [" << compact.current_position[0] << ", "
              << compact.current_position[1] << ", "
              << compact.current_position[2] << "]\n";
    std::cout << "  orientation: [" << compact.current_orientation[0] << ", "
              << compact.current_orientation[1] << ", "
              << compact.current_orientation[2] << "]\n";

    auto robot2 = MSR_Actuator_Only::fromCompactState(compact);
    print_state(robot2, "After fromCompactState");

    // Test incremental update
    std::cout << "\n\nTesting Incremental Update:\n";
    std::cout << "============================\n";
    
    auto compact_after_E = MSR_Actuator_Only::apply_action_incremental(compact, Actions_ActuatorOnly::E);
    std::cout << "After incremental E action:\n";
    std::cout << "  position: [" << compact_after_E.current_position[0] << ", "
              << compact_after_E.current_position[1] << ", "
              << compact_after_E.current_position[2] << "]\n";
    std::cout << "  orientation: [" << compact_after_E.current_orientation[0] << ", "
              << compact_after_E.current_orientation[1] << ", "
              << compact_after_E.current_orientation[2] << "]\n";

    return 0;
}
