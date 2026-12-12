#include "msr_kinematic_model.hpp"
#include "building_blocks.hpp"
#include <iostream>
#include <vector>
#include <string>
#include <array>
#include <iomanip>

int main() {
    // Configuration from FAILED TEST #2
    std::vector<std::string> test_config = {
        "BR", "E", "C", "BL", "BL", "BR", "E", "BL", "BR", "E",
        "E", "C", "C", "BR", "BL", "C", "BL", "BL", "E", "BR"
    };
    
    // Robot parameters from scenario test1_collision_test.json
    MSR_Parameters params;
    params.number_of_links = 20;
    params.scale = 1;
    params.base_position = {0.0, 0.0, 0.0};
    params.base_orientation = {1.0, 0.0, 0.0};
    params.bent_link_angle_rad = 0.32;
    params.l_dyn = 22.5;
    params.l_stat = 52.5;
    params.r_max = 10;
    params.r_min = 8;
    params.actuator_bend_delta = -40;
    params.actuator_actuation_length = 100;
    params.simplified_actuator = true;
    params.contracted_link_length = 25;
    params.extended_link_length = 50;
    params.bent_link_length = 30;
    params.LinkRadius = 19;
    params.actuator_unit_length = 50;
    params.actuator_unit_angle_rad = 0.21;
    params.actuator_min_step_size = 1;
    params.base_orientation_rad = 0;
    
    // Goal from scenario
    std::array<double, 3> goal_position = {611.7575985849747, 148.35601405702766, 0.0};
    std::array<double, 3> goal_orientation = {0.286715209631954, 0.9580158602892254, 0.0};
    
    // Create robot state
    MSR_Kinematic_Model robot(params);
    
    // Set link states
    try {
        robot.set_link_states(test_config);
    } catch (const std::exception& e) {
        std::cerr << "Error setting link states: " << e.what() << std::endl;
        return 1;
    }
    
    // Forward kinematics
    robot.forward_kinematics();
    
    // Get end-effector pose
    auto [end_pos, end_orient] = robot.get_end_effector_position_orientation();
    
    // Print results
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "Configuration: [";
    for (size_t i = 0; i < 5; ++i) {
        std::cout << "'" << test_config[i] << "'";
        if (i < 4) std::cout << ", ";
    }
    std::cout << ", ...]" << std::endl;
    
    std::cout << std::setprecision(8);
    std::cout << "End-effector position: [" << end_pos[0] << ", " << end_pos[1] << ", " << end_pos[2] << "]" << std::endl;
    std::cout << "End-effector orientation: [" << end_orient[0] << ", " << end_orient[1] << ", " << end_orient[2] << "]" << std::endl;
    
    std::cout << "\nGoal position: [" << goal_position[0] << ", " << goal_position[1] << ", " << goal_position[2] << "]" << std::endl;
    std::cout << "Goal orientation: [" << goal_orientation[0] << ", " << goal_orientation[1] << ", " << goal_orientation[2] << "]" << std::endl;
    
    // Calculate distances manually
    double dx = end_pos[0] - goal_position[0];
    double dy = end_pos[1] - goal_position[1];
    double dz = end_pos[2] - goal_position[2];
    double euclidean_dist = std::sqrt(dx*dx + dy*dy + dz*dz);
    
    // Angular distance
    double dot = end_orient[0]*goal_orientation[0] + end_orient[1]*goal_orientation[1] + end_orient[2]*goal_orientation[2];
    double mag1 = std::sqrt(end_orient[0]*end_orient[0] + end_orient[1]*end_orient[1] + end_orient[2]*end_orient[2]);
    double mag2 = std::sqrt(goal_orientation[0]*goal_orientation[0] + goal_orientation[1]*goal_orientation[1] + goal_orientation[2]*goal_orientation[2]);
    double cos_angle = dot / (mag1 * mag2);
    cos_angle = std::max(-1.0, std::min(1.0, cos_angle));
    double angular_dist = std::acos(cos_angle);
    
    std::cout << std::setprecision(2);
    std::cout << "\nEuclidean distance: " << euclidean_dist << std::endl;
    std::cout << std::setprecision(4);
    std::cout << "Angular distance (rad): " << angular_dist << ", (deg): " << (angular_dist * 180.0 / M_PI) << std::endl;
    
    // Calculate heuristic components (matching C++ code exactly)
    double length_of_extension = params.extended_link_length - params.contracted_link_length;
    double bend_angle = params.bent_link_angle_rad;
    double inv_length_of_extension = 1.0 / length_of_extension;
    double inv_bend_angle = 1.0 / bend_angle;
    
    double min_num_bends = std::round(std::abs(angular_dist) * inv_bend_angle * 10.0) / 10.0;
    double min_extensions = std::round(euclidean_dist * inv_length_of_extension * 10.0) / 10.0;
    double h_value = (min_num_bends + min_extensions) * 2.0;
    
    std::cout << "\nHeuristic components:" << std::endl;
    std::cout << "  length_of_extension = " << length_of_extension << std::endl;
    std::cout << "  bend_angle = " << bend_angle << std::endl;
    std::cout << "  inv_length_of_extension = " << inv_length_of_extension << std::endl;
    std::cout << "  inv_bend_angle = " << inv_bend_angle << std::endl;
    std::cout << "  min_num_bends = round(" << angular_dist << " * " << inv_bend_angle << " * 10) / 10 = " << min_num_bends << std::endl;
    std::cout << "  min_extensions = round(" << euclidean_dist << " * " << inv_length_of_extension << " * 10) / 10 = " << min_extensions << std::endl;
    std::cout << "  h-value = 2 * (" << min_num_bends << " + " << min_extensions << ") = " << h_value << std::endl;
    
    return 0;
}
