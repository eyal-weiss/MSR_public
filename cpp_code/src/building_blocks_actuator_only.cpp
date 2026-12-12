#include "building_blocks_actuator_only.hpp"
#include "utilities.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>

BuildingBlocks_ActuatorOnly::BuildingBlocks_ActuatorOnly(
    const LinkPose& goal,
    double goal_tolerance_radius,
    double goal_orientation_tolerance_angle,
    double move_cost_val,
    double relative_move_actuator_cost_val)
    : move_cost(move_cost_val), relative_move_actuator_cost(relative_move_actuator_cost_val) {

    // Set goal parameters in base class
    this->goal_pose = goal;
    this->goal_tolerance_radius = goal_tolerance_radius;
    this->goal_orientation_tolerance_angle = goal_orientation_tolerance_angle;

    // Use static parameters from MSR_Actuator_Only (inherited from MSR_Kinematic_Model)
    length_of_extension = MSR_Actuator_Only::ldyn * 2.0;
    bend_angle = MSR_Actuator_Only::bent_link_angle;
}

double BuildingBlocks_ActuatorOnly::heuristic(
    const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const {
    // Default to euclidean heuristic
    return euclidean_heuristic(node);
}

double BuildingBlocks_ActuatorOnly::euclidean_heuristic(
    const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const {

    // Use position/orientation from compact state directly - no need to reconstruct robot
    const auto& current_position = node.state.current_position;
    const auto& current_orientation = node.state.current_orientation;
    
    // Calculate Euclidean distance to goal
    double euclidean_dist = MSR_Utils::calc_dist(current_position, goal_pose.position);

    // Calculate angular distance to goal
    double angular_dist = MSR_Utils::calc_angular_dist(current_orientation, goal_pose.orientation);

    // Estimate minimum extensions needed
    double min_extensions = std::round(euclidean_dist * MSR_Actuator_Only::inv_length_of_extension * 10.0) / 10.0;

    // Estimate minimum bends needed
    double min_num_bends = 0.0;
    if (angular_dist > 0.0) {
        min_num_bends = std::round(std::abs(angular_dist) * MSR_Actuator_Only::inv_bend_angle * 10.0) / 10.0;
    }

    return (min_num_bends + min_extensions) * move_cost;
}

double BuildingBlocks_ActuatorOnly::euclidean_heuristic_from_robot(
    const MSR_Actuator_Only& robot) const {

    // Get current end effector pose
    LinkPose current_pose = robot.get_link_pose(goal_pose.link_id);

    // Calculate Euclidean distance to goal
    double euclidean_dist = MSR_Utils::calc_dist(current_pose.position, goal_pose.position);

    // Calculate angular distance to goal
    double angular_dist = MSR_Utils::calc_angular_dist(current_pose.orientation, goal_pose.orientation);

    // Estimate minimum extensions needed
    // Each extension moves the robot forward by ldyn
    double min_extensions = std::round(euclidean_dist * MSR_Actuator_Only::inv_length_of_extension * 10.0) / 10.0;

    // Estimate minimum bends needed
    // Each bend changes orientation by bent_link_angle
    double min_num_bends = 0.0;
    if (angular_dist > 0.0) {
        min_num_bends = std::round(std::abs(angular_dist) * MSR_Actuator_Only::inv_bend_angle * 10.0) / 10.0;
    }

    // For ActuatorOnly: C actions are free (cost 0), E/BL/BR cost move_cost
    // Heuristic estimates the minimum number of E/BL/BR actions needed
    // (C actions don't contribute to reaching the goal position/orientation)
    return (min_num_bends + min_extensions) * move_cost;
}

double BuildingBlocks_ActuatorOnly::angular_heuristic(
    const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const {

    // Use orientation from compact state directly
    const auto& current_orientation = node.state.current_orientation;
    double angular_dist = MSR_Utils::calc_angular_dist(current_orientation, goal_pose.orientation);

    // Each bend changes orientation by bent_link_angle
    double min_num_bends = 0.0;
    if (angular_dist > 0.0) {
        min_num_bends = std::round(std::abs(angular_dist) * MSR_Actuator_Only::inv_bend_angle * 10.0) / 10.0;
    }

    return min_num_bends * move_cost;
}

double BuildingBlocks_ActuatorOnly::distance_heuristic(
    const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const {

    // Use position from compact state directly
    const auto& current_position = node.state.current_position;
    double euclidean_dist = MSR_Utils::calc_dist(current_position, goal_pose.position);

    // Each extension moves forward by ldyn
    double min_extensions = std::round(euclidean_dist * MSR_Actuator_Only::inv_length_of_extension * 10.0) / 10.0;

    return min_extensions * move_cost;
}

double BuildingBlocks_ActuatorOnly::no_heuristic(
    const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const {
    return 0.0;
}

bool BuildingBlocks_ActuatorOnly::is_goal(
    const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const {

    // Check if we're within goal tolerance (position and orientation)
    // The robot can reach the goal with any number of actuated links
    LinkPose current_pose;
    current_pose.position = node.state.current_position;
    current_pose.orientation = node.state.current_orientation;
    current_pose.link_id = goal_pose.link_id;
    
    return is_at_goal(current_pose);
}

double BuildingBlocks_ActuatorOnly::cost(
    const CompactState_ActuatorOnly& state,
    const CompactState_ActuatorOnly& prev_state,
    Actions_ActuatorOnly action) const {

    // All actions cost the same (default 1.0)
    return move_cost;
}

std::vector<std::tuple<Actions_ActuatorOnly, CompactState_ActuatorOnly, double>>
BuildingBlocks_ActuatorOnly::successors(
    const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const {

    std::vector<std::tuple<Actions_ActuatorOnly, CompactState_ActuatorOnly, double>> result;

    // Check if we've reached the goal (all links actuated)
    if (node.state.current_link >= MSR_Actuator_Only::number_of_links) {
        return result;  // No successors - goal state reached
    }

    // Get all valid actions (C, E, BL, BR)
    std::vector<Actions_ActuatorOnly> actions = {
        Actions_ActuatorOnly::C,
        Actions_ActuatorOnly::E,
        Actions_ActuatorOnly::BL,
        Actions_ActuatorOnly::BR
    };

    // Filter actions (though for ActuatorOnly, all are always valid)
    const Actions_ActuatorOnly* last_action = node.parent ? &node.action : nullptr;
    actions = filter_actions(actions, last_action);

    // Sort actions by enum value for consistent ordering
    std::sort(actions.begin(), actions.end(), [](Actions_ActuatorOnly a, Actions_ActuatorOnly b) {
        return static_cast<int>(a) < static_cast<int>(b);
    });

    for (Actions_ActuatorOnly action : actions) {
        // Use incremental update - much faster than fromCompactState + do_action + toCompactState
        CompactState_ActuatorOnly new_compact = MSR_Actuator_Only::apply_action_incremental(node.state, action);

        // Calculate action cost (C is free, others cost move_cost)
        double action_cost = cost(new_compact, node.state, action);
        result.push_back({action, new_compact, action_cost});
    }

    return result;
}

bool BuildingBlocks_ActuatorOnly::edge_evaluation(
    const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node,
    const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& prev_node) const {

    // If no collision detector, assume edge is valid
    if (!collision_detector) {
        return true;
    }

    // Reconstruct robots from compact states
    MSR_Actuator_Only current_state = MSR_Actuator_Only::fromCompactState(node.state);
    MSR_Actuator_Only prev_state = MSR_Actuator_Only::fromCompactState(prev_node.state);

    // Check for collision
    // Note: MSR_Actuator_Only inherits from MSR_Kinematic_Model, so collision detection works
    bool in_collision = collision_detector->collision_detection(current_state, &prev_state);

    // Return true if NO collision (edge is valid)
    return !in_collision;
}

std::vector<Actions_ActuatorOnly> BuildingBlocks_ActuatorOnly::filter_actions(
    const std::vector<Actions_ActuatorOnly>& actions,
    const Actions_ActuatorOnly* last_action) const {
    // No filtering for ActuatorOnly robot - all 4 actions are always valid
    // This is different from MSR where certain action sequences are pruned
    return actions;
}
