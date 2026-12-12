#include "building_blocks_point.hpp"
#include "utilities.hpp"
#include <algorithm>
#include <cmath>

BuildingBlocks_Point::BuildingBlocks_Point(
    const LinkPose& goal,
    double goal_tolerance_radius,
    double goal_orientation_tolerance_angle,
    double move_cost_val,
    double relative_move_actuator_cost_val) {

    // Initialize base class members
    this->goal_pose = goal;
    this->goal_tolerance_radius = goal_tolerance_radius;
    this->goal_orientation_tolerance_angle = goal_orientation_tolerance_angle;

    // Initialize physical parameters
    this->move_cost = move_cost_val;
    this->relative_move_actuator_cost = relative_move_actuator_cost_val;
    this->length_of_extension = 30.0;  // Default values (kept for backward compatibility)
    this->bend_angle = M_PI / 6.0;     // 30 degrees (kept for backward compatibility)
}

double BuildingBlocks_Point::heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const {
    // For point robot, focus primarily on Euclidean distance
    return distance_heuristic(node);
}

double BuildingBlocks_Point::distance_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const {
    // Reconstruct robot to get end effector pose
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);
    LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);

    // Calculate Euclidean distance to goal
    double dist = MSR_Utils::calc_dist(current_pose.position, this->goal_pose.position);

    // Estimate minimum number of extensions needed
    return dist * MSR_Kinematic_Model::inv_length_of_extension;
}

double BuildingBlocks_Point::angular_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const {
    // Reconstruct robot to get end effector pose
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);
    LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);

    // Calculate angular distance to goal
    double angular_dist = MSR_Utils::calc_angular_dist(current_pose.orientation, this->goal_pose.orientation);

    // Estimate minimum number of bends needed
    return angular_dist * MSR_Kinematic_Model::inv_bend_angle;
}

bool BuildingBlocks_Point::is_goal(const Node<CompactState_MSR, Actions_MSR>& node) const {
    // Reconstruct robot to get end effector pose
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);
    LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);
    
    return this->is_at_goal(current_pose);
}

// Helper methods
std::vector<Actions_MSR> BuildingBlocks_Point::filter_actions(
    const std::vector<Actions_MSR>& actions,
    const Actions_MSR* last_action) const {
    
    // If no previous action, return all actions
    if (!last_action) {
        return actions;
    }
    
    // Filter logic matching the kinematic model
    std::vector<Actions_MSR> filtered;
    for (Actions_MSR action : actions) {
        // Simple filtering: avoid immediate reversals
        bool is_reversal = false;
        
        // Check for move forward/backward reversals
        if ((*last_action == Actions_MSR::MF && action == Actions_MSR::MB) ||
            (*last_action == Actions_MSR::MB && action == Actions_MSR::MF)) {
            is_reversal = true;
        }
        
        // Check for contract/extend reversals
        if ((*last_action == Actions_MSR::C && action == Actions_MSR::E) ||
            (*last_action == Actions_MSR::E && action == Actions_MSR::C)) {
            is_reversal = true;
        }
        
        if (!is_reversal) {
            filtered.push_back(action);
        }
    }
    
    // If all actions filtered out, return original list
    return filtered.empty() ? actions : filtered;
}
