#include "building_blocks_dynamic.hpp"
#include "utilities.hpp"
#include <algorithm>
#include <cmath>

BuildingBlocks_Dynamic::BuildingBlocks_Dynamic(
    const LinkPose& goal,
    double goal_tolerance_radius,
    double goal_orientation_tolerance_angle,
    double move_cost_val,
    double relative_move_actuator_cost_val) {

    // Initialize base class members
    this->goal_pose = goal;
    this->goal_tolerance_radius = goal_tolerance_radius;
    this->goal_orientation_tolerance_angle = goal_orientation_tolerance_angle;

    // Initialize physical parameters (same as BuildingBlocks)
    this->move_cost = move_cost_val;
    this->relative_move_actuator_cost = relative_move_actuator_cost_val;
    this->length_of_extension = 30.0;  // Default values (kept for backward compatibility)
    this->bend_angle = M_PI / 6.0;     // 30 degrees (kept for backward compatibility)

    dynamics_query_ = nullptr;
    query_obj_ = nullptr;
}

void BuildingBlocks_Dynamic::setDynamicsQuery(MSR_Dynamic_Model::DynamicsQueryFn callback) {
    dynamics_query_ = callback;
}

void BuildingBlocks_Dynamic::setDynamicsQueryObject(std::shared_ptr<msr_dynamics_query> query_obj) {
    query_obj_ = query_obj;
}

std::shared_ptr<msr_dynamics_query> BuildingBlocks_Dynamic::getDynamicsQueryObject() const {
    return query_obj_;
}

double BuildingBlocks_Dynamic::heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const {
    // Reconstruct robot to get end effector pose
    MSR_Dynamic_Model robot = MSR_Dynamic_Model::fromCompactState(node.state);
    LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);

    // Calculate Euclidean distance to goal
    double dist = MSR_Utils::calc_dist(current_pose.position, this->goal_pose.position);
    double angular_dist = MSR_Utils::calc_angular_dist(current_pose.orientation, this->goal_pose.orientation);

    // Weighted sum of distance and angular heuristics
    return dist * MSR_Kinematic_Model::inv_length_of_extension + angular_dist * MSR_Kinematic_Model::inv_bend_angle;
}

bool BuildingBlocks_Dynamic::is_goal(const Node<CompactState_MSR, Actions_MSR>& node) const {
    // Reconstruct robot to get end effector pose
    MSR_Dynamic_Model robot = MSR_Dynamic_Model::fromCompactState(node.state);
    LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);
    
    return this->is_at_goal(current_pose);
}

std::vector<std::tuple<Actions_MSR, CompactState_MSR, double>>
BuildingBlocks_Dynamic::successors(const Node<CompactState_MSR, Actions_MSR>& node) const {
    std::vector<std::tuple<Actions_MSR, CompactState_MSR, double>> result;

    // Reconstruct robot from compact state
    MSR_Dynamic_Model robot = MSR_Dynamic_Model::fromCompactState(node.state);

    // Get valid actions from the robot state
    std::vector<Actions_MSR> actions = robot.get_valid_actions();

    // Filter actions based on previous action
    const Actions_MSR* last_action = node.parent ? &node.action : nullptr;
    actions = filter_actions(actions, last_action);

    // Sort actions by their enum values to ensure consistent ordering
    std::sort(actions.begin(), actions.end(), [](Actions_MSR a, Actions_MSR b) {
        return static_cast<int>(a) < static_cast<int>(b);
    });

    for (Actions_MSR action : actions) {
        // Use dynamics query to get the next state
        // The query object must be set (from cpp_wrapper via building blocks)
        if (query_obj_) {
            // Query dynamics model and get resulting state directly
            MSR_Dynamic_Model new_robot = query_obj_->get_query(robot, action);
            
            // Convert to compact state
            CompactState_MSR new_compact = new_robot.toCompactState();

            double action_cost = cost(new_compact, node.state, action);
            result.push_back({action, new_compact, action_cost});
        } else {
            // No dynamics query available - this should not happen for dynamic model
            // Skip this action or handle error
            // For robustness, we could fall back to kinematic model
            MSR_Dynamic_Model new_robot = robot.copy();
            if (new_robot.do_action(action)) {
                CompactState_MSR new_compact = new_robot.toCompactState();
                double action_cost = cost(new_compact, node.state, action);
                result.push_back({action, new_compact, action_cost});
            }
        }
    }

    return result;
}

// Helper methods
std::vector<Actions_MSR> BuildingBlocks_Dynamic::filter_actions(
    const std::vector<Actions_MSR>& actions,
    const Actions_MSR* last_action) const {
    
    // If no previous action, return all actions
    if (!last_action) {
        return actions;
    }
    
    // Filter logic matching Python implementation
    std::vector<Actions_MSR> filtered;
    for (Actions_MSR action : actions) {
        // Add filtering rules as needed
        // For now, allow all actions (can be refined later)
        filtered.push_back(action);
    }
    
    return filtered;
}
