#pragma once

#include "building_blocks.hpp"
#include "msr_kinematic_model.hpp"
#include <memory>

/**
 * @brief Building blocks for Point Robot
 * 
 * Simplified building blocks for point robot representation.
 * Uses MSR_Kinematic_Model as the underlying robot type but with
 * simplified collision detection treating the robot as a point.
 */
class BuildingBlocks_Point : public BuildingBlocksBase<MSR_Kinematic_Model, CompactState_MSR, Actions_MSR> {
public:
    using RobotType = MSR_Kinematic_Model;
    using StateType = CompactState_MSR;
    using ActionType = Actions_MSR;

    // Physical parameters
    double length_of_extension;
    double bend_angle;
    double move_cost;
    double relative_move_actuator_cost;  // Relative cost multiplier for MF, MB, O actions
    double inv_length_of_extension;
    double inv_bend_angle;

    /**
     * @brief Constructor
     */
    BuildingBlocks_Point(
        const LinkPose& goal,
        double goal_tolerance_radius,
        double goal_orientation_tolerance_angle,
        double move_cost_val,
        double relative_move_actuator_cost_val = 1.0);

    /**
     * @brief Heuristic function using Euclidean distance.
     * Simplified for point robot - focuses on position.
     */
    double heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const override;

    /**
     * @brief Successors function for point robot.
     * Override to use kinematic model instead of dynamics.
     */
    std::vector<std::tuple<Actions_MSR, CompactState_MSR, double>>
    successors(const Node<CompactState_MSR, Actions_MSR>& node) const override;

    /**
     * @brief Check if node represents goal state.
     */
    bool is_goal(const Node<CompactState_MSR, Actions_MSR>& node) const override;

    /**
     * @brief Distance heuristic for point robot.
     */
    double distance_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const;

    /**
     * @brief Angular heuristic for point robot.
     */
    double angular_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const;

protected:
    /**
     * @brief Filter actions based on previous action.
     */
    std::vector<Actions_MSR> filter_actions(
        const std::vector<Actions_MSR>& actions,
        const Actions_MSR* last_action) const;
};
