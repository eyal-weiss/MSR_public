#pragma once

#include "building_blocks.hpp"
#include "msr_actuator_only.hpp"
#include "msr_collision_detection.hpp"

/**
 * @brief Building blocks for A* algorithm with MSR_Actuator_Only robot.
 *
 * This class provides the necessary functions to interface the MSR_Actuator_Only model
 * with the A* planner. It inherits most functionality from BuildingBlocks but overrides:
 * - cost(): C action has cost 0, other actions have cost 1
 * - heuristics adapted for the sequential action model
 *
 * The robot model processes links sequentially without actuator movement.
 */
class BuildingBlocks_ActuatorOnly
    : public BuildingBlocksBase<MSR_Actuator_Only, CompactState_ActuatorOnly, Actions_ActuatorOnly> {
public:
    // Type aliases
    using RobotType = MSR_Actuator_Only;
    using StateType = CompactState_ActuatorOnly;
    using ActionType = Actions_ActuatorOnly;

    // Physical parameters (inherited from parent robot)
    double length_of_extension;
    double bend_angle;
    double move_cost;
    double relative_move_actuator_cost;  // Relative cost multiplier for actuator actions

    /**
     * @brief Constructor with goal parameters.
     *
     * @param goal LinkPose specifying target link, position, and orientation
     * @param goal_tolerance_radius Position tolerance radius
     * @param goal_orientation_tolerance_angle Orientation tolerance in radians
     * @param move_cost_val Base cost per action (default: 1.0, but C action is always 0)
     * @param relative_move_actuator_cost_val Relative cost multiplier for actuator actions (default: 1.0)
     */
    BuildingBlocks_ActuatorOnly(
        const LinkPose& goal,
        double goal_tolerance_radius = 1.0,
        double goal_orientation_tolerance_angle = 0.1,
        double move_cost_val = 1.0,
        double relative_move_actuator_cost_val = 1.0
    );

    /**
     * @brief Main heuristic function - dispatches to the appropriate heuristic.
     *
     * @param node Node to evaluate
     * @return Estimated cost to goal
     */
    double heuristic(const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const override;

    /**
     * @brief Euclidean heuristic using Euclidean distance.
     *
     * Estimates cost to goal based on distance and angular difference.
     *
     * @param node Node to evaluate
     * @return Estimated cost to goal
     */
    double euclidean_heuristic(const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const;

    /**
     * @brief Angular heuristic - minimal number of bends required to reach goal orientation.
     *
     * @param node Node to evaluate
     * @return Estimated cost based on angular distance
     */
    double angular_heuristic(const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const;

    /**
     * @brief Distance heuristic - minimal number of extensions to reach closest point to goal.
     *
     * @param node Node to evaluate
     * @return Estimated cost based on Euclidean distance
     */
    double distance_heuristic(const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const;

    /**
     * @brief No heuristic - always returns zero (Dijkstra's algorithm).
     *
     * @param node Node to evaluate
     * @return Always returns 0
     */
    double no_heuristic(const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const;

    /**
     * @brief Check if node represents goal state.
     *
     * Goal is reached when:
     * 1. All links have been actuated (current_link >= number_of_links), AND
     * 2. End effector position/orientation is within tolerance
     *
     * @param node Node to check
     * @return true if node is at goal
     */
    bool is_goal(const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const override;

    /**
     * @brief Calculate cost of an action.
     *
     * Cost function:
     * - C (contract): 0 (free action)
     * - E (extend): move_cost (default 1.0)
     * - BL (bend left): move_cost (default 1.0)
     * - BR (bend right): move_cost (default 1.0)
     *
     * @param state Current state
     * @param prev_state Previous state
     * @param action Action taken
     * @return Cost of the action
     */
    double cost(
        const StateType& state,
        const StateType& prev_state,
        ActionType action
    ) const override;

    /**
     * @brief Generate successor states from current node.
     *
     * @param node Current node
     * @return Vector of (action, new_state, cost) tuples
     */
    std::vector<std::tuple<Actions_ActuatorOnly, CompactState_ActuatorOnly, double>>
    successors(const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node) const override;

    /**
     * @brief Edge evaluation function (collision checking).
     *
     * @param node Current node
     * @param prev_node Previous node
     * @return true if edge is valid (no collision)
     */
    bool edge_evaluation(
        const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& node,
        const Node<CompactState_ActuatorOnly, Actions_ActuatorOnly>& prev_node
    ) const override;

protected:
    /**
     * @brief Filter actions based on previous action.
     *
     * For ActuatorOnly robot, no filtering is needed since all actions
     * are always valid (until all links are actuated).
     *
     * @param actions List of actions to filter
     * @param last_action Previous action (nullptr if no previous action)
     * @return Same list of actions (no filtering)
     */
    std::vector<Actions_ActuatorOnly> filter_actions(
        const std::vector<Actions_ActuatorOnly>& actions,
        const Actions_ActuatorOnly* last_action) const override;

private:
    /**
     * @brief Helper to calculate euclidean heuristic value from a robot state directly.
     * @param robot The robot state
     * @return Estimated cost to goal based on euclidean distance and angular difference
     */
    double euclidean_heuristic_from_robot(const MSR_Actuator_Only& robot) const;
};
