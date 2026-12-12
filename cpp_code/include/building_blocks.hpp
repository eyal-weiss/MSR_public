#pragma once

#include "msr_kinematic_model.hpp"
#include "data_structures.hpp"
#include "msr_collision_detection.hpp"
#include "utilities.hpp"
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <vector>
#include <unordered_map>

// Forward declarations to avoid circular dependencies
template<typename State, typename Action> class AstarAgent;
template<typename RobotType> class MSRAbstractedCollisionDetection;
class ObstacleAwareDistance;

/**
 * @brief Abstract base class template for building blocks with shared functionality.
 *
 * Provides common interface and utilities for collision checking, goal testing, and distance calculations.
 * All robot-specific building blocks should inherit from this class.
 *
 * @tparam RobotType The robot class (e.g., MSR_Kinematic_Model, MSR_Dynamic_Model, PointRobot)
 * @tparam StateType The compact state representation for the robot
 * @tparam ActionType The action type for the robot
 */
template<typename RobotType, typename StateType, typename ActionType>
class BuildingBlocksBase {
public:
    // Type aliases for template parameters
    using Robot = RobotType;
    using State = StateType;
    using Action = ActionType;

    // Goal parameters (shared by all derived classes)
    LinkPose goal_pose;
    double goal_tolerance_radius;
    double goal_orientation_tolerance_angle;
    bool logging_enabled_ = true;  // Enable/disable progress logging

    virtual ~BuildingBlocksBase() = default;

    /**
     * @brief Set collision detector.
     *
     * @param detector Shared pointer to collision detector
     */
    void set_collision_detector(std::shared_ptr<ICollisionDetection<RobotType>> detector) {
        collision_detector = detector;
    }

    /**
     * @brief Get collision detector.
     *
     * @return Shared pointer to collision detector
     */
    std::shared_ptr<ICollisionDetection<RobotType>> get_collision_detector() const {
        return collision_detector;
    }

    /**
     * @brief Enable or disable logging.
     */
    void set_logging_enabled(bool enabled) {
        logging_enabled_ = enabled;
    }

    /**
     * @brief Check if link pose is at goal position/orientation.
     *
     * @param link_pose Current pose of the target link
     * @return true if within goal tolerance
     */
    bool is_at_goal(const LinkPose& link_pose) const;

    // Pure virtual methods that must be implemented by derived classes
    
    /**
     * @brief Heuristic function - estimates cost to goal.
     * @param node Node to evaluate
     * @return Estimated cost to goal
     */
    virtual double heuristic(const Node<StateType, ActionType>& node) const = 0;

    /**
     * @brief Generate successor states from current node.
     * 
     * Default implementation that derived classes can override.
     * 
     * @param node Current node
     * @return Vector of (action, new_state, cost) tuples
     */
    virtual std::vector<std::tuple<ActionType, StateType, double>>
    successors(const Node<StateType, ActionType>& node) const {
        std::vector<std::tuple<ActionType, StateType, double>> result;

        // Reconstruct robot from compact state
        RobotType robot = RobotType::fromCompactState(node.state);

        // Get valid actions from the robot state
        std::vector<ActionType> actions = robot.get_valid_actions();

        // Filter actions based on previous action (if filter_actions is available)
        const ActionType* last_action = node.parent ? &node.action : nullptr;
        actions = filter_actions(actions, last_action);

        // Sort actions by their enum values to ensure consistent ordering
        std::sort(actions.begin(), actions.end(), [](ActionType a, ActionType b) {
            return static_cast<int>(a) < static_cast<int>(b);
        });

        for (ActionType action : actions) {
            // Create a copy of the robot
            RobotType new_robot = robot;

            // Try to apply the action
            if (new_robot.do_action(action)) {
                // Convert to compact state
                StateType new_compact = new_robot.toCompactState();

                double action_cost = cost(new_compact, node.state, action);
                result.push_back({action, new_compact, action_cost});
            }
        }

        return result;
    }

    /**
     * @brief Check if node represents goal state.
     * @param node Node to check
     * @return true if node is at goal
     */
    virtual bool is_goal(const Node<StateType, ActionType>& node) const = 0;

    /**
     * @brief Edge evaluation function (collision checking).
     * 
     * Default implementation uses collision detector if available.
     * Override for custom collision checking logic.
     * 
     * @param node Current node
     * @param prev_node Previous node
     * @return true if edge is valid (no collision)
     */
    virtual bool edge_evaluation(
        const Node<StateType, ActionType>& node,
        const Node<StateType, ActionType>& prev_node
    ) const {
        // If no collision detector, assume edge is valid
        if (!collision_detector) {
            return true;
        }

        // Reconstruct robots from compact states
        RobotType current_state = RobotType::fromCompactState(node.state);
        RobotType prev_state = RobotType::fromCompactState(prev_node.state);

        // Check for collision
        bool in_collision = collision_detector->collision_detection(current_state, &prev_state);

        // Return true if NO collision (edge is valid)
        return !in_collision;
    }

    /**
     * @brief Calculate cost of an action.
     * 
     * Default implementation returns uniform cost. Override if needed.
     * 
     * @param state Current state
     * @param prev_state Previous state
     * @param action Action taken
     * @return Cost of the action
     */
    virtual double cost(
        const StateType& state,
        const StateType& prev_state,
        ActionType action
    ) const {
        // Default uniform cost - derived classes can override
        return 1.0;
    }

protected:
    // Physical parameters that derived classes should set
    double move_cost = 1.0;
    // Collision detector (optional, shared by all derived classes)
    std::shared_ptr<ICollisionDetection<RobotType>> collision_detector;

    // Track closest distance to goal for progress reporting
    mutable double minimal_distance_from_goal = std::numeric_limits<double>::infinity();

    /**
     * @brief Get pose of a specific link from robot state.
     * 
     * Helper method that delegates to the robot's get_link_pose method.
     * 
     * @param state Robot state
     * @param link_id Link ID to get pose for (-1 for end effector)
     * @return LinkPose of the specified link
     */
    LinkPose get_link_pose(const RobotType& state, int link_id = -1) const {
        return state.get_link_pose(link_id);
    }

    /**
     * @brief Filter actions based on previous action.
     * 
     * Default implementation returns all actions. Override for custom filtering.
     * 
     * @param actions List of actions to filter
     * @param last_action Previous action (nullptr if no previous action)
     * @return Filtered list of actions
     */
    virtual std::vector<ActionType> filter_actions(
        const std::vector<ActionType>& actions,
        const ActionType* last_action) const {
        // Default: no filtering
        return actions;
    }
};

/**
 * @brief Building blocks for A* algorithm with MSR kinematic model.
 *
 * This class provides the necessary functions to interface the MSR kinematic model
 * with the A* planner, including heuristics, successors, goal tests, and cost functions.
 */
class BuildingBlocks : public BuildingBlocksBase<MSR_Kinematic_Model, CompactState_MSR, Actions_MSR> {
public:
    // Type aliases to connect this building blocks to MSR robot model
    using RobotType = MSR_Kinematic_Model;
    using StateType = CompactState_MSR;
    using ActionType = Actions_MSR;

    // Physical parameters (kept for backward compatibility, but not used in calculations)
    double length_of_extension;
    double bend_angle;
    double move_cost;
    double relative_move_actuator_cost;  // Relative cost multiplier for MF, MB, O actions (default: 1.0)

    /**
     * @brief Constructor with goal parameters.
     *
     * @param goal LinkPose specifying target link, position, and orientation
     * @param goal_tolerance_radius Position tolerance radius
     * @param goal_orientation_tolerance_angle Orientation tolerance in radians
     * @param move_cost_val Cost per move (default: 1.0)
     * @param relative_move_actuator_cost_val Relative cost multiplier for actuator actions MF, MB, O (default: 1.0)
     */
    BuildingBlocks(
        const LinkPose& goal,
        double goal_tolerance_radius = 1.0,
        double goal_orientation_tolerance_angle = 0.1,
        double move_cost_val = 1.0,
        double relative_move_actuator_cost_val = 1.0
    );

    /**
     * @brief Main heuristic function - dispatches to the appropriate heuristic.
     *
     * By default uses Euclidean heuristic. Can be configured to use other heuristics.
     *
     * @param node Node to evaluate
     * @return Estimated cost to goal
     */
    double heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const override;

    /**
     * @brief Euclidean heuristic using Euclidean distance.
     *
     * Estimates cost to goal based on distance and angular difference.
     *
     * @param node Node to evaluate
     * @return Estimated cost to goal
     */
    double euclidean_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const;

    /**
     * @brief Angular heuristic - minimal number of bends required to reach goal orientation.
     *
     * @param node Node to evaluate
     * @return Estimated cost based on angular distance
     */
    double angular_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const;

    /**
     * @brief Distance heuristic - minimal number of extensions to reach closest point to goal.
     *
     * @param node Node to evaluate
     * @return Estimated cost based on Euclidean distance
     */
    double distance_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const;

    /**
     * @brief No heuristic - always returns zero (Dijkstra's algorithm).
     *
     * @param node Node to evaluate
     * @return Always returns 0
     */
    double no_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const;

    /**
     * @brief Contraction heuristic - number of non-contracted links times two.
     *
     * If the current link isn't contracted, add 1.
     *
     * @param node Node to evaluate
     * @return Estimated cost based on number of non-contracted links
     */
    double contraction_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const;

    /**
     * @brief Euclidean Global heuristic - considers future states within lookahead range.
     *
     * This heuristic calculates the minimum of:
     * 1. Current euclidean heuristic
     * 2. For each possible action sequence within the lookahead range:
     *    - Action cost + Euclidean heuristic at resulting state
     *
     * Only considers valid actions on contracted links within actuator movement range.
     *
     * @param node Node to evaluate
     * @param lookahead The lookahead depth (number of actuator moves to consider)
     * @return Minimum estimated cost considering future states
     */
    double euclidean_global_heuristic(const Node<CompactState_MSR, Actions_MSR>& node, int lookahead) const;

    /**
     * @brief Obstacle-aware heuristic using visibility graph shortest path distance.
     *
     * Same formula as euclidean_heuristic but replaces straight-line Euclidean distance
     * with the shortest obstacle-free path distance. This is admissible since
     * obstacle-aware distance >= Euclidean distance.
     *
     * @param node Node to evaluate
     * @return Estimated cost to goal
     */
    double obstacle_aware_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const;

    /**
     * @brief Initialize obstacle-aware distance computation.
     *
     * Builds a visibility graph from buffered obstacle vertices and pre-computes
     * shortest path distances from the goal using Dijkstra.
     *
     * @param obstacles List of obstacles
     * @param borders Environment borders
     * @param clearance Environment clearance
     * @param robot_radius Maximum robot radius for buffering
     */
    void initialize_obstacle_aware_distance(
        const ObstacleList& obstacles,
        const std::array<double, 4>& borders,
        double clearance,
        double robot_radius);

    /**
     * @brief Partial abstraction heuristic - uses a separate A* planner with abstracted collision detection.
     *
     * Runs an A* search from the current state to the goal using MSRAbstractedCollisionDetection.
     * The search is reset for each call, but the collision cache is preserved between calls.
     *
     * @param node Node to evaluate
     * @return Number of actions (g-value) to reach goal, or infinity if no path found
     */
    double partial_abstraction_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const;

    /**
     * @brief Initialize partial abstraction heuristic planner.
     *
     * Must be called after collision detector is set.
     *
     * @param num_links Number of links to check in abstracted collision detection
     * @param check_end_effector Whether to always check end effector
     * @param randomly_select_link Whether to randomly select links
     * @param log_enabled Whether to log initialization details (default: true)
     * @param astar_weight A* weight for the heuristic solver (default: 1.0)
     * @param max_nodes Maximum node expansions for heuristic solver (default: 100000)
     * @param collision_cache_enabled Whether to enable collision caching (default: true)
     * @param random_seed Random seed for deterministic RNG (default: 42)
     */
    void initialize_partial_abstraction_heuristic(
        int num_links,
        bool check_end_effector,
        bool randomly_select_link,
        bool log_enabled = true,
        double astar_weight = 1.0,
        int max_nodes = 100000,
        bool collision_cache_enabled = true,
        unsigned int random_seed = 42);

    /**
     * @brief Get vector of heuristic functions for MHA* algorithm.
     *
     * Returns a vector containing heuristics based on configuration.
     * If use_partial_abstraction is true, includes partial abstraction heuristic.
     *
     * @param use_partial_abstraction Whether to include partial abstraction heuristic
     * @return Vector of heuristic functions
     */
    std::vector<std::function<double(const Node<CompactState_MSR, Actions_MSR>&)>>
    get_mhastar_heuristics(bool use_partial_abstraction = false);

    /**
     * @brief Get Euclidean Global heuristic cache statistics.
     * @return Cache statistics (hits, misses, size, hit rate)
     */
    ValueCache<CompactState_MSR, double, CompactState_MSR::Hash>::CacheStats
    get_euclidean_global_cache_stats() const;

    /**
     * @brief Clear the Euclidean Global heuristic cache.
     */
    void clear_euclidean_global_cache();

    /**
     * @brief Enable or disable collision checking in Euclidean Global heuristic.
     * @param enabled If true, only collision-free states are considered
     */
    void set_heuristic_collision_check_enabled(bool enabled);

    /**
     * @brief Set FK cache mode for end-effector tip caching.
     *
     * Caches end-effector position/orientation in CompactState to avoid
     * redundant forward kinematics in heuristic() and is_goal().
     *
     * @param mode 0 = disabled (full FK every evaluation)
     *             1 = tip_cache (full FK in successors, cached for heuristic/goal)
     *             2 = incremental (O(1) tip update per child, default)
     */
    void set_fk_cache_mode(int mode) { fk_cache_mode_ = mode; }

    /**
     * @brief Set minimum actuator link for progressive range restriction.
     * When set > 0, the actuator cannot move backward below this link index.
     * @param link Minimum link index (0 = no restriction)
     */
    void set_min_actuator_link(int link) { min_actuator_link_ = link; }
    int get_min_actuator_link() const { return min_actuator_link_; }

    /**
     * @brief Check if collision checking is enabled in Euclidean Global heuristic.
     */
    bool is_heuristic_collision_check_enabled() const;

    /**
     * @brief Generate successor states from current node.
     *
     * @param node Current node
     * @return Vector of (action, new_state, cost) tuples
     */
    std::vector<std::tuple<Actions_MSR, CompactState_MSR, double>>
    successors(const Node<CompactState_MSR, Actions_MSR>& node) const override;

    /**
     * @brief Generate successor states using macro actions.
     *
     * Overloaded version that accepts macro actions instead of primitive actions.
     * Each macro action is expanded and executed as a sequence of primitive actions.
     *
     * @param node Current node (with MacroActionMSR as action type)
     * @param macro_actions Vector of macro actions to try
     * @return Vector of (macro_action, new_state, cost) tuples
     */
    std::vector<std::tuple<MacroActionMSR, CompactState_MSR, double>>
    successors(const Node<CompactState_MSR, MacroActionMSR>& node,
               const std::vector<MacroActionMSR>& macro_actions) const;

    /**
     * @brief Calculate cost of an action.
     *
     * Applies relative_move_actuator_cost multiplier to MF, MB, and O actions.
     * Other actions (B, E, C) use the base move_cost.
     *
     * @param state Current state
     * @param prev_state Previous state
     * @param action Action taken
     * @return Cost of the action
     */
    double cost(
        const CompactState_MSR& state,
        const CompactState_MSR& prev_state,
        Actions_MSR action
    ) const override;

    /**
     * @brief Check if node represents goal state.
     *
     * @param node Node to check
     * @return true if node is at goal
     */
    bool is_goal(const Node<CompactState_MSR, Actions_MSR>& node) const override;

    /**
     * @brief Check if node represents goal state (macro action variant).
     *
     * @param node Node to check (with MacroActionMSR as action type)
     * @return true if node is at goal
     */
    bool is_goal(const Node<CompactState_MSR, MacroActionMSR>& node) const;

    /**
     * @brief Heuristic function for macro action nodes.
     *
     * @param node Node to evaluate (with MacroActionMSR as action type)
     * @return Estimated cost to goal
     */
    double heuristic(const Node<CompactState_MSR, MacroActionMSR>& node) const;

    /**
     * @brief Edge evaluation function for primitive action nodes (collision checking).
     *
     * @param node Current node (with Actions_MSR as action type)
     * @param prev_node Previous node
     * @return true if edge is valid (no collision)
     */
    bool edge_evaluation(
        const Node<CompactState_MSR, Actions_MSR>& node,
        const Node<CompactState_MSR, Actions_MSR>& prev_node
    ) const override;

    /**
     * @brief Edge evaluation function for macro action nodes (collision checking).
     *
     * Checks collision for the entire macro action execution path.
     *
     * @param node Current node (with MacroActionMSR as action type)
     * @param prev_node Previous node
     * @return true if edge is valid (no collision)
     */
    bool edge_evaluation(
        const Node<CompactState_MSR, MacroActionMSR>& node,
        const Node<CompactState_MSR, MacroActionMSR>& prev_node
    ) const;

    /**
     * @brief Pop item from open list (for A* interface).
     *
     * @param open_list The open list (map of nodes to f/g values)
     * @return Pair of (node, (f_value, g_value))
     */
    std::pair<std::shared_ptr<Node<MSR_Kinematic_Model, Actions_MSR>>, std::pair<double, double>>
    pop_from_open_list(
        std::map<std::shared_ptr<Node<MSR_Kinematic_Model, Actions_MSR>>, std::pair<double, double>>& open_list
    ) const;

protected:
    /**
     * @brief Filter actions based on previous action (match Python logic).
     *
     * @param actions List of actions to filter
     * @param last_action Previous action (nullptr if no previous action)
     * @return Filtered list of actions
     */
    std::vector<Actions_MSR> filter_actions(
        const std::vector<Actions_MSR>& actions,
        const Actions_MSR* last_action) const;

private:
    // Obstacle-aware distance computation
    std::unique_ptr<ObstacleAwareDistance> obstacle_aware_distance_;
    bool obstacle_aware_initialized_ = false;

    // Partial abstraction heuristic components
    mutable std::unique_ptr<AstarAgent<CompactState_MSR, Actions_MSR>> heuristic_planner_;
    mutable std::shared_ptr<MSRAbstractedCollisionDetection<MSR_Kinematic_Model>> abstracted_collision_detector_;
    mutable std::unique_ptr<BuildingBlocks> heuristic_building_blocks_;
    bool partial_abstraction_initialized_ = false;

    // Statistics for partial abstraction heuristic performance profiling
    mutable int heuristic_total_calls_ = 0;
    mutable int heuristic_total_expansions_ = 0;
    mutable double heuristic_total_time_ms_ = 0.0;

    // Euclidean Global heuristic cache
    mutable ValueCache<CompactState_MSR, double, CompactState_MSR::Hash> euclidean_global_cache_;

    // Whether to check collision in Euclidean Global heuristic
    bool heuristic_collision_check_enabled_ = false;

    // FK cache mode: 0=none, 1=tip_cache, 2=incremental (default)
    int fk_cache_mode_ = 2;

    // Progressive actuator range restriction: actuator cannot move below this link
    int min_actuator_link_ = 0;

    /**
     * @brief Helper to calculate euclidean heuristic value from a robot state directly.
     * @param robot The robot state
     * @return Estimated cost to goal based on euclidean distance and angular difference
     */
    double euclidean_heuristic_from_robot(const MSR_Kinematic_Model& robot) const;

    /**
     * @brief Helper to calculate euclidean heuristic from end effector pose.
     * @param end_position End effector position
     * @param end_orientation End effector orientation (unit vector)
     * @return Estimated cost to goal based on euclidean distance and angular difference
     */
    double euclidean_heuristic_from_pose(
        const std::array<double, 3>& end_position,
        const std::array<double, 3>& end_orientation) const;

    /**
     * @brief Calculate incremental effect of a link state change on end effector pose.
     *
     * Given the current end effector pose and the pose at a link where an action is applied,
     * calculates the new end effector pose after the action. This is more efficient than
     * recalculating full forward kinematics because links after the action point don't change
     * relative to the action link.
     *
     * @param current_end_pos Current end effector position
     * @param current_end_angle Current end effector angle
     * @param link_pos Position of the link where action is applied
     * @param link_angle Angle at the link where action is applied
     * @param old_state Old state of the link
     * @param new_state New state of the link after action
     * @param[out] new_end_pos New end effector position
     * @param[out] new_end_angle New end effector angle
     */
    void calculate_incremental_end_effector(
        const std::array<double, 3>& current_end_pos,
        double current_end_angle,
        const std::array<double, 3>& link_pos,
        double link_angle,
        LinkStateEnum old_state,
        LinkStateEnum new_state,
        std::array<double, 3>& new_end_pos,
        double& new_end_angle) const;

    /**
     * @brief Helper to check if a hypothetical state would be in collision.
     * Uses the collision detector if available.
     * @param robot The robot state to check
     * @return true if in collision or if collision detector unavailable, false if collision-free
     */
    bool is_state_in_collision(MSR_Kinematic_Model& robot) const;
};

// ============================================================================
// Template implementations for BuildingBlocksBase
// ============================================================================

template<typename RobotType, typename StateType, typename ActionType>
bool BuildingBlocksBase<RobotType, StateType, ActionType>::is_at_goal(
    const LinkPose& link_pose) const {

    double dist = MSR_Utils::calc_dist(link_pose.position, goal_pose.position);
    double angular_dist = MSR_Utils::calc_angular_dist(link_pose.orientation, goal_pose.orientation);
    
    // Track and report only when finding closer states (only if logging enabled)
    double total_dist = dist + angular_dist;
    if (logging_enabled_ && total_dist < minimal_distance_from_goal) {
        minimal_distance_from_goal = total_dist;
        double angular_dist_deg = angular_dist * 180.0 / M_PI;
        std::cout << "Distance to goal: " << dist << ", Angular distance: " << angular_dist_deg << " deg" << std::endl;
    }
    
    return (dist <= goal_tolerance_radius) && (angular_dist <= goal_orientation_tolerance_angle);
}
