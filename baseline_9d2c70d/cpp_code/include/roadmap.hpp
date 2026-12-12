#ifndef ROADMAP_HPP
#define ROADMAP_HPP

#include <vector>
#include <memory>
#include <unordered_map>
#include <sstream>
#include "obstacle_grid.hpp"
#include "msr_kinematic_model.hpp"
#include "data_structures.hpp"

// Forward declaration
template<typename StateType>
class ICollisionDetection;

/**
 * @brief Roadmap class for implicit graph-based motion planning
 *
 * This class provides a roadmap structure for implicit graph planning where
 * successor nodes are generated dynamically during search.
 *
 * Pre-computed nodes (stored):
 * - Start pose
 * - Goal pose
 * - Obstacle vertices with discretized orientations
 *
 * Dynamic nodes (generated during search):
 * - Positions in direction of current orientation ± bend angles
 * - Each position has 3 orientations: forward, +bend, -bend
 *
 * Edges are validated during search via collision checking.
 * Edge cost is the number of bends between nodes.
 */
using Pose = LinkPose;
class Roadmap{
public:
    class Roadmap_node{
    public:
        Pose pose;
        bool is_obstacle_node;  // True if this node is at an obstacle vertex

        Roadmap_node(const Pose& p, bool is_obstacle = false)
            : pose(p), is_obstacle_node(is_obstacle) {}

        const Pose& getPose() const { return pose; }
        bool isObstacleNode() const { return is_obstacle_node; }
    };

private:
    std::shared_ptr<Roadmap_node> start_node;
    std::shared_ptr<Roadmap_node> goal_node;
    std::vector<std::shared_ptr<Roadmap_node>> obstacle_nodes;  // Nodes at obstacle vertices
    mutable std::vector<std::shared_ptr<Roadmap_node>> generated_nodes;  // Nodes generated during search

    // Roadmap configuration parameters
    int max_bends_;                   // Maximum number of bends for action generation
    double step_size_;                // Distance between positions when generating actions
    bool allow_dynamic_nodes_;        // Whether to allow dynamic node generation
    bool discretize_obstacle_orientations_;  // Whether obstacle nodes have discretized orientations

    // Pre-computed edges for static roadmap (node -> neighbors)
    std::unordered_map<std::shared_ptr<Roadmap_node>, std::vector<std::shared_ptr<Roadmap_node>>> neighbors_;

public:
    /**
     * @brief Constructor with start and goal poses
     * @param start_pose Starting pose
     * @param goal_pose Goal pose
     */
    Roadmap(const Pose& start_pose, const Pose& goal_pose);

    /**
     * @brief Constructor with start pose, goal pose, and obstacles
     * Generates obstacle nodes and optionally pre-computes visibility graph
     * @param start_pose Starting pose
     * @param goal_pose Goal pose
     * @param obstacle_grid Obstacle grid for collision checking
     * @param step_size Distance step for generating action positions
     * @param max_bends Maximum number of bends for action generation
     * @param allow_dynamic_nodes Whether to allow dynamic node generation (default: false)
     * @param discretize_obstacle_orientations Whether obstacle nodes have discretized orientations (default: false)
     * @param custom_waypoints Optional custom waypoint poses (default: empty). When provided, uses these instead of obstacle vertices
     */
    Roadmap(const Pose& start_pose, const Pose& goal_pose,
            const ObstacleGrid& obstacle_grid,
            double step_size, int max_bends,
            bool allow_dynamic_nodes = false,
            bool discretize_obstacle_orientations = true,
            const std::vector<Pose>& custom_waypoints = {});

    /**
     * @brief Destructor
     */
    ~Roadmap() = default;

    /**
     * @brief Get start node
     * @return Shared pointer to start node
     */
    std::shared_ptr<Roadmap_node> get_start_node() const { return start_node; }

    /**
     * @brief Get goal node
     * @return Shared pointer to goal node
     */
    std::shared_ptr<Roadmap_node> get_goal_node() const { return goal_node; }

    /**
     * @brief Get all obstacle nodes
     * @return Vector of obstacle vertex nodes
     */
    const std::vector<std::shared_ptr<Roadmap_node>>& get_obstacle_nodes() const { return obstacle_nodes; }

    /**
     * @brief Get all nodes (start, goal, obstacle nodes, and dynamically generated nodes)
     * @return Vector of all roadmap nodes
     */
    std::vector<std::shared_ptr<Roadmap_node>> get_nodes() const {
        std::vector<std::shared_ptr<Roadmap_node>> all_nodes;
        all_nodes.reserve(obstacle_nodes.size() + generated_nodes.size() + 2);
        all_nodes.push_back(start_node);
        all_nodes.push_back(goal_node);
        all_nodes.insert(all_nodes.end(), obstacle_nodes.begin(), obstacle_nodes.end());
        all_nodes.insert(all_nodes.end(), generated_nodes.begin(), generated_nodes.end());
        return all_nodes;
    }

    /**
     * @brief Add a generated node to the cache
     * @param node Node to add
     */
    void add_generated_node(std::shared_ptr<Roadmap_node> node) const {
        generated_nodes.push_back(node);
    }

    /**
     * @brief Get number of nodes in roadmap
     * @return Number of nodes (start + goal + obstacle nodes)
     */
    size_t size() const { return obstacle_nodes.size() + 2; }  // +2 for start and goal

    /**
     * @brief Get maximum bends parameter
     * @return Maximum number of bends
     */
    int get_max_bends() const { return max_bends_; }

    /**
     * @brief Get step size parameter
     * @return Step size for action generation
     */
    double get_step_size() const { return step_size_; }

    /**
     * @brief Get allow_dynamic_nodes flag
     * @return Whether dynamic node generation is allowed
     */
    bool get_allow_dynamic_nodes() const { return allow_dynamic_nodes_; }

    /**
     * @brief Get discretize_obstacle_orientations flag
     * @return Whether obstacle nodes have discretized orientations
     */
    bool get_discretize_obstacle_orientations() const { return discretize_obstacle_orientations_; }

    /**
     * @brief Get neighbors of a node (for static roadmap)
     * @param node Node to get neighbors for
     * @return Vector of neighbor nodes
     */
    std::vector<std::shared_ptr<Roadmap_node>> get_neighbors(std::shared_ptr<Roadmap_node> node) const {
        auto it = neighbors_.find(node);
        if (it != neighbors_.end()) {
            return it->second;
        }
        return {};
    }

    /**
     * @brief Get all edges in the roadmap (for static mode)
     * @return Vector of pairs representing directed edges (from_node, to_node)
     */
    std::vector<std::pair<std::shared_ptr<Roadmap_node>, std::shared_ptr<Roadmap_node>>> get_all_edges() const {
        std::vector<std::pair<std::shared_ptr<Roadmap_node>, std::shared_ptr<Roadmap_node>>> edges;
        for (const auto& [node, neighbors] : neighbors_) {
            for (const auto& neighbor : neighbors) {
                // Add all directed edges (graph is now directed, not undirected)
                edges.push_back({node, neighbor});
            }
        }
        return edges;
    }

    /**
     * @brief Calculate number of bends between two poses
     * @param pose1 First pose
     * @param pose2 Second pose
     * @return Number of bends (cost)
     */
    int calculate_bends(const Pose& pose1, const Pose& pose2) const;

    /**
     * @brief Check if movement direction from pose1 to pose2 is valid given pose1's orientation
     * Used to ensure movement aligns with orientation within bend constraints
     * @param from_pose Starting pose with orientation
     * @param to_pose Target pose
     * @return True if direction is within allowed bend angle range
     */
    bool is_direction_valid(const Pose& from_pose, const Pose& to_pose) const;

    /**
     * @brief Check if a displacement vector is valid for a given orientation
     * Used to check if a node can accept incoming edges from a certain direction
     * @param dx X component of displacement vector
     * @param dy Y component of displacement vector
     * @param pose Pose with orientation to check against
     * @return True if displacement direction is within allowed bend angle range of orientation
     */
    bool is_displacement_valid_for_orientation(double dx, double dy, const Pose& pose) const;

};

// =============================================================================
// Roadmap State and Action Types for A* Planning
// =============================================================================

/**
 * @brief State representation for roadmap-based planning.
 *
 * The state is simply a pointer to a roadmap node.
 */
using RoadmapState = std::shared_ptr<Roadmap::Roadmap_node>;

/**
 * @brief Action representation for roadmap-based planning.
 *
 * An action is a transition to a neighbor node.
 */
using RoadmapAction = std::shared_ptr<Roadmap::Roadmap_node>;

/**
 * @brief Convert RoadmapAction to string representation.
 *
 * For roadmap actions, we output the target node's pose.
 */
inline std::string toString(const RoadmapAction& action) {
    if (!action) return "null";
    const auto& pose = action->getPose();
    std::ostringstream oss;
    oss << "node[" << pose.position[0] << "," << pose.position[1] << "," << pose.position[2] << "]";
    return oss.str();
}

// =============================================================================
// BuildingBlocks_Roadmap for A* Planning with Roadmap
// =============================================================================

/**
 * @brief Building blocks for A* algorithm with roadmap-based planning.
 *
 * This class provides the necessary functions to interface the roadmap
 * with the A* planner. In roadmap planning, successors are simply the
 * neighboring nodes in the graph.
 *
 * Note: This class does NOT inherit from BuildingBlocksBase because Roadmap
 * is not a robot model - it's a graph structure. Instead, it provides the
 * same interface that A* expects.
 */
class BuildingBlocks_Roadmap {
public:
    // Type aliases for A* compatibility
    using StateType = RoadmapState;
    using ActionType = RoadmapAction;

    // Reference to the roadmap
    std::shared_ptr<Roadmap> roadmap;

    // Reference to obstacle grid for collision checking
    std::shared_ptr<ObstacleGrid> obstacle_grid;

    // Goal parameters
    LinkPose goal_pose;
    double goal_tolerance_radius;
    double goal_orientation_tolerance_angle;

    /**
     * @brief Constructor with roadmap, obstacle grid, and goal parameters.
     *
     * @param roadmap_ptr Shared pointer to the roadmap
     * @param obstacle_grid_ptr Shared pointer to obstacle grid for collision checking
     * @param goal LinkPose specifying target pose (should match roadmap's goal node)
     * @param goal_tolerance_radius Position tolerance radius
     * @param goal_orientation_tolerance_angle Orientation tolerance in radians
     */
    BuildingBlocks_Roadmap(
        std::shared_ptr<Roadmap> roadmap_ptr,
        std::shared_ptr<ObstacleGrid> obstacle_grid_ptr,
        const LinkPose& goal,
        double goal_tolerance_radius = 1.0,
        double goal_orientation_tolerance_angle = 0.1
    );

    /**
     * @brief Heuristic function - bend-based angular distance to goal.
     *
     * Returns the number of bends needed to align orientation with goal.
     *
     * @param node Node to evaluate
     * @return Estimated cost to goal (number of bends)
     */
    double heuristic(const Node<StateType, ActionType>& node) const;

    /**
     * @brief Generate successor states dynamically.
     *
     * Generates successors from:
     * 1. Obstacle nodes within max_bends angular distance
     * 2. New positions in direction of current orientation ± bend angles
     *    - For max_bends=2: creates 5 positions (0, ±1, ±2 bends)
     *    - Each position has 3 orientations (forward, +bend, -bend)
     *
     * @param node Current node
     * @return Vector of (action, new_state, cost) tuples
     */
    std::vector<std::tuple<ActionType, StateType, double>>
    successors(const Node<StateType, ActionType>& node) const;

    /**
     * @brief Check if node represents goal state.
     *
     * @param node Node to check
     * @return true if node is at goal
     */
    bool is_goal(const Node<StateType, ActionType>& node) const;

    /**
     * @brief Edge evaluation function with collision checking.
     *
     * Validates edge by checking if the straight line between
     * previous and current node positions is collision-free.
     *
     * @param node Current node
     * @param prev_node Previous node
     * @return true if edge is collision-free, false otherwise
     */
    bool edge_evaluation(
        const Node<StateType, ActionType>& node,
        const Node<StateType, ActionType>& prev_node
    ) const;

    /**
     * @brief Calculate cost of moving between nodes.
     *
     * Cost is the number of bends between poses.
     *
     * @param state Current state
     * @param prev_state Previous state
     * @param action Action taken (target node)
     * @return Cost of the edge (number of bends)
     */
    double cost(
        const StateType& state,
        const StateType& prev_state,
        ActionType action
    ) const;

    /**
     * @brief Set collision detector.
     *
     * Provided for compatibility with MotionPlanner interface.
     */
    template<typename StateType>
    void set_collision_detector(std::shared_ptr<ICollisionDetection<StateType>> detector) {
        // Not used for roadmap - collision checking uses obstacle_grid
    }

private:
    /**
     * @brief Check if a straight line between two positions intersects obstacles
     * @param pos1 First position (x, y)
     * @param pos2 Second position (x, y)
     * @return true if line is collision-free, false otherwise
     */
    bool is_line_collision_free(const std::array<double, 2>& pos1,
                                const std::array<double, 2>& pos2) const;

    /**
     * @brief Check if a position is in collision with obstacles
     * @param position Position to check (x, y)
     * @return true if position is collision-free, false otherwise
     */
    bool is_position_collision_free(const std::array<double, 2>& position) const;
};

// =============================================================================
// RoadmapRobot - Wrapper for MotionPlanner Template Compatibility
// =============================================================================

// Forward declaration
struct MotionPlannerConfig;

/**
 * @brief Roadmap "robot" wrapper for use with MotionPlanner template.
 *
 * This class wraps a Roadmap to provide the interface expected by the
 * MotionPlanner template (constructor from config, StateType/ActionType aliases,
 * and toCompactState() method).
 */
class RoadmapRobot {
public:
    using StateType = RoadmapState;
    using ActionType = RoadmapAction;

    std::shared_ptr<Roadmap> roadmap;
    std::shared_ptr<ObstacleGrid> obstacle_grid;

    /**
     * @brief Default constructor (creates empty roadmap).
     */
    RoadmapRobot() : roadmap(nullptr), obstacle_grid(nullptr) {}

    /**
     * @brief Constructor from MotionPlannerConfig.
     *
     * Creates a roadmap with obstacle vertex nodes only (no workspace discretization).
     * Nodes and edges are generated dynamically during search.
     *
     * @param config Configuration with roadmap parameters, start/goal poses, and obstacles
     */
    explicit RoadmapRobot(const MotionPlannerConfig& config);

    /**
     * @brief Get the initial state (start node of the roadmap).
     *
     * @return Initial state (pointer to start node)
     */
    StateType toCompactState() const {
        return roadmap->get_start_node();
    }

    /**
     * @brief Get the roadmap.
     *
     * @return Shared pointer to the roadmap
     */
    std::shared_ptr<Roadmap> getRoadmap() const {
        return roadmap;
    }

    /**
     * @brief Get the obstacle grid.
     *
     * @return Shared pointer to the obstacle grid
     */
    std::shared_ptr<ObstacleGrid> getObstacleGrid() const {
        return obstacle_grid;
    }
};



#endif // ROADMAP_HPP
