#pragma once

#include "motion_planner.hpp"
#include "roadmap.hpp"
#include "msr_kinematic_model.hpp"
#include "building_blocks.hpp"
#include "msr_collision_detection.hpp"
#include <vector>
#include <memory>

/**
 * @brief Hierarchical motion planner that combines roadmap and detailed MSR planning
 *
 * This planner operates in two levels:
 * 1. High-level: Uses MotionPlanner<RoadmapRobot, BuildingBlocks_Roadmap> to generate waypoints
 * 2. Low-level: Uses MotionPlanner<MSR_Kinematic_Model, BuildingBlocks> to generate detailed actions between waypoints
 *
 * The result contains both the roadmap path and the detailed MSR actions.
 */
class HierarchicalMotionPlanner {
public:
    using MSRStateType = typename MSR_Kinematic_Model::StateType;
    using MSRActionType = typename MSR_Kinematic_Model::ActionType;
    using RoadmapStateType = typename RoadmapRobot::StateType;
    using RoadmapActionType = typename RoadmapRobot::ActionType;

    /**
     * @brief Extended result structure containing both roadmap path and detailed actions
     */
    struct HierarchicalFinalPath : public FinalPath<MSRStateType, MSRActionType> {
        // Additional roadmap-level data
        std::vector<LinkPose> roadmap_path;   // Waypoints from roadmap planner
        std::vector<LinkPose> roadmap_nodes;  // All roadmap nodes (for visualization)
        std::vector<std::pair<size_t, size_t>> roadmap_edges;  // Edges as node index pairs
        double roadmap_cost = 0.0;
        int roadmap_nodes_expanded = 0;
        double roadmap_time_sec = 0.0;
        double msr_planning_time_sec = 0.0;

        // Constructor
        HierarchicalFinalPath() : FinalPath<MSRStateType, MSRActionType>() {}
    };

    /**
     * @brief Constructor from JSON file
     *
     * @param json_filename Path to configuration file
     */
    explicit HierarchicalMotionPlanner(const std::string& json_filename);

    /**
     * @brief Constructor from configuration struct
     *
     * @param config Configuration struct
     */
    explicit HierarchicalMotionPlanner(const MotionPlannerConfig& config);

    /**
     * @brief Solve the hierarchical motion planning problem
     *
     * @return FinalPath with both roadmap and detailed MSR actions
     */
    std::shared_ptr<HierarchicalFinalPath> solve();

    /**
     * @brief Get the configuration
     */
    const MotionPlannerConfig& getConfig() const { return config_; }

    /**
     * @brief Get number of nodes expanded in last search (total across all levels)
     */
    int getExpandedNodes() const;

private:
    MotionPlannerConfig config_;

    // High-level roadmap planner
    std::unique_ptr<MotionPlanner<RoadmapRobot, BuildingBlocks_Roadmap>> roadmap_planner_;

    // Store the last hierarchical result
    std::shared_ptr<HierarchicalFinalPath> hierarchical_result_;

    // Shared collision detector for all MSR segments (preserves cache across waypoints)
    std::shared_ptr<ICollisionDetection<MSR_Kinematic_Model>> shared_collision_detector_;

    /**
     * @brief Initialize the hierarchical planner
     */
    void initialize();

    /**
     * @brief Convert roadmap node to LinkPose
     */
    LinkPose roadmapNodeToLinkPose(const std::shared_ptr<Roadmap::Roadmap_node>& node) const;

    /**
     * @brief Plan detailed path between two waypoints using MSR planner
     *
     * @param start_pose Start waypoint from roadmap
     * @param goal_pose Goal waypoint from roadmap
     * @param initial_state Initial state for this segment (preserves actuator from previous segment)
     * @param segment_actions Output: actions for this segment
     * @param segment_states Output: states for this segment
     * @param is_final_waypoint Whether this is the final waypoint (affects tolerance)
     * @return true if segment planning succeeded
     */
    bool planSegment(
        const LinkPose& start_pose,
        const LinkPose& goal_pose,
        const MSRStateType& initial_state,
        std::vector<MSRActionType>& segment_actions,
        std::vector<MSRStateType>& segment_states,
        double& segment_cost,
        int& segment_nodes_expanded,
        bool is_final_waypoint = false,
        const std::string& waypoint_prefix = ""
    );

    /**
     * @brief Create MSR robot at specified pose
     */
    MSR_Kinematic_Model createMSRAtPose(const LinkPose& pose) const;
};
