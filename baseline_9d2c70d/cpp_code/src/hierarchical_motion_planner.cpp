#include "hierarchical_motion_planner.hpp"
#include "msr_abstracted_collision_detection.hpp"
#include <iostream>
#include <chrono>

HierarchicalMotionPlanner::HierarchicalMotionPlanner(const std::string& json_filename)
    : config_(MotionPlannerConfig::fromJsonFile(json_filename)) {
    initialize();
}

HierarchicalMotionPlanner::HierarchicalMotionPlanner(const MotionPlannerConfig& config)
    : config_(config) {
    initialize();
}

void HierarchicalMotionPlanner::initialize() {
    std::cout << "Initializing hierarchical motion planner..." << std::endl;

    // RoadmapRobot constructor will automatically compute the end-effector position
    // from the initial MSR robot configuration, so we don't need to modify the config
    // Just use the original config as-is

    // Create initial MSR robot to log its end-effector position
    MSR_Kinematic_Model initial_msr(config_);
    initial_msr.forward_kinematics();
    auto ee_pose = initial_msr.get_link_pose(-1);  // -1 = end-effector

    std::cout << "  - Initial MSR end-effector at: ["
              << ee_pose.position[0] << ", "
              << ee_pose.position[1] << ", "
              << ee_pose.position[2] << "]" << std::endl;

    // Create roadmap planner with original config
    // RoadmapRobot will compute the same EE position from the MSR base
    roadmap_planner_ = std::make_unique<MotionPlanner<RoadmapRobot, BuildingBlocks_Roadmap>>(config_);

    // Create shared collision detector for MSR segments to preserve cache across waypoints
    double min_robot_radius = MSR_Kinematic_Model::contracted_link_radius;
    double max_robot_radius = MSR_Kinematic_Model::extended_link_radius;
    ObstacleGrid obstacle_grid(min_robot_radius, max_robot_radius,
                                config_.clearance, config_.borders, config_.obstacles);

    // Check if robot type is MSR_Partial_Abstraction to enable partial abstraction for MSR segments
    bool use_partial_abstraction = (config_.robot_type == "MSR_Partial_Abstraction");

    if (use_partial_abstraction) {
        // Use abstracted collision detection for MSR segments
        auto abstracted_detector = std::make_shared<MSRAbstractedCollisionDetection<MSR_Kinematic_Model>>(
            obstacle_grid,
            config_.partial_abstraction_num_links,
            config_.partial_abstraction_check_end_effector,
            config_.partial_abstraction_randomly_select_link,
            false,  // disable_link_selection_cache
            config_.partial_abstraction_collision_cache_enabled,
            true,   // reselect_links_every_call - for diversity
            config_.random_seed  // Use random seed from configuration
        );
        // Since we're using partial abstraction for planning, don't cache non-collisions
        abstracted_detector->set_is_abstracted(true);
        abstracted_detector->set_quick_collision_detection(config_.quick_collision_detection);
        shared_collision_detector_ = abstracted_detector;

        std::cout << "  - Created shared PARTIAL ABSTRACTION collision detector for MSR segments" << std::endl;
        std::cout << "    - Checking " << config_.partial_abstraction_num_links << " links per collision check" << std::endl;
        if (config_.partial_abstraction_check_end_effector) {
            std::cout << "    - End effector always checked" << std::endl;
        }
        if (config_.partial_abstraction_randomly_select_link) {
            std::cout << "    - Links randomly selected on every collision check" << std::endl;
        }
        std::cout << "    - Cache " << (config_.partial_abstraction_collision_cache_enabled ? "enabled" : "disabled") << std::endl;
        std::cout << "    - Quick collision detection: " << (config_.quick_collision_detection ? "enabled" : "disabled") << std::endl;
    } else {
        // Use standard collision detection for MSR segments
        shared_collision_detector_ = std::make_shared<MSRCollisionDetection<MSR_Kinematic_Model>>(
            obstacle_grid,
            config_.collision_cache_flag
        );
        shared_collision_detector_->set_quick_collision_detection(config_.quick_collision_detection);
        std::cout << "  - Created shared collision detector (cache "
                  << (config_.collision_cache_flag ? "enabled" : "disabled") << ")" << std::endl;
        std::cout << "  - Quick collision detection: " << (config_.quick_collision_detection ? "enabled" : "disabled") << std::endl;
    }

    std::cout << "Hierarchical planner initialized successfully" << std::endl;
    std::cout.flush();
}

int HierarchicalMotionPlanner::getExpandedNodes() const {
    return hierarchical_result_ ? hierarchical_result_->node_expansions : 0;
}

LinkPose HierarchicalMotionPlanner::roadmapNodeToLinkPose(
    const std::shared_ptr<Roadmap::Roadmap_node>& node) const {

    if (!node) {
        throw std::runtime_error("Cannot convert null roadmap node to LinkPose");
    }

    return node->getPose();  // getPose() already returns LinkPose
}

MSR_Kinematic_Model HierarchicalMotionPlanner::createMSRAtPose(const LinkPose& pose) const {
    // Create a modified config for MSR with the specified pose as base
    MotionPlannerConfig msr_config = config_;
    msr_config.robot_type = "MSR_Kinematic_Model";
    msr_config.base_position = pose.position;
    msr_config.base_orientation = pose.orientation;

    // Create MSR robot at this configuration
    MSR_Kinematic_Model robot(msr_config);

    return robot;
}

bool HierarchicalMotionPlanner::planSegment(
    const LinkPose& start_pose,
    const LinkPose& goal_pose,
    const MSRStateType& initial_state,
    std::vector<MSRActionType>& segment_actions,
    std::vector<MSRStateType>& segment_states,
    double& segment_cost,
    int& segment_nodes_expanded,
    bool is_final_waypoint,
    const std::string& waypoint_prefix) {
    if (!waypoint_prefix.empty()) {
        std::cout << "\n" << waypoint_prefix << std::endl;
    }
    std::cout << "  Planning segment:" << std::endl;
    std::cout << "    Start EE: [" << start_pose.position[0] << ", "
              << start_pose.position[1] << ", " << start_pose.position[2] << "]" << std::endl;
    std::cout << "    Goal EE:  [" << goal_pose.position[0] << ", "
              << goal_pose.position[1] << ", " << goal_pose.position[2] << "]" << std::endl;

    // Create MSR config for this segment
    // Base position stays at original robot base (from config)
    // Start pose represents where the end-effector should begin (achieved via initial state)
    // Goal pose represents where the end-effector should end up
    MotionPlannerConfig segment_config = config_;
    segment_config.robot_type = "MSR_Kinematic_Model";
    // Keep original base position and orientation from config
    segment_config.goal_position = goal_pose.position;
    segment_config.goal_orientation = goal_pose.orientation;

    // Scale tolerance for intermediate waypoints
    if (!is_final_waypoint) {
        segment_config.tolerance_radius *= config_.roadmap_tolerance_scale;
        segment_config.orientation_tolerance_rad *= config_.roadmap_tolerance_scale;
        std::cout << "    Scaled tolerance (intermediate): "
                  << "radius=" << segment_config.tolerance_radius
                  << ", orientation=" << segment_config.orientation_tolerance_rad << " rad" << std::endl;
    } else {
        std::cout << "    Original tolerance (final): "
                  << "radius=" << segment_config.tolerance_radius
                  << ", orientation=" << segment_config.orientation_tolerance_rad << " rad" << std::endl;
    }

    // Create MSR planner for this segment
    MotionPlanner<MSR_Kinematic_Model, BuildingBlocks> msr_planner(segment_config);

    // Use shared collision detector to preserve cache across segments
    msr_planner.getBuildingBlocks()->set_collision_detector(shared_collision_detector_);

    // Set log prefix for progress logging during search
    if (!waypoint_prefix.empty()) {
        msr_planner.setLogPrefix(waypoint_prefix);
    }

    // Create initial robot with proper configuration from segment_config
    MSR_Kinematic_Model initial_robot_for_segment(segment_config);
    
    // Apply the state from previous segment to preserve link states and actuator
    // Parse the compact state and set each link's state
    const std::string& state_str = initial_state.link_states;
    size_t link_idx = 0;
    size_t pos = 0;
    
    while (pos < state_str.size() && link_idx < initial_robot_for_segment.links.size()) {
        size_t comma_pos = state_str.find(',', pos);
        if (comma_pos == std::string::npos) {
            comma_pos = state_str.size();
        }
        
        std::string state = state_str.substr(pos, comma_pos - pos);
        
        // Set link state (just the letter, ignore deltas for kinematic model)
        if (state[0] == 'E') {
            initial_robot_for_segment.links[link_idx].extend();
        } else if (state[0] == 'B' && state.size() > 1 && state[1] == 'R') {
            initial_robot_for_segment.links[link_idx].bend_right();
        } else if (state[0] == 'B' && state.size() > 1 && state[1] == 'L') {
            initial_robot_for_segment.links[link_idx].bend_left();
        } else {
            initial_robot_for_segment.links[link_idx].contract();
        }
        
        pos = comma_pos + 1;
        link_idx++;
    }
    
    // Set actuator state
    initial_robot_for_segment.actuator.current_link = initial_state.actuator_link;
    initial_robot_for_segment.actuator.is_oriented_right = initial_state.actuator_oriented_right;
    initial_robot_for_segment.actuator.is_oriented_left = !initial_state.actuator_oriented_right;
    
    // Update kinematics
    initial_robot_for_segment.forward_kinematics();
    
    // Set this as the initial robot for the planner
    msr_planner.setInitialRobot(initial_robot_for_segment);

    // Solve segment
    auto result = msr_planner.solve();

    if (!result) {
        std::cerr << "    ✗ Segment planning failed" << std::endl;
        return false;
    }

    // Extract results (empty actions are valid when start == goal)
    segment_actions = result->actions;
    segment_states = result->states;
    segment_cost = result->cost;
    segment_nodes_expanded = result->node_expansions;

    if (segment_actions.empty()) {
        std::cout << "    ✓ Segment planned: 0 actions (start == goal), "
                  << "cost=" << segment_cost << ", "
                  << "nodes=" << segment_nodes_expanded << std::endl;
    } else {
        std::cout << "    ✓ Segment planned: " << segment_actions.size() << " actions, "
                  << "cost=" << segment_cost << ", "
                  << "nodes=" << segment_nodes_expanded << std::endl;
    }

    return true;
}

std::shared_ptr<HierarchicalMotionPlanner::HierarchicalFinalPath> HierarchicalMotionPlanner::solve() {
    hierarchical_result_ = std::make_shared<HierarchicalFinalPath>();

    std::cout << "\n========================================" << std::endl;
    std::cout << "HIERARCHICAL MOTION PLANNING" << std::endl;
    std::cout << "========================================\n" << std::endl;

    auto total_start_time = std::chrono::high_resolution_clock::now();

    // Get the initial robot's end-effector pose
    MSR_Kinematic_Model initial_msr_robot(config_);
    initial_msr_robot.forward_kinematics();
    LinkPose initial_pose = initial_msr_robot.get_link_pose(-1);  // -1 = end-effector

    // ========================================
    // LEVEL 1: Waypoint Determination
    // ========================================
    if (config_.use_custom_waypoints && !config_.waypoints.empty()) {
        // Use custom waypoints directly - no roadmap planning needed
        std::cout << "LEVEL 1: Using Custom Waypoints" << std::endl;
        std::cout << "----------------------------------------" << std::endl;

        auto roadmap_start_time = std::chrono::high_resolution_clock::now();

        // Add the initial robot's end-effector pose as the start waypoint
        hierarchical_result_->roadmap_path.push_back(initial_pose);

        // Add all custom waypoints as intermediate waypoints
        for (const auto& waypoint : config_.waypoints) {
            LinkPose wp_pose;
            wp_pose.position = waypoint.first;
            wp_pose.orientation = waypoint.second;
            wp_pose.link_id = -1;  // Waypoints represent end-effector poses
            hierarchical_result_->roadmap_path.push_back(wp_pose);
        }

        // Add the goal from JSON configuration as the final waypoint
        LinkPose goal_pose;
        goal_pose.position = config_.goal_position;
        goal_pose.orientation = config_.goal_orientation;
        goal_pose.link_id = -1;  // Goal is for end-effector
        hierarchical_result_->roadmap_path.push_back(goal_pose);

        auto roadmap_end_time = std::chrono::high_resolution_clock::now();
        hierarchical_result_->roadmap_time_sec =
            std::chrono::duration<double>(roadmap_end_time - roadmap_start_time).count();

        hierarchical_result_->roadmap_cost = 0.0;  // No roadmap search cost
        hierarchical_result_->roadmap_nodes_expanded = 0;  // No roadmap search

        // Populate roadmap_nodes for visualization (same as roadmap_path for custom waypoints)
        hierarchical_result_->roadmap_nodes = hierarchical_result_->roadmap_path;

        // Create edges between consecutive waypoints for visualization
        for (size_t i = 0; i < hierarchical_result_->roadmap_nodes.size() - 1; ++i) {
            hierarchical_result_->roadmap_edges.push_back({i, i + 1});
        }

        std::cout << "\n✓ Using custom waypoints:" << std::endl;
        std::cout << "  - Custom waypoints: " << config_.waypoints.size() << std::endl;
        std::cout << "  - Total path nodes: " << hierarchical_result_->roadmap_path.size() << " (start + waypoints + goal)" << std::endl;
        std::cout << "  - Total waypoint nodes: " << hierarchical_result_->roadmap_nodes.size() << std::endl;
        std::cout << "  - Waypoint path edges: " << hierarchical_result_->roadmap_edges.size() << std::endl;
        std::cout << "  - Goal: [" << config_.goal_position[0] << ", "
                  << config_.goal_position[1] << ", " << config_.goal_position[2] << "]" << std::endl;
        std::cout << "  - Time: " << hierarchical_result_->roadmap_time_sec << " sec" << std::endl;
    } else {
        // Use roadmap planning to generate waypoints
        std::cout << "LEVEL 1: Roadmap Planning" << std::endl;
        std::cout << "----------------------------------------" << std::endl;

        auto roadmap_start_time = std::chrono::high_resolution_clock::now();
        auto roadmap_result = roadmap_planner_->solve();
        auto roadmap_end_time = std::chrono::high_resolution_clock::now();

        hierarchical_result_->roadmap_time_sec =
            std::chrono::duration<double>(roadmap_end_time - roadmap_start_time).count();

        if (!roadmap_result || roadmap_result->actions.empty()) {
            std::cerr << "\n✗ Roadmap planning failed - no high-level path found" << std::endl;
            return nullptr;
        }

        // Extract roadmap path (actions are actually the roadmap nodes)
        hierarchical_result_->roadmap_cost = roadmap_result->cost;
        hierarchical_result_->roadmap_nodes_expanded = roadmap_result->node_expansions;

        std::cout << "\n✓ Roadmap path found:" << std::endl;
        std::cout << "  - Waypoints: " << roadmap_result->actions.size() << std::endl;
        std::cout << "  - Cost: " << hierarchical_result_->roadmap_cost << std::endl;
        std::cout << "  - Nodes expanded: " << hierarchical_result_->roadmap_nodes_expanded << std::endl;
        std::cout << "  - Time: " << hierarchical_result_->roadmap_time_sec << " sec" << std::endl;

        // Convert roadmap actions (which are node pointers) to LinkPoses
        // First, add the initial robot's end-effector pose as the start waypoint
        hierarchical_result_->roadmap_path.push_back(initial_pose);

        // Then add all the roadmap waypoints
        for (const auto& action : roadmap_result->actions) {
            hierarchical_result_->roadmap_path.push_back(roadmapNodeToLinkPose(action));
        }

        // Also get all roadmap nodes for visualization
        auto roadmap = roadmap_planner_->getInitialRobot().getRoadmap();
        auto all_nodes = roadmap->get_nodes();
        for (const auto& node : all_nodes) {
            hierarchical_result_->roadmap_nodes.push_back(roadmapNodeToLinkPose(node));
        }

        std::cout << "  - Total roadmap nodes: " << hierarchical_result_->roadmap_nodes.size() << std::endl;

        // Get roadmap edges for visualization
        if (!roadmap->get_allow_dynamic_nodes()) {
            // Static mode: get pre-computed edges
            const auto& edges = roadmap->get_all_edges();
            for (const auto& [node1, node2] : edges) {
                // Find indices of nodes in all_nodes vector
                auto it1 = std::find(all_nodes.begin(), all_nodes.end(), node1);
                auto it2 = std::find(all_nodes.begin(), all_nodes.end(), node2);
                if (it1 != all_nodes.end() && it2 != all_nodes.end()) {
                    size_t idx1 = std::distance(all_nodes.begin(), it1);
                    size_t idx2 = std::distance(all_nodes.begin(), it2);
                    hierarchical_result_->roadmap_edges.push_back({idx1, idx2});
                }
            }
            std::cout << "  - Total roadmap edges: " << hierarchical_result_->roadmap_edges.size() << std::endl;
        } else {
            // Dynamic mode: output edges from the solution path
            if (roadmap_result && !roadmap_result->states.empty()) {
                for (size_t i = 0; i < roadmap_result->states.size() - 1; ++i) {
                    // Find indices of consecutive nodes in path
                    auto it1 = std::find(all_nodes.begin(), all_nodes.end(), roadmap_result->states[i]);
                    auto it2 = std::find(all_nodes.begin(), all_nodes.end(), roadmap_result->states[i + 1]);
                    if (it1 != all_nodes.end() && it2 != all_nodes.end()) {
                        size_t idx1 = std::distance(all_nodes.begin(), it1);
                        size_t idx2 = std::distance(all_nodes.begin(), it2);
                        hierarchical_result_->roadmap_edges.push_back({idx1, idx2});
                    }
                }
                std::cout << "  - Solution path edges: " << hierarchical_result_->roadmap_edges.size() << std::endl;
            }
        }
    }

    // ========================================
    // LEVEL 2: Detailed MSR Planning
    // ========================================
    std::cout << "\n\nLEVEL 2: Detailed MSR Planning" << std::endl;
    std::cout << "----------------------------------------" << std::endl;
    std::cout << "Planning detailed paths for " << (hierarchical_result_->roadmap_path.size() - 1)
              << " segments...\n" << std::endl;

    auto msr_start_time = std::chrono::high_resolution_clock::now();

    hierarchical_result_->cost = 0.0;
    hierarchical_result_->node_expansions = hierarchical_result_->roadmap_nodes_expanded;

    // Add initial state (at first waypoint)
    MSR_Kinematic_Model initial_robot = createMSRAtPose(hierarchical_result_->roadmap_path[0]);
    hierarchical_result_->states.push_back(initial_robot.toCompactState());

    // Plan each segment between consecutive waypoints
    for (size_t i = 0; i < hierarchical_result_->roadmap_path.size() - 1; ++i) {
        const LinkPose& start_pose = hierarchical_result_->roadmap_path[i];
        const LinkPose& goal_pose = hierarchical_result_->roadmap_path[i + 1];

        std::vector<MSRActionType> segment_actions;
        std::vector<MSRStateType> segment_states;
        double segment_cost = 0.0;
        int segment_nodes_expanded = 0;

        // Get the current state (last state in the hierarchical result)
        // This ensures actuator position/orientation is preserved from previous segment
        MSRStateType current_state = hierarchical_result_->states.back();

        // Determine if this is the final waypoint
        bool is_final_waypoint = (i == hierarchical_result_->roadmap_path.size() - 2);

        // Create waypoint progress prefix for logging
        // Waypoints numbered 1 to (total-1), excluding start but including goal
        // Final segment shows "Goal" instead of waypoint number
        std::string waypoint_prefix;
        size_t total_waypoints = hierarchical_result_->roadmap_path.size() - 1;  // Exclude start only
        if (is_final_waypoint) {
            waypoint_prefix = "Goal (" + std::to_string(total_waypoints) + "/" +
                              std::to_string(total_waypoints) + "): ";
        } else {
            size_t current_waypoint = i + 1;  // First intermediate waypoint is 1
            waypoint_prefix = "Waypoint " + std::to_string(current_waypoint) + "/" +
                              std::to_string(total_waypoints) + ": ";
        }

        bool success = planSegment(
            start_pose,
            goal_pose,
            current_state,
            segment_actions,
            segment_states,
            segment_cost,
            segment_nodes_expanded,
            is_final_waypoint,
            waypoint_prefix
        );

        if (!success) {
            std::cerr << "\n✗ Failed to plan segment " << i << " (from waypoint " << i << " to " << (i+1) << ")" << std::endl;
            auto msr_end_time = std::chrono::high_resolution_clock::now();
            hierarchical_result_->msr_planning_time_sec =
                std::chrono::duration<double>(msr_end_time - msr_start_time).count();
            return nullptr;
        }

        // Append segment results
        hierarchical_result_->actions.insert(
            hierarchical_result_->actions.end(),
            segment_actions.begin(),
            segment_actions.end()
        );

        // Append states, skipping the first state (duplicates last state of previous segment)
        // For segments with 0 or 1 states (start == goal), skip appending
        if (segment_states.size() > 1) {
            hierarchical_result_->states.insert(
                hierarchical_result_->states.end(),
                segment_states.begin() + 1,  // Skip first state
                segment_states.end()
            );
        }

        hierarchical_result_->cost += segment_cost;
        hierarchical_result_->node_expansions += segment_nodes_expanded;
    }

    auto msr_end_time = std::chrono::high_resolution_clock::now();
    hierarchical_result_->msr_planning_time_sec =
        std::chrono::duration<double>(msr_end_time - msr_start_time).count();

    // ========================================
    // Summary
    // ========================================
    std::cout << "\n\n========================================" << std::endl;
    std::cout << "HIERARCHICAL PLANNING SUMMARY" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "\n✓ Hierarchical planning succeeded!\n" << std::endl;
    std::cout << "Roadmap Level:" << std::endl;
    std::cout << "  - Waypoints: " << hierarchical_result_->roadmap_path.size() << std::endl;
    std::cout << "  - Cost: " << hierarchical_result_->roadmap_cost << std::endl;
    std::cout << "  - Nodes expanded: " << hierarchical_result_->roadmap_nodes_expanded << std::endl;
    std::cout << "  - Time: " << hierarchical_result_->roadmap_time_sec << " sec" << std::endl;
    std::cout << "\nMSR Level:" << std::endl;
    std::cout << "  - Total actions: " << hierarchical_result_->actions.size() << std::endl;
    std::cout << "  - Total states: " << hierarchical_result_->states.size() << std::endl;
    std::cout << "  - Total cost: " << hierarchical_result_->cost << std::endl;
    std::cout << "  - Total nodes expanded: " << (hierarchical_result_->node_expansions - hierarchical_result_->roadmap_nodes_expanded) << std::endl;
    std::cout << "  - Time: " << hierarchical_result_->msr_planning_time_sec << " sec" << std::endl;
    std::cout << "\nOverall:" << std::endl;
    std::cout << "  - Combined nodes expanded: " << hierarchical_result_->node_expansions << std::endl;
    std::cout << "  - Total time: " << (hierarchical_result_->roadmap_time_sec + hierarchical_result_->msr_planning_time_sec) << " sec" << std::endl;
    std::cout << "========================================\n" << std::endl;

    return hierarchical_result_;
}
