#include <iostream>
#include <sstream>
#include <fstream>
#include <chrono>
#include <memory>
#include <vector>
#include <algorithm>
#include "motion_planner.hpp"
#include "hierarchical_motion_planner.hpp"
#include "parallel_motion_planner.hpp"
#include "msr_actuator_only.hpp"
#include "building_blocks_actuator_only.hpp"
#include "utilities.hpp"
#include <atomic>
#include <stop_token>
#include <thread>

// Function to get current memory usage in MB
double getMemoryUsageMB() {
#ifdef __linux__
    // Read from /proc/self/status on Linux
    std::ifstream status_file("/proc/self/status");
    std::string line;
    while (std::getline(status_file, line)) {
        if (line.find("VmRSS:") == 0) {
            // Extract the memory value in kB
            std::istringstream iss(line.substr(7));
            double memory_kb;
            iss >> memory_kb;
            return memory_kb / 1024.0;  // Convert to MB
        }
    }
#endif
    return 0.0;  // Return 0 if unable to get memory on non-Linux systems
}

// Function to calculate optimal number of threads
// Takes minimum of requested threads and hardware concurrency
unsigned int calculateOptimalThreads(int requested_threads) {
    // Get hardware concurrency (number of concurrent threads supported by hardware)
    unsigned int hardware_threads = std::thread::hardware_concurrency();

    // If hardware_concurrency returns 0 (unable to detect), use a reasonable default
    if (hardware_threads == 0) {
        hardware_threads = 4;  // Reasonable default fallback
    }

    // If requested threads is 0 or negative, use all available hardware threads
    if (requested_threads <= 0) {
        return hardware_threads;
    }

    // Return minimum of requested and available threads
    return std::min(static_cast<unsigned int>(requested_threads), hardware_threads);
}

// Function to validate solution path with full collision detection
template<typename StateType, typename RobotType>
bool validateSolutionPath(
    const std::vector<StateType>& states,
    std::shared_ptr<ICollisionDetection<RobotType>> collision_detector
) {
    if (!collision_detector) {
        std::cerr << "Warning: No collision detector available for validation" << std::endl;
        return true;  // Assume valid if no detector
    }

    // Check each state and edge for collisions
    for (size_t i = 0; i < states.size(); ++i) {
        // Reconstruct robot from compact state
        RobotType robot = RobotType::fromCompactState(states[i]);

        // Check if current state is in collision
        if (collision_detector->is_state_in_collision(robot)) {
            std::cerr << "Validation failed: State " << i << " is in collision" << std::endl;
            return false;
        }

        // Check edge collision between consecutive states
        if (i > 0) {
            RobotType prev_robot = RobotType::fromCompactState(states[i - 1]);
            if (collision_detector->check_edge_collision(prev_robot, robot)) {
                std::cerr << "Validation failed: Edge from state " << (i - 1)
                          << " to state " << i << " is in collision" << std::endl;
                return false;
            }
        }
    }

    return true;  // All states and edges are collision-free
}

enum class PlannerType {
    SINGLE,
    HIERARCHICAL,
    PARALLEL
};

enum class SecondaryPlannerType {
    SINGLE,
    PARALLEL
};

// Shared result structure for all planner types
struct PlannerResult {
    bool success = false;
    std::shared_ptr<FinalPath<CompactState_MSR, Actions_MSR>> path;
    double memory_used = 0.0;

    // Robot planning fields
    int robot_nodes_expanded = 0;
    double robot_planning_time_sec = 0.0;
    std::string validation_output = "NaN";

    // Roadmap planning fields
    std::vector<LinkPose> roadmap_path;
    std::vector<LinkPose> roadmap_nodes;
    std::vector<std::pair<size_t, size_t>> roadmap_edges;
    double roadmap_cost = 0.0;
    int roadmap_nodes_expanded = 0;
    double roadmap_time_sec = 0.0;

    // Parallel-specific fields
    int winning_thread = -1;
    int num_threads = 0;

    PlannerResult() = default;

    // Helper to append results (for hierarchical planner with multiple segments)
    void append(const PlannerResult& other) {
        if (!other.success) {
            success = false;
            return;
        }

        if (!path) {
            path = other.path;
            robot_nodes_expanded = other.robot_nodes_expanded;
            memory_used = other.memory_used;
        } else {
            // Append actions and states from other path
            if (other.path) {
                path->actions.insert(path->actions.end(),
                                    other.path->actions.begin(),
                                    other.path->actions.end());
                // Skip first state of new segment (it's the same as last state of previous segment)
                if (!other.path->states.empty()) {
                    path->states.insert(path->states.end(),
                                       other.path->states.begin() + 1,
                                       other.path->states.end());
                }
                path->cost += other.path->cost;
                path->node_expansions += other.path->node_expansions;
                robot_nodes_expanded += other.robot_nodes_expanded;
                memory_used += other.memory_used;
            }
        }
        robot_planning_time_sec += other.robot_planning_time_sec;
        success = true;
    }
};

// Helper function to output PlannerResult in standardized format
void outputPlannerResult(const PlannerResult& result, const MotionPlannerConfig& config) {
    std::cout << "\n=== RESULT ===" << std::endl;
    std::cout << "success: " << (result.success ? "true" : "false") << std::endl;
    std::cout << "config: " << config.toCompactString() << std::endl;

    if (!result.success) {
        std::cout << "cost: inf" << std::endl;
        std::cout << "num_actions: 0" << std::endl;
        std::cout << "nodes_expanded: " << result.robot_nodes_expanded << std::endl;
        std::cout << "memory_mb: " << result.memory_used << std::endl;
        if (result.roadmap_time_sec > 0 || result.robot_planning_time_sec > 0) {
            std::cout << "roadmap_time_sec: " << result.roadmap_time_sec << std::endl;
            std::cout << "robot_planning_time_sec: " << result.robot_planning_time_sec << std::endl;
        }
        std::cout << "validation_test: " << result.validation_output << std::endl;
        std::cout << "=== END RESULT ===" << std::endl;
        return;
    }

    // Output roadmap-specific fields if present
    if (!result.roadmap_path.empty()) {
        std::cout << "roadmap_path: ";
        for (size_t i = 0; i < result.roadmap_path.size(); ++i) {
            if (i > 0) std::cout << "|";
            const auto& pose = result.roadmap_path[i];
            std::cout << pose.position[0] << "," << pose.position[1] << "," << pose.position[2] << ","
                      << pose.orientation[0] << "," << pose.orientation[1] << "," << pose.orientation[2];
        }
        std::cout << std::endl;
    }

    if (!result.roadmap_nodes.empty()) {
        std::cout << "roadmap_nodes: ";
        for (size_t i = 0; i < result.roadmap_nodes.size(); ++i) {
            if (i > 0) std::cout << "|";
            const auto& pose = result.roadmap_nodes[i];
            std::cout << pose.position[0] << "," << pose.position[1] << "," << pose.position[2] << ","
                      << pose.orientation[0] << "," << pose.orientation[1] << "," << pose.orientation[2];
        }
        std::cout << std::endl;
    }

    if (!result.roadmap_edges.empty()) {
        std::cout << "roadmap_edges: ";
        for (size_t i = 0; i < result.roadmap_edges.size(); ++i) {
            if (i > 0) std::cout << "|";
            std::cout << result.roadmap_edges[i].first << "," << result.roadmap_edges[i].second;
        }
        std::cout << std::endl;
    }

    // Output robot actions and states if present
    if (result.path) {
        std::cout << "actions: ";
        for (size_t i = 0; i < result.path->actions.size(); ++i) {
            if (i > 0) std::cout << ",";
            std::cout << toString(result.path->actions[i]);
        }
        std::cout << std::endl;

        std::cout << "states: ";
        for (size_t i = 0; i < result.path->states.size(); ++i) {
            if (i > 0) std::cout << "|";
            std::cout << result.path->states[i].link_states << ":"
                      << static_cast<int>(result.path->states[i].actuator_link) << ":"
                      << (result.path->states[i].actuator_oriented_right ? "1" : "0");
        }
        std::cout << std::endl;

        std::cout << "cost: " << result.path->cost << std::endl;
        std::cout << "num_actions: " << result.path->actions.size() << std::endl;
        std::cout << "nodes_expanded: " << result.path->node_expansions << std::endl;
    }

    std::cout << "memory_mb: " << result.memory_used << std::endl;

    // Output hierarchical-specific fields if present
    if (result.roadmap_cost > 0 || result.roadmap_nodes_expanded > 0) {
        std::cout << "roadmap_cost: " << result.roadmap_cost << std::endl;
        std::cout << "roadmap_nodes_expanded: " << result.roadmap_nodes_expanded << std::endl;
        std::cout << "roadmap_time_sec: " << result.roadmap_time_sec << std::endl;
        std::cout << "robot_planning_time_sec: " << result.robot_planning_time_sec << std::endl;
    }

    // Output parallel-specific fields if present
    if (result.winning_thread >= 0) {
        std::cout << "winning_thread: " << result.winning_thread << std::endl;
        std::cout << "num_threads: " << result.num_threads << std::endl;
    }

    std::cout << "validation_test: " << result.validation_output << std::endl;
    std::cout << "=== END RESULT ===" << std::endl;
}

PlannerType determinePlannerType(const MotionPlannerConfig& config) {
    // Check if standalone roadmap solving is requested
    // NOTE: solve_for_roadmap takes priority over use_roadmap
    // When both are true, we solve FOR roadmap only (not hierarchical planning)
    if (config.solve_for_roadmap) {
        return PlannerType::SINGLE;  // Will run roadmap planner only
    }
    
    bool is_roadmap_robot = (config.robot_type == "Roadmap");
    bool use_hierarchical = ((config.use_roadmap || config.use_custom_waypoints) && !is_roadmap_robot);

    if (use_hierarchical) {
        return PlannerType::HIERARCHICAL;
    }

    // Check if parallel runner is requested
    if (config.use_parallel_runner) {
        return PlannerType::PARALLEL;
    }

    // Default to single planner (covers Roadmap, Dynamic, Kinematic)
    return PlannerType::SINGLE;
}

SecondaryPlannerType determineSecondaryPlannerType(const MotionPlannerConfig& config) {
    // Check if parallel runner is requested for secondary planner
    if (config.use_parallel_runner) {
        return SecondaryPlannerType::PARALLEL;
    }
    return SecondaryPlannerType::SINGLE;
}

// Helper function to extract waypoints from roadmap PlannerResult
std::vector<LinkPose> getWaypointsFromRoadmap(const PlannerResult& roadmap_result) {
    return roadmap_result.roadmap_path;
}

// Helper function for main - extracts waypoints from roadmap result
std::vector<LinkPose> get_waypoints(const PlannerResult& roadmap_result) {
    return getWaypointsFromRoadmap(roadmap_result);
}

// Helper function to convert config waypoints to LinkPose vector
std::vector<LinkPose> getCustomWaypointsFromConfig(const MotionPlannerConfig& config) {
    std::vector<LinkPose> waypoints;
    for (const auto& wp : config.waypoints) {
        LinkPose pose;
        pose.position = wp.first;
        pose.orientation = wp.second;
        waypoints.push_back(pose);
    }
    return waypoints;
}

// Helper function to create modified config for waypoint segment
MotionPlannerConfig createWaypointConfig(const MotionPlannerConfig& base_config,
                                         const LinkPose& goal_waypoint) {
    MotionPlannerConfig segment_config = base_config;

    // Update goal to be the waypoint
    segment_config.goal_position = goal_waypoint.position;
    segment_config.goal_orientation = goal_waypoint.orientation;

    // Scale tolerances by roadmap_tolerance_scale for waypoint segments
    segment_config.tolerance_radius = base_config.tolerance_radius * base_config.roadmap_tolerance_scale;
    segment_config.orientation_tolerance_rad = base_config.orientation_tolerance_rad * base_config.roadmap_tolerance_scale;

    // Disable hierarchical planning for segments
    segment_config.use_roadmap = false;
    segment_config.use_custom_waypoints = false;

    return segment_config;
}

// Helper function to convert CompactState_MSR to initial_state string vector
// Uses the robot's own fromCompactState method to ensure consistency
std::vector<std::string> compactStateToInitialState(const CompactState_MSR& state) {
    // Use the robot's fromCompactState method to reconstruct the robot
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(state);

    // Get the link states using the robot's method
    return robot.get_link_states();
}

// Forward declarations
PlannerResult runSinglePlanner(const MotionPlannerConfig& config, double memory_before);
PlannerResult runParallelPlanner(const MotionPlannerConfig& config, double memory_before);

std::string readInput(int argc, char* argv[]) {
    std::string json_str;
    // If a command-line argument is provided, read from file
    // Otherwise, read from stdin
    if (argc > 1) {
        std::ifstream file(argv[1]);
        if (!file.is_open()) {
            throw std::runtime_error(std::string("Could not open file ") + argv[1]);
        }
        std::stringstream buffer;
        buffer << file.rdbuf();
        json_str = buffer.str();
    } else {
        // Read JSON from stdin until EOF marker
        std::string line;
        std::stringstream buffer;
        while (std::getline(std::cin, line)) {
            // Check for EOF marker
            if (line == "__EOF__") {
                break;
            }
            buffer << line << '\n';
        }
        json_str = buffer.str();
    }
    return json_str;
}

PlannerResult runHierarchicalPlanner(const MotionPlannerConfig& config, double memory_before,
                                     const std::vector<LinkPose>& waypoints) {
    PlannerResult overall_result;
    overall_result.success = true;

    // Determine which secondary planner to use (single or parallel)
    SecondaryPlannerType sec_type = determineSecondaryPlannerType(config);

    std::cout << "\n=== HIERARCHICAL PLANNER ===" << std::endl;
    std::cout << "Number of waypoints: " << waypoints.size() << std::endl;
    std::cout << "Secondary planner type: " << (sec_type == SecondaryPlannerType::PARALLEL ? "PARALLEL" : "SINGLE") << std::endl;

    // Track the current state (starts from initial state)
    CompactState_MSR current_state;
    current_state.link_states = "";  // Will be initialized from config's initial_state
    current_state.actuator_link = config.initial_actuator_link;
    current_state.actuator_oriented_right = config.initial_actuator_right;

    // Initialize link_states from config
    if (config.initial_state.empty()) {
        // All links contracted
        for (int i = 0; i < config.number_of_links; ++i) {
            if (i > 0) current_state.link_states += ",";
            current_state.link_states += "C:0:0";
        }
    } else {
        // Use provided initial state
        for (size_t i = 0; i < config.initial_state.size(); ++i) {
            if (i > 0) current_state.link_states += ",";
            current_state.link_states += config.initial_state[i] + ":0:0";
        }
    }

    // Solve for each waypoint sequentially
    for (size_t i = 0; i < waypoints.size(); ++i) {
        std::cout << "\n--- Waypoint " << (i + 1) << "/" << waypoints.size() << " ---" << std::endl;
        std::cout << "Goal: [" << waypoints[i].position[0] << ", " << waypoints[i].position[1] << ", " << waypoints[i].position[2] << "]" << std::endl;

        // Capture memory before this segment (to avoid accumulating memory from previous segments)
        double segment_memory_before = getMemoryUsageMB();

        // Create config for this waypoint segment
        MotionPlannerConfig segment_config = createWaypointConfig(config, waypoints[i]);

        // Update initial state to be the last state from previous segment
        if (i > 0) {
            segment_config.initial_state = compactStateToInitialState(current_state);
            segment_config.initial_actuator_link = current_state.actuator_link;
            segment_config.initial_actuator_right = current_state.actuator_oriented_right;
        }

        // Run appropriate planner based on secondary type
        PlannerResult segment_result;
        if (sec_type == SecondaryPlannerType::PARALLEL) {
            segment_result = runParallelPlanner(segment_config, segment_memory_before);
        } else {
            segment_result = runSinglePlanner(segment_config, segment_memory_before);
        }

        // Check if segment succeeded
        if (!segment_result.success) {
            std::cerr << "Failed to reach waypoint " << (i + 1) << std::endl;
            overall_result.success = false;
            overall_result.roadmap_path = std::vector<LinkPose>(waypoints.begin(), waypoints.begin() + i + 1);
            return overall_result;
        }

        // Update current state to be the last state of this segment
        if (segment_result.path && !segment_result.path->states.empty()) {
            current_state = segment_result.path->states.back();
        }

        // Append this segment to overall result
        overall_result.append(segment_result);
    }

    // Now solve from last waypoint to final goal
    std::cout << "\n--- Final segment: Last waypoint to goal ---" << std::endl;
    std::cout << "Goal: [" << config.goal_position[0] << ", " << config.goal_position[1] << ", " << config.goal_position[2] << "]" << std::endl;

    // Capture memory before final segment (to avoid accumulating memory from previous segments)
    double final_segment_memory_before = getMemoryUsageMB();

    MotionPlannerConfig final_config = config;
    final_config.use_roadmap = false;
    final_config.use_custom_waypoints = false;

    // Set initial state to last state from waypoints
    final_config.initial_state = compactStateToInitialState(current_state);
    final_config.initial_actuator_link = current_state.actuator_link;
    final_config.initial_actuator_right = current_state.actuator_oriented_right;

    // Run appropriate planner
    PlannerResult final_result;
    if (sec_type == SecondaryPlannerType::PARALLEL) {
        final_result = runParallelPlanner(final_config, final_segment_memory_before);
    } else {
        final_result = runSinglePlanner(final_config, final_segment_memory_before);
    }

    if (!final_result.success) {
        std::cerr << "Failed to reach final goal from last waypoint" << std::endl;
        overall_result.success = false;
        overall_result.roadmap_path = waypoints;
        return overall_result;
    }

    // Append final segment
    overall_result.append(final_result);

    // Store waypoints for visualization
    overall_result.roadmap_path = waypoints;

    // Compress actions to remove redundant MF/MB pairs
    if (overall_result.path && !overall_result.path->actions.empty()) {
        size_t original_size = overall_result.path->actions.size();
        overall_result.path->actions = MSR_Utils::compress_actions(overall_result.path->actions);
        size_t compressed_size = overall_result.path->actions.size();
        if (compressed_size < original_size) {
            std::cout << "[Hierarchical Planner] Compressed actions: " << original_size << " -> " 
                      << compressed_size << " (" << (original_size - compressed_size) 
                      << " actions removed)" << std::endl;
        }
    }

    std::cout << "\n=== HIERARCHICAL PLANNER COMPLETE ===" << std::endl;
    std::cout << "Total cost: " << (overall_result.path ? overall_result.path->cost : 0.0) << std::endl;
    std::cout << "Total actions: " << (overall_result.path ? overall_result.path->actions.size() : 0) << std::endl;

    return overall_result;
}

PlannerResult runRoadmapPlanner(const MotionPlannerConfig& config, double memory_before) {
    PlannerResult planner_result;

    // Create Roadmap planner
    MotionPlannerRoadmap planner(config);
    auto result = planner.solve();

    // Track memory after solving
    double memory_after = getMemoryUsageMB();
    double memory_used = memory_after - memory_before;
    if (memory_used < 0) memory_used = memory_after;

    int nodes_expanded = planner.getExpandedNodes();

    planner_result.memory_used = memory_used;
    planner_result.roadmap_nodes_expanded = nodes_expanded;

    if (!result) {
        planner_result.success = false;
        return planner_result;
    }

    // Populate roadmap-specific fields
    auto roadmap = planner.getInitialRobot().getRoadmap();
    const auto& all_nodes = roadmap->get_nodes();

    // Convert roadmap path to LinkPose
    for (size_t i = 0; i < result->states.size(); ++i) {
        auto node = result->states[i];
        const auto& pose = node->getPose();
        planner_result.roadmap_path.push_back(pose);
    }

    // Convert all roadmap nodes to LinkPose
    for (const auto& node : all_nodes) {
        const auto& pose = node->getPose();
        planner_result.roadmap_nodes.push_back(pose);
    }

    // Convert roadmap edges
    if (!roadmap->get_allow_dynamic_nodes()) {
        const auto& edges = roadmap->get_all_edges();
        for (const auto& edge : edges) {
            auto it1 = std::find(all_nodes.begin(), all_nodes.end(), edge.first);
            auto it2 = std::find(all_nodes.begin(), all_nodes.end(), edge.second);
            if (it1 != all_nodes.end() && it2 != all_nodes.end()) {
                size_t idx1 = std::distance(all_nodes.begin(), it1);
                size_t idx2 = std::distance(all_nodes.begin(), it2);
                planner_result.roadmap_edges.push_back({idx1, idx2});
            }
        }
    } else {
        // Dynamic mode: edges from solution path
        for (size_t i = 0; i < result->states.size() - 1; ++i) {
            auto it1 = std::find(all_nodes.begin(), all_nodes.end(), result->states[i]);
            auto it2 = std::find(all_nodes.begin(), all_nodes.end(), result->states[i + 1]);
            if (it1 != all_nodes.end() && it2 != all_nodes.end()) {
                size_t idx1 = std::distance(all_nodes.begin(), it1);
                size_t idx2 = std::distance(all_nodes.begin(), it2);
                planner_result.roadmap_edges.push_back({idx1, idx2});
            }
        }
    }

    planner_result.roadmap_cost = result->cost;
    planner_result.success = true;

    return planner_result;
}

PlannerResult runMSRPlanner(const MotionPlannerConfig& config, double memory_before, bool use_dynamic_model) {
    PlannerResult planner_result;
    std::shared_ptr<FinalPath<CompactState_MSR, Actions_MSR>> result;
    std::shared_ptr<ICollisionDetection<MSR_Kinematic_Model>> collision_detector_kinematic;
    std::shared_ptr<ICollisionDetection<MSR_Dynamic_Model>> collision_detector_dynamic;
    int nodes_expanded = 0;

    if (use_dynamic_model) {
        // Create Dynamic Model planner
        MotionPlannerDynamic planner(config);
        result = planner.solve();
        nodes_expanded = planner.getExpandedNodes();

        // Get collision detector for validation
        if (config.validate_result && result) {
            auto building_blocks = planner.getBuildingBlocks();
            if (building_blocks) {
                auto detector = building_blocks->get_collision_detector();
                // MSRAbstractedCollisionDetection inherits from MSRCollisionDetection
                collision_detector_dynamic = std::dynamic_pointer_cast<MSRCollisionDetection<MSR_Dynamic_Model>>(detector);

                // If it's an abstracted detector, temporarily disable partial abstraction for validation
                auto abstracted = std::dynamic_pointer_cast<MSRAbstractedCollisionDetection<MSR_Dynamic_Model>>(detector);
                if (abstracted) {
                    abstracted->set_num_links_to_check(0);  // 0 = check all links (disable abstraction)
                }
            }
        }
    } else {
        // Create Kinematic Model planner (default)
        MotionPlannerMSR planner(config);
        result = planner.solve();
        nodes_expanded = planner.getExpandedNodes();

        // Get collision detector for validation
        if (config.validate_result && result) {
            auto building_blocks = planner.getBuildingBlocks();
            if (building_blocks) {
                auto detector = building_blocks->get_collision_detector();
                // MSRAbstractedCollisionDetection inherits from MSRCollisionDetection
                collision_detector_kinematic = std::dynamic_pointer_cast<MSRCollisionDetection<MSR_Kinematic_Model>>(detector);

                // If it's an abstracted detector, temporarily disable partial abstraction for validation
                auto abstracted = std::dynamic_pointer_cast<MSRAbstractedCollisionDetection<MSR_Kinematic_Model>>(detector);
                if (abstracted) {
                    abstracted->set_num_links_to_check(0);  // 0 = check all links (disable abstraction)
                }
            }
        }
    }

    // Track memory after solving
    double memory_after = getMemoryUsageMB();
    double memory_used = memory_after - memory_before;
    if (memory_used < 0) memory_used = memory_after;  // Use absolute if negative

    planner_result.memory_used = memory_used;
    planner_result.robot_nodes_expanded = nodes_expanded;

    if (!result) {
        planner_result.success = false;
        planner_result.path = nullptr;
        return planner_result;
    }

    // Perform validation if requested
    bool validation_result = true;  // Default to true (valid)
    std::string validation_output = "NaN";  // Default if validation disabled

    if (config.validate_result) {
        std::cout << "\n=== VALIDATING SOLUTION ===" << std::endl;
        if (use_dynamic_model) {
            if (collision_detector_dynamic) {
                validation_result = validateSolutionPath<CompactState_MSR, MSR_Dynamic_Model>(
                    result->states, collision_detector_dynamic);
                validation_output = validation_result ? "True" : "False";
            } else {
                std::cerr << "Warning: Could not obtain collision detector for validation" << std::endl;
                validation_output = "NaN";
            }
        } else {
            if (collision_detector_kinematic) {
                validation_result = validateSolutionPath<CompactState_MSR, MSR_Kinematic_Model>(
                    result->states, collision_detector_kinematic);
                validation_output = validation_result ? "True" : "False";
            } else {
                std::cerr << "Warning: Could not obtain collision detector for validation" << std::endl;
                validation_output = "NaN";
            }
        }
        std::cout << "Validation result: " << validation_output << std::endl;
        std::cout << "=== VALIDATION COMPLETE ===" << std::endl;
    }

    // Compress actions to remove redundant MF/MB pairs
    if (result && !result->actions.empty()) {
        size_t original_size = result->actions.size();
        result->actions = MSR_Utils::compress_actions(result->actions);
        size_t compressed_size = result->actions.size();
        if (compressed_size < original_size) {
            std::cout << "[MSR Planner] Compressed actions: " << original_size << " -> " 
                      << compressed_size << " (" << (original_size - compressed_size) 
                      << " actions removed)" << std::endl;
        }
    }

    // Populate result structure
    planner_result.success = true;
    planner_result.path = result;
    planner_result.validation_output = validation_output;

    return planner_result;
}

PlannerResult runActuatorOnlyPlanner(const MotionPlannerConfig& config, double memory_before) {
    PlannerResult planner_result;
    int nodes_expanded = 0;

    // Create Actuator-Only planner
    MotionPlannerActuatorOnly planner(config);
    auto result = planner.solve();
    nodes_expanded = planner.getExpandedNodes();

    // Track memory after solving
    double memory_after = getMemoryUsageMB();
    double memory_used = memory_after - memory_before;
    if (memory_used < 0) memory_used = memory_after;  // Use absolute if negative

    planner_result.memory_used = memory_used;
    planner_result.robot_nodes_expanded = nodes_expanded;

    if (!result) {
        planner_result.success = false;
        planner_result.path = nullptr;
        return planner_result;
    }

    // Convert CompactState_ActuatorOnly path to CompactState_MSR for output compatibility
    // Since MSR_Actuator_Only inherits from MSR_Kinematic_Model, we can convert the states
    auto converted_path = std::make_shared<FinalPath<CompactState_MSR, Actions_MSR>>();
    converted_path->cost = result->cost;
    converted_path->node_expansions = result->node_expansions;

    // Convert states
    for (const auto& state : result->states) {
        // Convert to MSR compact state (link states are the same format)
        CompactState_MSR msr_state;
        msr_state.link_states = state.link_states;
        msr_state.actuator_link = state.current_link;
        msr_state.actuator_oriented_right = true;  // Default orientation
        converted_path->states.push_back(msr_state);
    }

    // Convert actions
    for (const auto& action : result->actions) {
        // Map ActuatorOnly actions to MSR actions for output
        Actions_MSR msr_action;
        switch (action) {
            case Actions_ActuatorOnly::C:
                msr_action = Actions_MSR::C;
                break;
            case Actions_ActuatorOnly::E:
                msr_action = Actions_MSR::E;
                break;
            case Actions_ActuatorOnly::BL:
                // BL in ActuatorOnly is equivalent to B with left orientation
                msr_action = Actions_MSR::B;  // Will need to interpret based on context
                break;
            case Actions_ActuatorOnly::BR:
                // BR in ActuatorOnly is equivalent to B with right orientation
                msr_action = Actions_MSR::B;  // Will need to interpret based on context
                break;
            default:
                msr_action = Actions_MSR::C;
        }
        converted_path->actions.push_back(msr_action);
    }

    // Populate result structure
    planner_result.success = true;
    planner_result.path = converted_path;

    return planner_result;
}

PlannerResult runSinglePlanner(const MotionPlannerConfig& config, double memory_before) {
    // Check if we should run standalone roadmap planner
    if (config.solve_for_roadmap || config.robot_type == "Roadmap") {
        return runRoadmapPlanner(config, memory_before);
    } else if (config.robot_type == "MSR_Actuator_Only") {
        return runActuatorOnlyPlanner(config, memory_before);
    } else {
        bool use_dynamic = (config.robot_type == "MSR_Dynamic_Model");
        return runMSRPlanner(config, memory_before, use_dynamic);
    }
}

PlannerResult runParallelPlanner(const MotionPlannerConfig& config, double memory_before) {
    PlannerResult planner_result;
    std::cout << "Running Parallel Planner..." << std::endl;

    std::shared_ptr<FinalPath<CompactState_MSR, Actions_MSR>> result;
    int nodes_expanded = 0;
    int winning_thread_id = -1;

    // Determine robot type
    bool use_dynamic = (config.robot_type == "MSR_Dynamic_Model");

    if (use_dynamic) {
        // Create Dynamic Model parallel planner
        ParallelMotionPlannerDynamic planner(config);
        result = planner.solve();
        nodes_expanded = planner.getExpandedNodes();
        winning_thread_id = planner.getWinningThreadId();

        std::cout << "Winning thread ID: " << winning_thread_id << std::endl;
    } else {
        // Create Kinematic Model parallel planner (default)
        ParallelMotionPlannerMSR planner(config);
        result = planner.solve();
        nodes_expanded = planner.getExpandedNodes();
        winning_thread_id = planner.getWinningThreadId();

        std::cout << "Winning thread ID: " << winning_thread_id << std::endl;
    }

    // Track memory after solving
    double memory_after = getMemoryUsageMB();
    double memory_used = memory_after - memory_before;
    if (memory_used < 0) memory_used = memory_after;  // Use absolute if negative

    planner_result.memory_used = memory_used;
    planner_result.robot_nodes_expanded = nodes_expanded;
    planner_result.winning_thread = winning_thread_id;
    planner_result.num_threads = config.execution_threads;

    if (!result) {
        planner_result.success = false;
        planner_result.path = nullptr;
        return planner_result;
    }

    // Populate result structure
    planner_result.success = true;
    planner_result.path = result;

    return planner_result;
}

// ========================================================================
// Robot Parameters
// ========================================================================
std::string robot_type;                 // Default: "MSR_Kinematic_Model"
bool solve_for_roadmap;                 // Default: false
int number_of_links;                    // Default: 30

int main(int argc, char* argv[]) {
    try {
        std::string json_str = readInput(argc, argv);

        // Parse config and create planner
        auto config = MotionPlannerConfig::fromJsonString(json_str);
        std::cout << "Parsed Configuration:" << std::endl;
        std::cout << config << std::endl;

        // Track memory before solving
        double memory_before = getMemoryUsageMB();

        PlannerType type = determinePlannerType(config);
        PlannerResult result;

        switch (type) {
            case PlannerType::SINGLE:
                result = runSinglePlanner(config, memory_before);
                outputPlannerResult(result, config);
                return result.success ? 0 : 1;

            case PlannerType::HIERARCHICAL: {
                std::vector<LinkPose> waypoints;

                if (config.use_custom_waypoints) {
                    waypoints = getCustomWaypointsFromConfig(config);
                } else {
                    auto res = runRoadmapPlanner(config, memory_before);
                    if (!res.success) {
                        outputPlannerResult(res, config);
                        return 1;
                    }
                    waypoints = get_waypoints(res);

                    // Store roadmap visualization data
                    result.roadmap_nodes = res.roadmap_nodes;
                    result.roadmap_edges = res.roadmap_edges;
                    result.roadmap_cost = res.roadmap_cost;
                    result.roadmap_nodes_expanded = res.roadmap_nodes_expanded;
                    result.roadmap_time_sec = res.roadmap_time_sec;
                }

                auto hierarchical_result = runHierarchicalPlanner(config, memory_before, waypoints);
                
                // Preserve roadmap visualization data from roadmap planning step
                hierarchical_result.roadmap_nodes = result.roadmap_nodes;
                hierarchical_result.roadmap_edges = result.roadmap_edges;
                if (hierarchical_result.roadmap_cost == 0) {
                    hierarchical_result.roadmap_cost = result.roadmap_cost;
                    hierarchical_result.roadmap_nodes_expanded = result.roadmap_nodes_expanded;
                    hierarchical_result.roadmap_time_sec = result.roadmap_time_sec;
                }
                
                result = hierarchical_result;
                outputPlannerResult(result, config);
                return result.success ? 0 : 1;
            }

            case PlannerType::PARALLEL:
                result = runParallelPlanner(config, memory_before);
                outputPlannerResult(result, config);
                return result.success ? 0 : 1;

            default:
                std::cerr << "Error: Unknown planner type" << std::endl;
                return 1;
        }

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 0;  // Return 0 even on error to allow gprof to write profiling data
    }
}
