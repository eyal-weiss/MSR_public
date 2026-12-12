#include <iostream>
#include <iomanip>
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
#include "obstacle_aware_distance.hpp"
#include <atomic>
#include <thread>
#include <map>
#include <cmath>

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
            std::cout << result.path->states[i].toLinkString() << ":"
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
    bool use_hierarchical = ((config.use_roadmap || config.use_custom_waypoints || config.use_automatic_subgoals) && !is_roadmap_robot);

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

// Generate automatic subgoals using VG routing + clearance-shifted waypoints
std::vector<LinkPose> generateAutomaticSubgoals(const MotionPlannerConfig& config) {
    std::cout << "\n=== AUTOMATIC SUBGOAL GENERATION ===" << std::endl;

    // Create a temporary robot to get tip position
    MSR_Kinematic_Model robot(config);
    LinkPose tip_pose = robot.get_link_pose(-1);  // -1 = tip
    double tip_x = tip_pose.position[0];
    double tip_y = tip_pose.position[1];

    double goal_x = config.goal_position[0];
    double goal_y = config.goal_position[1];

    std::cout << "Robot tip: (" << tip_x << ", " << tip_y << ")" << std::endl;
    std::cout << "Goal: (" << goal_x << ", " << goal_y << ")" << std::endl;

    // Create ObstacleAwareDistance to compute VG path
    ObstacleAwareDistance oa_dist(
        config.obstacles, config.borders, config.clearance,
        MSR_Kinematic_Model::rmax, goal_x, goal_y);

    // Get clearance-shifted path
    auto shifted_path = oa_dist.get_clearance_shifted_path(tip_x, tip_y);

    if (shifted_path.size() <= 2) {
        // Direct visibility or unreachable — no intermediate subgoals needed
        std::cout << "Direct visibility from start to goal, no subgoals needed." << std::endl;
        std::cout << "=== END AUTOMATIC SUBGOAL GENERATION ===" << std::endl;
        return {};
    }

    // Convert intermediate 2D points (skip first=start, skip last=goal) to LinkPose waypoints
    std::vector<LinkPose> waypoints;
    for (size_t i = 1; i < shifted_path.size() - 1; ++i) {
        LinkPose wp;
        wp.position = {shifted_path[i][0], shifted_path[i][1], 0.0};
        wp.orientation = {0.0, 0.0, 0.0};  // Unconstrained orientation
        waypoints.push_back(wp);
        std::cout << "Subgoal " << i << ": (" << wp.position[0] << ", " << wp.position[1] << ")" << std::endl;
    }

    std::cout << "Generated " << waypoints.size() << " automatic subgoals." << std::endl;
    std::cout << "=== END AUTOMATIC SUBGOAL GENERATION ===" << std::endl;

    return waypoints;
}

// Check if a 2D point has clearance from all buffered obstacles
// Returns true if the point is outside all obstacles buffered by (clearance + robot_radius)
bool pointHasClearance(double x, double y, const ObstacleList& obstacles,
                       double clearance, double robot_radius) {
    double buffer_radius = robot_radius + clearance;
    for (const auto& obs : obstacles) {
        const auto& buffered_verts = obs.getBufferedVertices(buffer_radius);
        int n = static_cast<int>(buffered_verts.size());
        bool inside = false;
        for (int i = 0, j = n - 1; i < n; j = i++) {
            double yi = buffered_verts[i][1], yj = buffered_verts[j][1];
            double xi = buffered_verts[i][0], xj = buffered_verts[j][0];
            if (((yi > y) != (yj > y)) &&
                (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) {
                inside = !inside;
            }
        }
        if (inside) return false;
    }
    return true;
}

// Nudge a point away from an obstacle if it lacks clearance
// Returns adjusted (x, y) pair. If no valid position found, returns original position
// and sets success to false
std::pair<double, double> nudgeAwayFromObstacle(
    double x, double y, const ObstacleList& obstacles,
    double clearance, double robot_radius, bool& success)
{
    success = true;
    double buffer_radius = robot_radius + clearance;

    // Check if point already has clearance
    if (pointHasClearance(x, y, obstacles, clearance, robot_radius)) {
        return {x, y};
    }

    // Find which obstacle the point is inside (use buffered polygons)
    int inside_obs_idx = -1;
    for (size_t obs_idx = 0; obs_idx < obstacles.size(); ++obs_idx) {
        const auto& buffered_verts = obstacles[obs_idx].getBufferedVertices(buffer_radius);
        int n = static_cast<int>(buffered_verts.size());
        bool inside = false;
        for (int i = 0, j = n - 1; i < n; j = i++) {
            double yi = buffered_verts[i][1], yj = buffered_verts[j][1];
            double xi = buffered_verts[i][0], xj = buffered_verts[j][0];
            if (((yi > y) != (yj > y)) &&
                (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) {
                inside = !inside;
            }
        }
        if (inside) {
            inside_obs_idx = static_cast<int>(obs_idx);
            break;
        }
    }

    if (inside_obs_idx < 0) {
        // Not inside any obstacle (shouldn't happen if pointHasClearance returned false)
        success = false;
        return {x, y};
    }

    // Compute outward direction from obstacle centroid
    auto centroid = obstacles[inside_obs_idx].getCentroid();
    double out_dx = x - centroid[0];
    double out_dy = y - centroid[1];
    double out_len = std::sqrt(out_dx * out_dx + out_dy * out_dy);
    if (out_len < 1e-10) {
        out_dx = 1.0;
        out_dy = 0.0;
        out_len = 1.0;
    }
    out_dx /= out_len;
    out_dy /= out_len;

    // Push outward with increasing steps until we have clearance
    for (int attempt = 1; attempt <= 20; ++attempt) {
        double shift = attempt * buffer_radius * 0.5;
        double nx = x + shift * out_dx;
        double ny = y + shift * out_dy;
        if (pointHasClearance(nx, ny, obstacles, clearance, robot_radius)) {
            success = true;
            return {nx, ny};
        }
    }

    // Failed to find valid position
    success = false;
    return {x, y};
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
    segment_config.use_automatic_subgoals = false;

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
PlannerResult runAnytimePlanner(const MotionPlannerConfig& config, double memory_before);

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

/**
 * @brief Compute min_actuator_link for progressive range restriction.
 * Based on distance to segment goal, determines how many tip-end links are needed.
 */
int computeMinActuatorLink(double distance, double l_dyn, int total_links, double margin) {
    int min_links_to_extend = static_cast<int>(std::ceil(distance / (2.0 * l_dyn)));
    int active_links = std::min(static_cast<int>(std::ceil(min_links_to_extend * margin)), total_links);
    return std::max(0, total_links - active_links);
}

PlannerResult runHierarchicalPlanner(const MotionPlannerConfig& config, double memory_before,
                                     std::vector<LinkPose> waypoints) {
    PlannerResult overall_result;
    overall_result.success = true;

    // Determine which secondary planner to use (single or parallel)
    SecondaryPlannerType sec_type = determineSecondaryPlannerType(config);

    std::cout << "\n=== HIERARCHICAL PLANNER ===" << std::endl;
    std::cout << "Number of waypoints: " << waypoints.size() << std::endl;
    std::cout << "Secondary planner type: " << (sec_type == SecondaryPlannerType::PARALLEL ? "PARALLEL" : "SINGLE") << std::endl;

    // Determine segment timeout and whether adaptive refinement is enabled
    bool adaptive_refinement = (config.segment_timeout_seconds > 0);
    double segment_timeout = adaptive_refinement ? config.segment_timeout_seconds : config.max_runtime_seconds;
    if (adaptive_refinement) {
        std::cout << "Adaptive refinement: ENABLED (segment_timeout=" << segment_timeout << "s)" << std::endl;
    }

    // Global timer
    auto global_start = std::chrono::steady_clock::now();
    double global_budget = (config.max_runtime_seconds > 0) ? config.max_runtime_seconds : 1e9;

    // Build initial state from config
    CompactState_MSR initial_state(static_cast<uint8_t>(config.number_of_links),
                                   config.initial_actuator_link,
                                   config.initial_actuator_right);
    if (!config.initial_state.empty()) {
        for (size_t i = 0; i < config.initial_state.size() && i < initial_state.num_links; ++i) {
            uint8_t state = CompactState_MSR::LINK_C;
            const std::string& s = config.initial_state[i];
            if (s == "E") state = CompactState_MSR::LINK_E;
            else if (s == "BR") state = CompactState_MSR::LINK_BR;
            else if (s == "BL") state = CompactState_MSR::LINK_BL;
            initial_state.setLinkState(static_cast<int>(i), state);
        }
    }

    // Total number of segments = waypoints + 1 (final segment to goal)
    int num_segments = static_cast<int>(waypoints.size()) + 1;

    // saved_states[k] = state at start of segment k
    // saved_states[0] = initial_state
    std::vector<CompactState_MSR> saved_states;
    saved_states.push_back(initial_state);

    // segment_results[k] = result for segment k (waypoint k or goal)
    std::vector<PlannerResult> segment_results;

    // Helper: get goal for segment i
    auto getSegmentGoal = [&](int seg_idx) -> LinkPose {
        if (seg_idx < static_cast<int>(waypoints.size())) {
            return waypoints[seg_idx];
        }
        // Final segment: goal
        LinkPose goal;
        goal.position = config.goal_position;
        goal.orientation = config.goal_orientation;
        return goal;
    };

    // Helper: run a single segment
    auto runSegment = [&](int seg_idx, double timeout, int min_actuator_link = 0) -> PlannerResult {
        LinkPose seg_goal = getSegmentGoal(seg_idx);
        bool is_final = (seg_idx == static_cast<int>(waypoints.size()));

        std::cout << "\n--- Segment " << seg_idx << "/" << (num_segments - 1)
                  << (is_final ? " (FINAL)" : "")
                  << " ---" << std::endl;
        std::cout << "Goal: [" << seg_goal.position[0] << ", " << seg_goal.position[1]
                  << ", " << seg_goal.position[2] << "]" << std::endl;

        double seg_memory_before = getMemoryUsageMB();

        MotionPlannerConfig seg_config;
        if (is_final) {
            seg_config = config;
            seg_config.use_roadmap = false;
            seg_config.use_custom_waypoints = false;
            seg_config.use_automatic_subgoals = false;
        } else {
            seg_config = createWaypointConfig(config, seg_goal);
        }

        // Set timeout and actuator range restriction
        seg_config.max_runtime_seconds = timeout;
        seg_config.min_actuator_link = min_actuator_link;

        // Set initial state from saved_states
        if (seg_idx > 0 || !config.initial_state.empty()) {
            const auto& start_state = saved_states[seg_idx];
            seg_config.initial_state = compactStateToInitialState(start_state);
            seg_config.initial_actuator_link = start_state.actuator_link;
            seg_config.initial_actuator_right = start_state.actuator_oriented_right;
        }

        PlannerResult seg_result;
        if (sec_type == SecondaryPlannerType::PARALLEL) {
            seg_result = runParallelPlanner(seg_config, seg_memory_before);
        } else {
            seg_result = runSinglePlanner(seg_config, seg_memory_before);
        }

        return seg_result;
    };

    // Track the next backtrack level to try for each segment that has failed before.
    // When segment i fails for the first time, start at level 1.
    // If replanning after level L fails again at the same segment i, advance to level L+1.
    std::map<int, int> next_backtrack_level;
    int total_subdivisions = 0;
    const int max_subdivisions = 10;  // Safety limit

    // Main loop: plan segments sequentially with backtracking on failure
    int seg_idx = 0;
    while (seg_idx < num_segments) {
        // Check global timeout
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - global_start).count();
        double remaining = global_budget - elapsed;
        if (remaining <= 0) {
            std::cerr << "[Adaptive Refinement] Global timeout exceeded" << std::endl;
            overall_result.success = false;
            overall_result.roadmap_path = waypoints;
            return overall_result;
        }

        double effective_timeout = std::min(segment_timeout, remaining);

        PlannerResult seg_result;
        if (config.use_progressive_restriction) {
            // === PROGRESSIVE ACTUATOR RANGE RESTRICTION ===
            // Compute distance-based restriction for this segment
            MSR_Kinematic_Model tip_robot = MSR_Kinematic_Model::fromCompactState(saved_states[seg_idx]);
            LinkPose tip_pose = tip_robot.get_link_pose(-1);
            LinkPose seg_goal = getSegmentGoal(seg_idx);
            double dist = std::sqrt(
                std::pow(tip_pose.position[0] - seg_goal.position[0], 2) +
                std::pow(tip_pose.position[1] - seg_goal.position[1], 2));
            int min_act = computeMinActuatorLink(dist, config.l_dyn, config.number_of_links, config.active_links_margin);

            if (min_act > 0) {
                // Build phases: start with atomic_size active links, add atomic_size each phase
                int atomic_size = config.number_of_links - min_act;  // initial active_links
                std::vector<int> phase_min_acts;
                for (int active = atomic_size; active < config.number_of_links; active += atomic_size) {
                    phase_min_acts.push_back(std::max(0, config.number_of_links - active));
                }
                phase_min_acts.push_back(0);  // Final phase: full robot

                // Remove duplicate final entry if last step already landed on 0
                if (phase_min_acts.size() >= 2 &&
                    phase_min_acts[phase_min_acts.size() - 2] == 0) {
                    phase_min_acts.pop_back();
                }

                int num_phases = static_cast<int>(phase_min_acts.size());
                double phase_budget = std::min(effective_timeout / num_phases,
                                               segment_timeout / num_phases);

                std::cout << "[Progressive] " << num_phases << " phases (atomic_size=" << atomic_size
                          << ", " << phase_budget << "s each): ";
                for (int i = 0; i < num_phases; ++i) {
                    int active = config.number_of_links - phase_min_acts[i];
                    std::cout << active;
                    if (i < num_phases - 1) std::cout << " -> ";
                }
                std::cout << " active links" << std::endl;

                for (int phase = 0; phase < num_phases; ++phase) {
                    double phase_timeout = phase_budget;
                    int phase_min_act = phase_min_acts[phase];
                    int active = config.number_of_links - phase_min_act;

                    std::cout << "[Progressive] Phase " << (phase + 1) << "/" << num_phases
                              << ": min_actuator_link=" << phase_min_act
                              << " (active links: " << active
                              << ", timeout: " << phase_timeout << "s)" << std::endl;
                    seg_result = runSegment(seg_idx, phase_timeout, phase_min_act);

                    if (seg_result.success) break;
                }
            } else {
                seg_result = runSegment(seg_idx, effective_timeout, 0);
            }
        } else {
            // No progressive restriction — use full robot
            seg_result = runSegment(seg_idx, effective_timeout, 0);
        }

        if (seg_result.success) {
            // Segment succeeded — store result and advance
            segment_results.push_back(seg_result);

            // Save end state for next segment
            if (seg_result.path && !seg_result.path->states.empty()) {
                saved_states.push_back(seg_result.path->states.back());
            } else {
                // Edge case: keep current state
                saved_states.push_back(saved_states.back());
            }

            // Clear backtrack tracking for this segment (it succeeded)
            next_backtrack_level.erase(seg_idx);
            seg_idx++;
        } else if (!adaptive_refinement) {
            // No backtracking — fail immediately
            std::cerr << "Failed at segment " << seg_idx << " (adaptive refinement disabled)" << std::endl;
            overall_result.success = false;
            overall_result.roadmap_path = waypoints;
            return overall_result;
        } else {
            // === ADAPTIVE BACKTRACKING ===
            // Determine which backtrack level to start at
            int start_level = 1;
            if (next_backtrack_level.count(seg_idx)) {
                start_level = next_backtrack_level[seg_idx];
            }

            std::cout << "\n[Adaptive Refinement] Segment " << seg_idx << " FAILED, entering backtrack loop"
                      << " (starting at level " << start_level << ")" << std::endl;

            bool backtrack_success = false;
            int max_backtrack = seg_idx;  // Can't go back past start

            for (int backtrack_level = start_level; backtrack_level <= max_backtrack; ++backtrack_level) {
                // Check global timeout
                auto bt_now = std::chrono::steady_clock::now();
                double bt_elapsed = std::chrono::duration<double>(bt_now - global_start).count();
                double bt_remaining = global_budget - bt_elapsed;
                if (bt_remaining <= 0) {
                    std::cerr << "[Adaptive Refinement] Global timeout during backtracking" << std::endl;
                    break;
                }

                int anchor_idx = seg_idx - backtrack_level;  // Index into saved_states
                std::cout << "\n[Adaptive Refinement] Backtrack level " << backtrack_level
                          << ": anchor at segment " << anchor_idx << std::endl;

                // Get anchor tip position
                MSR_Kinematic_Model anchor_robot = MSR_Kinematic_Model::fromCompactState(saved_states[anchor_idx]);
                LinkPose anchor_tip = anchor_robot.get_link_pose(-1);
                double anchor_x = anchor_tip.position[0];
                double anchor_y = anchor_tip.position[1];

                // Get target position (the goal of the failing segment)
                LinkPose target = getSegmentGoal(seg_idx);
                double target_x = target.position[0];
                double target_y = target.position[1];

                std::cout << "[Adaptive Refinement] Anchor tip: (" << anchor_x << ", " << anchor_y
                          << ") -> Target: (" << target_x << ", " << target_y << ")" << std::endl;

                // Redistribute waypoints from anchor_idx to seg_idx-1 along the line
                int num_waypoints_to_redistribute = backtrack_level;  // waypoints [anchor_idx ... seg_idx-1]
                std::vector<LinkPose> new_waypoints;
                bool nudge_ok = true;

                for (int k = 0; k < num_waypoints_to_redistribute; ++k) {
                    double t = static_cast<double>(k + 1) / (num_waypoints_to_redistribute + 1);
                    double wx = anchor_x + t * (target_x - anchor_x);
                    double wy = anchor_y + t * (target_y - anchor_y);

                    // Nudge if needed
                    bool nudge_success;
                    auto [nx, ny] = nudgeAwayFromObstacle(wx, wy, config.obstacles,
                                                          config.clearance, MSR_Kinematic_Model::rmax,
                                                          nudge_success);
                    if (!nudge_success) {
                        std::cout << "[Adaptive Refinement] Failed to nudge waypoint " << k
                                  << " at (" << wx << ", " << wy << ")" << std::endl;
                        nudge_ok = false;
                        break;
                    }

                    LinkPose wp;
                    wp.position = {nx, ny, 0.0};
                    wp.orientation = {0.0, 0.0, 0.0};  // Unconstrained
                    new_waypoints.push_back(wp);
                    std::cout << "[Adaptive Refinement] Redistributed waypoint " << k
                              << ": (" << nx << ", " << ny << ")"
                              << (std::abs(nx - wx) > 1e-6 || std::abs(ny - wy) > 1e-6 ? " (nudged)" : "")
                              << std::endl;
                }

                if (!nudge_ok) {
                    std::cout << "[Adaptive Refinement] Backtrack level " << backtrack_level
                              << " failed (nudging)" << std::endl;
                    continue;
                }

                // Update waypoints in-place
                for (int k = 0; k < num_waypoints_to_redistribute; ++k) {
                    int wp_idx = anchor_idx + k;  // waypoint index to update
                    if (wp_idx < static_cast<int>(waypoints.size())) {
                        waypoints[wp_idx] = new_waypoints[k];
                    }
                }

                // Rewind: discard segment results and saved states from anchor forward
                segment_results.resize(anchor_idx);
                saved_states.resize(anchor_idx + 1);  // Keep state at anchor

                // Record: if the same failing segment fails again, try the next level
                next_backtrack_level[seg_idx] = backtrack_level + 1;

                // Rewind seg_idx to anchor
                seg_idx = anchor_idx;

                std::cout << "[Adaptive Refinement] Rewound to segment " << seg_idx
                          << ", replanning " << (num_segments - seg_idx) << " segments" << std::endl;

                backtrack_success = true;
                break;  // Exit backtrack loop, will retry from seg_idx
            }

            if (!backtrack_success) {
                // All backtrack levels exhausted — try segment subdivision
                // Insert a midpoint waypoint to break the failing segment into two shorter ones
                MSR_Kinematic_Model sub_robot = MSR_Kinematic_Model::fromCompactState(saved_states[seg_idx]);
                LinkPose sub_tip = sub_robot.get_link_pose(-1);
                LinkPose sub_target = getSegmentGoal(seg_idx);

                double mid_x = (sub_tip.position[0] + sub_target.position[0]) / 2.0;
                double mid_y = (sub_tip.position[1] + sub_target.position[1]) / 2.0;

                bool nudge_ok;
                auto [nx, ny] = nudgeAwayFromObstacle(mid_x, mid_y, config.obstacles,
                                                      config.clearance, MSR_Kinematic_Model::rmax,
                                                      nudge_ok);

                if (nudge_ok && total_subdivisions < max_subdivisions) {
                    LinkPose mid_wp;
                    mid_wp.position = {nx, ny, 0.0};
                    mid_wp.orientation = {0.0, 0.0, 0.0};

                    // Insert midpoint waypoint before the current segment's target
                    waypoints.insert(waypoints.begin() + seg_idx, mid_wp);
                    num_segments = static_cast<int>(waypoints.size()) + 1;
                    total_subdivisions++;

                    // Clear backtrack tracking for this segment and beyond
                    next_backtrack_level.clear();

                    std::cout << "\n[Segment Subdivision] Inserted midpoint waypoint at ("
                              << nx << ", " << ny << ")"
                              << (std::abs(nx - mid_x) > 1e-6 || std::abs(ny - mid_y) > 1e-6 ? " (nudged)" : "")
                              << " — now " << num_segments << " segments ("
                              << total_subdivisions << "/" << max_subdivisions << " subdivisions)" << std::endl;

                    // Retry from current segment (don't rewind — saved_states up to seg_idx are valid)
                } else {
                    if (total_subdivisions >= max_subdivisions) {
                        std::cerr << "[Segment Subdivision] Max subdivisions reached (" << max_subdivisions << "), giving up" << std::endl;
                    } else {
                        std::cerr << "[Segment Subdivision] Failed to place midpoint waypoint, giving up" << std::endl;
                    }
                    overall_result.success = false;
                    overall_result.roadmap_path = waypoints;
                    return overall_result;
                }
            }
        }
    }

    // Combine all segment results
    for (const auto& seg_res : segment_results) {
        overall_result.append(seg_res);
    }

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
        // Convert to MSR compact state (bitfields are the same format)
        CompactState_MSR msr_state;
        msr_state.link_bits = state.link_bits;
        msr_state.num_links = state.num_links;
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

PlannerResult runAnytimePlanner(const MotionPlannerConfig& config, double memory_before) {
    std::cout << "\n=== ANYTIME WEIGHTED A* ===" << std::endl;

    // Build weight schedule: geometric halving from initial_weight down to 1.0
    std::vector<double> weights;
    double w = config.anytime_initial_weight;
    while (w > 1.0) {
        weights.push_back(w);
        w /= 2.0;
    }
    weights.push_back(1.0);  // Always end with optimal weight

    std::cout << "Weight schedule: [";
    for (size_t i = 0; i < weights.size(); ++i) {
        if (i > 0) std::cout << ", ";
        std::cout << weights[i];
    }
    std::cout << "] (" << weights.size() << " iterations)" << std::endl;

    // Track total time budget
    auto anytime_start = std::chrono::steady_clock::now();
    double total_budget = (config.max_runtime_seconds > 0) ? config.max_runtime_seconds : 300.0;

    PlannerResult best_result;
    double incumbent_cost = std::numeric_limits<double>::max();

    for (size_t iter = 0; iter < weights.size(); ++iter) {
        // Check remaining time
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - anytime_start).count();
        double remaining = total_budget - elapsed;

        if (remaining <= 0) {
            std::cout << "\nAnytime search: time budget exhausted after " << iter << " iterations" << std::endl;
            break;
        }

        // Split remaining time equally among remaining iterations
        size_t iterations_left = weights.size() - iter;
        double time_slice = remaining / iterations_left;

        std::cout << "\n--- Iteration " << (iter + 1) << "/" << weights.size()
                  << " | weight=" << weights[iter]
                  << " | time_slice=" << std::fixed << std::setprecision(1) << time_slice << "s"
                  << " | incumbent_cost=" << (incumbent_cost < std::numeric_limits<double>::max() ? std::to_string(incumbent_cost) : "none")
                  << " ---" << std::endl;

        // Create a modified config for this iteration
        MotionPlannerConfig iter_config = config;
        iter_config.astar_weight = weights[iter];
        iter_config.max_runtime_seconds = time_slice;
        iter_config.anytime_max_cost = incumbent_cost;
        iter_config.anytime_search = false;  // Prevent recursion

        double iter_memory_before = getMemoryUsageMB();

        // Use the single planner timing
        auto iter_start = std::chrono::steady_clock::now();
        PlannerResult iter_result = runSinglePlanner(iter_config, iter_memory_before);
        auto iter_end = std::chrono::steady_clock::now();
        double iter_time = std::chrono::duration<double>(iter_end - iter_start).count();

        if (iter_result.success && iter_result.path) {
            double cost = iter_result.path->cost;
            std::cout << "Iteration " << (iter + 1) << " found solution: cost=" << cost
                      << " nodes=" << iter_result.path->node_expansions
                      << " time=" << std::fixed << std::setprecision(2) << iter_time << "s" << std::endl;

            if (cost < incumbent_cost) {
                incumbent_cost = cost;
                best_result = iter_result;
                best_result.success = true;
                std::cout << "  -> New incumbent! cost=" << incumbent_cost << std::endl;
            }
        } else {
            std::cout << "Iteration " << (iter + 1) << " found no solution (time="
                      << std::fixed << std::setprecision(2) << iter_time << "s)" << std::endl;
        }

        // If we just ran with w=1.0 and found a solution, it's optimal — stop
        if (weights[iter] == 1.0 && iter_result.success) {
            std::cout << "Optimal solution found (w=1.0), stopping." << std::endl;
            break;
        }
    }

    // Track total memory
    double memory_after = getMemoryUsageMB();
    double memory_used = memory_after - memory_before;
    if (memory_used < 0) memory_used = memory_after;
    best_result.memory_used = memory_used;

    auto anytime_end = std::chrono::steady_clock::now();
    double total_time = std::chrono::duration<double>(anytime_end - anytime_start).count();

    std::cout << "\n=== ANYTIME SEARCH COMPLETE ===" << std::endl;
    std::cout << "Total time: " << std::fixed << std::setprecision(2) << total_time << "s" << std::endl;
    if (best_result.success && best_result.path) {
        std::cout << "Best cost: " << best_result.path->cost << std::endl;
        std::cout << "Best solution actions: " << best_result.path->actions.size() << std::endl;
    } else {
        std::cout << "No solution found." << std::endl;
    }

    return best_result;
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

        // Anytime Weighted A*: intercept SINGLE planner type
        if (config.anytime_search && type == PlannerType::SINGLE) {
            result = runAnytimePlanner(config, memory_before);
            outputPlannerResult(result, config);
            return result.success ? 0 : 1;
        }

        switch (type) {
            case PlannerType::SINGLE:
                result = runSinglePlanner(config, memory_before);
                outputPlannerResult(result, config);
                return result.success ? 0 : 1;

            case PlannerType::HIERARCHICAL: {
                std::vector<LinkPose> waypoints;

                if (config.use_automatic_subgoals) {
                    waypoints = generateAutomaticSubgoals(config);
                    if (waypoints.empty()) {
                        // Direct visibility — fall back to single A*
                        std::cout << "No subgoals needed, falling back to single planner." << std::endl;
                        result = runSinglePlanner(config, memory_before);
                        outputPlannerResult(result, config);
                        return result.success ? 0 : 1;
                    }
                } else if (config.use_custom_waypoints) {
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
