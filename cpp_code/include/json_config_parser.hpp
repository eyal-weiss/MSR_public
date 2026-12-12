#pragma once

#include "obstacle.hpp"
#include <string>
#include <vector>
#include <array>
#include <iostream>

/**
 * @file json_config_parser.hpp
 * @brief JSON configuration parser for MSR Motion Planning Simulator
 *
 * This parser reads JSON scenario files and extracts configuration parameters
 * into a structured format. Only parses parameters defined in the struct below.
 * Missing parameters use default values. Extra parameters in JSON are ignored.
 */

/**
 * @brief Configuration data parsed from JSON scenario files
 *
 * This structure contains all parameters needed for motion planning.
 * The parser will:
 * - Extract only the fields defined here from JSON
 * - Use default values for missing fields
 * - Ignore any extra fields in the JSON that aren't in this struct
 */
struct MotionPlannerConfig {
    // ========================================================================
    // Run Parameters
    // ========================================================================
    std::string planner;                    // Default: "Astar"
    double astar_weight;                    // Default: 1.0
    std::string astar_heuristic;            // Default: "Euclidean"
    int max_nodes;                          // Default: 10000000
    double max_memory_mb;                   // Default: 0 (unlimited)
    double max_runtime_seconds;             // Default: 300 (5 minutes), 0 = unlimited
    unsigned int random_seed;               // Default: 42
    bool validate_result;                   // Default: false
    bool collision_cache_flag;              // Default: true
    int beam_search_open_list_size;         // Default: 100
    bool use_macro_actions;                 // Default: false (max reps = number_of_links)
    int euclidean_global_heuristic_lookahead; // Default: 1 (lookahead depth for Euclidean_Global heuristic)
    double relative_move_actuator_cost;     // Default: 1.0 (relative cost multiplier for MF/MB actions)
    bool lazy_collision_detection;          // Default: true (defer collision checks to pop time)
    int fk_cache_mode;                      // Default: 2 (0=none, 1=tip_cache, 2=incremental)
    bool anytime_search;                    // Default: false (enable anytime weighted A*)
    double anytime_initial_weight;          // Default: 10.0 (starting weight for anytime search)
    double anytime_max_cost;                // Runtime-only: incumbent cost bound (not parsed from JSON)

    // ========================================================================
    // Robot Parameters
    // ========================================================================
    std::string robot_type;                 // Default: "MSR_Kinematic_Model"
    int number_of_links;                    // Default: 30
    double scale;                           // Default: 1.0
    std::array<double, 3> base_position;    // Default: [0, 0, 0]
    std::array<double, 3> base_orientation; // Default: [1, 0, 0]
    std::vector<std::string> initial_state; // Default: empty (all contracted)
    double bent_link_angle_rad;             // Default: 0.21
    double l_dyn;                           // Default: 15
    double l_stat;                          // Default: 35
    double r_max;                           // Default: 10
    double r_min;                           // Default: 8

    // Initial robot state details
    int initial_actuator_link;              // Default: 0
    bool initial_actuator_right;            // Default: true (true = right, false = left)

    // ========================================================================
    // Environment Parameters
    // ========================================================================
    double clearance;                       // Default: 5.0
    std::array<double, 4> borders;          // Default: [-100, 1200, -480, 400]
    ObstacleList obstacles;                 // Default: empty list
    bool quick_collision_detection;         // Default: true (use voxel-based lookup instead of SAT)

    // ========================================================================
    // Goal Parameters
    // ========================================================================
    std::array<double, 3> goal_position;    // Default: [0, 0, 0]
    std::array<double, 3> goal_orientation; // Default: [1, 0, 0]
    double tolerance_radius;                // Default: 26
    double orientation_tolerance_rad;       // Default: 0.22

    // ========================================================================
    // Roadmap Parameters
    // ========================================================================
    bool use_automatic_subgoals;            // Default: true
    double segment_timeout_seconds;         // Default: 15.0, 0 = use max_runtime_seconds (no backtracking)
    bool use_progressive_restriction;       // Default: false. Enable progressive actuator range restriction with granular phase stepping.
    double active_links_margin;             // Default: 2.1, multiplicative margin for progressive actuator range restriction
    int min_actuator_link;                  // Default: 0 (no restriction). Computed at runtime per segment.
    bool use_roadmap;                       // Default: false
    bool solve_for_roadmap;                 // Default: true
    double step_size;                       // Default: 200.0
    int max_bends;                          // Default: 2
    bool use_obstacle_vertices;             // Default: true
    bool discretize_obstacle_orientations;  // Default: true
    bool allow_dynamic_nodes;               // Default: false
    double roadmap_tolerance_scale;         // Default: 2.0

    // ========================================================================
    // Waypoint Parameters
    // ========================================================================
    bool use_custom_waypoints;              // Default: false
    std::vector<std::pair<std::array<double, 3>, std::array<double, 3>>> waypoints; // Default: empty (pose = position + orientation)

    // ========================================================================
    // Partial Abstraction Heuristic Parameters
    // ========================================================================
    int partial_abstraction_num_links;      // Default: 0 (check all links)
    bool partial_abstraction_check_end_effector; // Default: false
    bool partial_abstraction_randomly_select_link; // Default: false
    bool partial_abstraction_reselect_links_every_call; // Default: true
    double partial_abstraction_astar_weight; // Default: 1.0
    int partial_abstraction_max_nodes;      // Default: 100000
    bool partial_abstraction_collision_cache_enabled; // Default: true

    // ========================================================================
    // Parallel Parameters
    // ========================================================================
    bool use_parallel_runner;               // Default: false
    int execution_threads;                  // Default: 4

    /**
     * @brief Parse configuration from JSON file
     * @param filename Path to JSON scenario file
     * @return Parsed configuration structure with defaults for missing fields
     * @throws std::runtime_error if file cannot be opened
     */
    static MotionPlannerConfig fromJsonFile(const std::string& filename);

    /**
     * @brief Parse configuration from JSON string
     * @param json_str JSON string containing scenario configuration
     * @return Parsed configuration structure with defaults for missing fields
     */
    static MotionPlannerConfig fromJsonString(const std::string& json_str);

    /**
     * @brief Stream output operator for printing configuration
     */
    friend std::ostream& operator<<(std::ostream& os, const MotionPlannerConfig& config);

    /**
     * @brief Convert configuration to compact key-value format for result output
     * @return String with pipe-delimited key:value pairs
     */
    std::string toCompactString() const;
};
