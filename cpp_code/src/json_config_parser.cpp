#include "json_config_parser.hpp"
#include <sstream>
#include <fstream>
#include <stdexcept>
#include <algorithm>
#include <cctype>
#include <limits>

// Simple JSON parsing helpers
namespace {
    // Forward declarations
    std::string extractValue(const std::string& json, const std::string& key);

    std::string trim(const std::string& str) {
        size_t first = str.find_first_not_of(" \t\n\r");
        if (first == std::string::npos) return "";
        size_t last = str.find_last_not_of(" \t\n\r");
        return str.substr(first, last - first + 1);
    }

    double parseNumber(const std::string& str) {
        std::string trimmed_str = trim(str);
        try {
            return std::stod(trimmed_str);
        } catch (const std::exception& e) {
            throw std::runtime_error("Failed to parse number from string: '" + trimmed_str + "' (error: " + e.what() + ")");
        }
    }

    int parseInt(const std::string& str) {
        return std::stoi(trim(str));
    }

    bool parseBool(const std::string& str) {
        std::string trimmed = trim(str);
        // Convert to lowercase for comparison
        std::transform(trimmed.begin(), trimmed.end(), trimmed.begin(), ::tolower);
        return (trimmed == "true" || trimmed == "1");
    }

    std::string parseString(const std::string& str) {
        std::string trimmed = trim(str);
        if (trimmed.front() == '"' && trimmed.back() == '"') {
            return trimmed.substr(1, trimmed.size() - 2);
        }
        return trimmed;
    }

    std::array<double, 3> parseArray3(const std::string& str) {
        std::array<double, 3> result = {0.0, 0.0, 0.0};
        std::string trimmed = trim(str);

        // Remove brackets
        if (trimmed.front() == '[') trimmed = trimmed.substr(1);
        if (trimmed.back() == ']') trimmed = trimmed.substr(0, trimmed.size() - 1);

        std::stringstream ss(trimmed);
        std::string token;
        int idx = 0;
        while (std::getline(ss, token, ',') && idx < 3) {
            result[idx++] = parseNumber(token);
        }
        return result;
    }

    std::array<double, 4> parseArray4(const std::string& str) {
        std::array<double, 4> result = {0.0, 0.0, 0.0, 0.0};
        std::string trimmed = trim(str);

        // Remove brackets
        if (trimmed.front() == '[') trimmed = trimmed.substr(1);
        if (trimmed.back() == ']') trimmed = trimmed.substr(0, trimmed.size() - 1);

        std::stringstream ss(trimmed);
        std::string token;
        int idx = 0;
        while (std::getline(ss, token, ',') && idx < 4) {
            result[idx++] = parseNumber(token);
        }
        return result;
    }

    std::array<double, 2> parseArray2(const std::string& str) {
        std::array<double, 2> result = {0.0, 0.0};
        std::string trimmed = trim(str);

        // Remove brackets
        if (trimmed.front() == '[') trimmed = trimmed.substr(1);
        if (trimmed.back() == ']') trimmed = trimmed.substr(0, trimmed.size() - 1);

        std::stringstream ss(trimmed);
        std::string token;
        int idx = 0;
        while (std::getline(ss, token, ',') && idx < 2) {
            result[idx++] = parseNumber(token);
        }
        return result;
    }

    std::vector<std::string> parseStringArray(const std::string& str) {
        std::vector<std::string> result;
        if (str.empty() || str == "[]") {
            return result;
        }

        std::string trimmed = trim(str);

        // Check for JSON null
        if (trimmed == "null") {
            return result;
        }

        // Remove brackets
        if (trimmed.front() == '[') trimmed = trimmed.substr(1);
        if (trimmed.back() == ']') trimmed = trimmed.substr(0, trimmed.size() - 1);

        // Parse quoted strings
        size_t pos = 0;
        while (pos < trimmed.size()) {
            // Skip whitespace and commas
            while (pos < trimmed.size() && (isspace(trimmed[pos]) || trimmed[pos] == ',')) {
                pos++;
            }
            if (pos >= trimmed.size()) break;

            // Parse quoted string
            if (trimmed[pos] == '"') {
                pos++;  // Skip opening quote
                size_t end = trimmed.find('"', pos);
                if (end == std::string::npos) break;
                result.push_back(trimmed.substr(pos, end - pos));
                pos = end + 1;
            } else {
                // Parse unquoted token
                size_t end = pos;
                while (end < trimmed.size() && !isspace(trimmed[end]) && trimmed[end] != ',') {
                    end++;
                }
                result.push_back(trimmed.substr(pos, end - pos));
                pos = end;
            }
        }
        return result;
    }

    ObstacleList parseObstacles(const std::string& env_str) {
        ObstacleList obstacles;

        std::string obstacles_str = extractValue(env_str, "obstacles");
        if (obstacles_str.empty() || obstacles_str == "[]") {
            return obstacles;
        }

        // Remove outer brackets
        if (obstacles_str.front() == '[') obstacles_str = obstacles_str.substr(1);
        if (obstacles_str.back() == ']') obstacles_str = obstacles_str.substr(0, obstacles_str.size() - 1);

        // Parse each obstacle object
        size_t pos = 0;
        while (pos < obstacles_str.size()) {
            // Find next obstacle object
            size_t obj_start = obstacles_str.find('{', pos);
            if (obj_start == std::string::npos) break;

            // Find matching closing brace
            int brace_count = 1;
            size_t obj_end = obj_start + 1;
            while (obj_end < obstacles_str.size() && brace_count > 0) {
                if (obstacles_str[obj_end] == '{') brace_count++;
                if (obstacles_str[obj_end] == '}') brace_count--;
                obj_end++;
            }

            std::string obstacle_obj = obstacles_str.substr(obj_start, obj_end - obj_start);

            // Check obstacle type
            std::string type_str = extractValue(obstacle_obj, "type");

            if (type_str.find("Circle") != std::string::npos) {
                // Handle Circle obstacle
                std::string center_str = extractValue(obstacle_obj, "center");
                std::string radius_str = extractValue(obstacle_obj, "radius");

                if (!center_str.empty() && !radius_str.empty()) {
                    auto center = parseArray2(center_str);
                    double radius = std::stod(radius_str);

                    // Create Obstacle object from circle
                    obstacles.push_back(Obstacle::createCircle(center, radius, 32));
                }
            } else {
                // Handle Polygon obstacle (default)
                std::string vertices_str = extractValue(obstacle_obj, "vertices");
                if (!vertices_str.empty()) {
                    std::vector<std::array<double, 2>> vertex_list;

                    // Remove outer brackets
                    if (vertices_str.front() == '[') vertices_str = vertices_str.substr(1);
                    if (vertices_str.back() == ']') vertices_str = vertices_str.substr(0, vertices_str.size() - 1);

                    // Parse each vertex
                    size_t v_pos = 0;
                    while (v_pos < vertices_str.size()) {
                        size_t v_start = vertices_str.find('[', v_pos);
                        if (v_start == std::string::npos) break;

                        size_t v_end = vertices_str.find(']', v_start);
                        if (v_end == std::string::npos) break;

                        std::string vertex_str = vertices_str.substr(v_start, v_end - v_start + 1);
                        vertex_list.push_back(parseArray2(vertex_str));

                        v_pos = v_end + 1;
                    }

                    if (!vertex_list.empty()) {
                        obstacles.emplace_back(vertex_list, Obstacle::Type::POLYGON);
                    }
                }
            }

            pos = obj_end;
        }

        return obstacles;
    }

    std::string extractValue(const std::string& json, const std::string& key) {
        std::string search = "\"" + key + "\"";
        size_t pos = json.find(search);
        if (pos == std::string::npos) {
            return "";
        }

        pos = json.find(':', pos);
        if (pos == std::string::npos) return "";
        pos++;

        // Skip whitespace
        while (pos < json.size() && std::isspace(json[pos])) pos++;

        if (json[pos] == '"') {
            // String value
            size_t end = json.find('"', pos + 1);
            return json.substr(pos, end - pos + 1);
        } else if (json[pos] == '[') {
            // Array value
            int bracket_count = 1;
            size_t start = pos;
            pos++;
            while (pos < json.size() && bracket_count > 0) {
                if (json[pos] == '[') bracket_count++;
                if (json[pos] == ']') bracket_count--;
                pos++;
            }
            return json.substr(start, pos - start);
        } else if (json[pos] == '{') {
            // Object value
            int brace_count = 1;
            size_t start = pos;
            pos++;
            while (pos < json.size() && brace_count > 0) {
                if (json[pos] == '{') brace_count++;
                if (json[pos] == '}') brace_count--;
                pos++;
            }
            return json.substr(start, pos - start);
        } else {
            // Number or boolean
            size_t end = pos;
            while (end < json.size() && json[end] != ',' && json[end] != '}' && json[end] != ']') {
                end++;
            }
            return json.substr(pos, end - pos);
        }
    }
}

MotionPlannerConfig MotionPlannerConfig::fromJsonFile(const std::string& filename) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        throw std::runtime_error("Failed to open file: " + filename);
    }

    std::stringstream buffer;
    buffer << file.rdbuf();
    return fromJsonString(buffer.str());
}

MotionPlannerConfig MotionPlannerConfig::fromJsonString(const std::string& json_str) {
    MotionPlannerConfig config;

    // ========================================================================
    // Extract run_parameters with defaults
    // ========================================================================
    std::string run_params = extractValue(json_str, "run_parameters");

    std::string planner_str = extractValue(run_params, "planner");
    config.planner = planner_str.empty() ? "Astar" : parseString(planner_str);

    std::string astar_weight_str = extractValue(run_params, "Astar_weight");
    config.astar_weight = astar_weight_str.empty() ? 1.0 : parseNumber(astar_weight_str);

    std::string astar_heuristic_str = extractValue(run_params, "Astar_heuristic");
    config.astar_heuristic = astar_heuristic_str.empty() ? "Euclidean" : parseString(astar_heuristic_str);

    std::string max_nodes_str = extractValue(run_params, "max_nodes");
    config.max_nodes = max_nodes_str.empty() ? 10000000 : parseInt(max_nodes_str);

    std::string max_memory_str = extractValue(run_params, "max_memory_mb");
    config.max_memory_mb = max_memory_str.empty() ? 0.0 : parseNumber(max_memory_str);

    std::string max_runtime_str = extractValue(run_params, "max_runtime_seconds");
    config.max_runtime_seconds = max_runtime_str.empty() ? 300.0 : parseNumber(max_runtime_str);

    std::string random_seed_str = extractValue(run_params, "random_seed");
    config.random_seed = random_seed_str.empty() ? 42 : static_cast<unsigned int>(parseInt(random_seed_str));

    std::string validate_result_str = extractValue(run_params, "validate_result");
    config.validate_result = validate_result_str.empty() ? false : parseBool(validate_result_str);

    std::string collision_cache_flag_str = extractValue(run_params, "collision_cache_flag");
    config.collision_cache_flag = collision_cache_flag_str.empty() ? true : parseBool(collision_cache_flag_str);

    std::string beam_search_open_list_size_str = extractValue(run_params, "beam_search_open_list_size");
    config.beam_search_open_list_size = beam_search_open_list_size_str.empty() ? 100 : parseInt(beam_search_open_list_size_str);

    std::string use_macro_actions_str = extractValue(run_params, "use_macro_actions");
    config.use_macro_actions = use_macro_actions_str.empty() ? false : parseBool(use_macro_actions_str);

    std::string euclidean_global_lookahead_str = extractValue(run_params, "euclidean_global_heuristic_lookahead");
    config.euclidean_global_heuristic_lookahead = euclidean_global_lookahead_str.empty() ? 1 : parseInt(euclidean_global_lookahead_str);

    std::string relative_move_actuator_cost_str = extractValue(run_params, "relative_move_actuator_cost");
    config.relative_move_actuator_cost = relative_move_actuator_cost_str.empty() ? 1.0 : parseNumber(relative_move_actuator_cost_str);

    std::string lazy_collision_detection_str = extractValue(run_params, "lazy_collision_detection");
    config.lazy_collision_detection = lazy_collision_detection_str.empty() ? true : parseBool(lazy_collision_detection_str);

    std::string fk_cache_mode_str = extractValue(run_params, "fk_cache_mode");
    config.fk_cache_mode = fk_cache_mode_str.empty() ? 2 : parseInt(fk_cache_mode_str);

    std::string anytime_search_str = extractValue(run_params, "anytime_search");
    config.anytime_search = anytime_search_str.empty() ? false : parseBool(anytime_search_str);

    std::string anytime_initial_weight_str = extractValue(run_params, "anytime_initial_weight");
    config.anytime_initial_weight = anytime_initial_weight_str.empty() ? 10.0 : parseNumber(anytime_initial_weight_str);

    config.anytime_max_cost = std::numeric_limits<double>::max();  // Set programmatically by anytime loop

    std::string use_automatic_subgoals_str = extractValue(run_params, "use_automatic_subgoals");
    config.use_automatic_subgoals = use_automatic_subgoals_str.empty() ? true : parseBool(use_automatic_subgoals_str);

    std::string segment_timeout_str = extractValue(run_params, "segment_timeout_seconds");
    config.segment_timeout_seconds = segment_timeout_str.empty() ? 15.0 : parseNumber(segment_timeout_str);

    std::string use_progressive_restriction_str = extractValue(run_params, "use_progressive_restriction");
    config.use_progressive_restriction = use_progressive_restriction_str.empty() ? false : parseBool(use_progressive_restriction_str);

    std::string active_links_margin_str = extractValue(run_params, "active_links_margin");
    config.active_links_margin = active_links_margin_str.empty() ? 2.1 : parseNumber(active_links_margin_str);

    config.min_actuator_link = 0;  // Runtime-only, computed per segment by hierarchical planner

    std::string use_roadmap_str = extractValue(run_params, "use_roadmap");
    config.use_roadmap = use_roadmap_str.empty() ? false : parseBool(use_roadmap_str);

    // ========================================================================
    // Extract robot parameters with defaults
    // ========================================================================
    std::string robot = extractValue(json_str, "robot");

    std::string robot_type_str = extractValue(robot, "type");
    config.robot_type = robot_type_str.empty() ? "MSR_Kinematic_Model" : parseString(robot_type_str);

    std::string number_of_links_str = extractValue(robot, "number_of_links");
    config.number_of_links = number_of_links_str.empty() ? 30 : parseInt(number_of_links_str);

    std::string scale_str = extractValue(robot, "scale");
    config.scale = scale_str.empty() ? 1.0 : parseNumber(scale_str);

    std::string base_position_str = extractValue(robot, "base_position");
    config.base_position = base_position_str.empty() ?
        std::array<double, 3>{0.0, 0.0, 0.0} : parseArray3(base_position_str);

    std::string base_orientation_str = extractValue(robot, "base_orientation");
    config.base_orientation = base_orientation_str.empty() ?
        std::array<double, 3>{1.0, 0.0, 0.0} : parseArray3(base_orientation_str);

    std::string bent_link_angle_str = extractValue(robot, "bent_link_angle_rad");
    config.bent_link_angle_rad = bent_link_angle_str.empty() ? 0.21 : parseNumber(bent_link_angle_str);

    std::string l_dyn_str = extractValue(robot, "l_dyn");
    config.l_dyn = l_dyn_str.empty() ? 15.0 : parseNumber(l_dyn_str);

    std::string l_stat_str = extractValue(robot, "l_stat");
    config.l_stat = l_stat_str.empty() ? 35.0 : parseNumber(l_stat_str);

    std::string r_max_str = extractValue(robot, "r_max");
    config.r_max = r_max_str.empty() ? 10.0 : parseNumber(r_max_str);

    std::string r_min_str = extractValue(robot, "r_min");
    config.r_min = r_min_str.empty() ? 8.0 : parseNumber(r_min_str);

    // Parse initial robot state (optional - defaults to all contracted, actuator at link 0)
    std::string initial_state_str = extractValue(robot, "initial_state");
    initial_state_str = trim(initial_state_str);
    config.initial_state = (initial_state_str.empty() || initial_state_str == "null")
        ? std::vector<std::string>()
        : parseStringArray(initial_state_str);

    std::string initial_actuator_link_str = extractValue(robot, "initial_actuator_link");
    initial_actuator_link_str = trim(initial_actuator_link_str);
    config.initial_actuator_link = (initial_actuator_link_str.empty() || initial_actuator_link_str == "null")
        ? 0 : parseInt(initial_actuator_link_str);

    std::string initial_actuator_right_str = extractValue(robot, "initial_actuator_right");
    initial_actuator_right_str = trim(initial_actuator_right_str);
    config.initial_actuator_right = (initial_actuator_right_str.empty() || initial_actuator_right_str == "null")
        ? true : parseBool(initial_actuator_right_str);

    // ========================================================================
    // Extract environment parameters with defaults
    // ========================================================================
    std::string environment = extractValue(json_str, "environment");

    std::string clearance_str = extractValue(environment, "clearance");
    config.clearance = clearance_str.empty() ? 5.0 : parseNumber(clearance_str);

    std::string borders_str = extractValue(environment, "borders");
    config.borders = borders_str.empty() ?
        std::array<double, 4>{-100.0, 1200.0, -480.0, 400.0} :
        parseArray4(borders_str);

    config.obstacles = parseObstacles(environment);

    std::string quick_collision_str = extractValue(environment, "quick_collision_detection");
    config.quick_collision_detection = quick_collision_str.empty() ? true : parseBool(quick_collision_str);

    // ========================================================================
    // Extract goal parameters with defaults
    // ========================================================================
    std::string goal = extractValue(json_str, "goal");

    std::string goal_position_str = extractValue(goal, "position");
    config.goal_position = goal_position_str.empty() ?
        std::array<double, 3>{0.0, 0.0, 0.0} : parseArray3(goal_position_str);

    std::string goal_orientation_str = extractValue(goal, "orientation");
    config.goal_orientation = goal_orientation_str.empty() ?
        std::array<double, 3>{1.0, 0.0, 0.0} : parseArray3(goal_orientation_str);

    std::string tolerance_radius_str = extractValue(goal, "tolerance_radius");
    config.tolerance_radius = tolerance_radius_str.empty() ? 26.0 : parseNumber(tolerance_radius_str);

    std::string orientation_tolerance_str = extractValue(goal, "orientation_tolerance_rad");
    config.orientation_tolerance_rad = orientation_tolerance_str.empty() ? 0.22 : parseNumber(orientation_tolerance_str);

    // ========================================================================
    // Extract roadmap parameters with defaults
    // ========================================================================
    std::string roadmap = extractValue(json_str, "roadmap");

    std::string solve_for_roadmap_str = extractValue(roadmap, "solve_for_roadmap");
    config.solve_for_roadmap = solve_for_roadmap_str.empty() ? false : parseBool(solve_for_roadmap_str);

    std::string step_size_str = extractValue(roadmap, "step_size");
    config.step_size = step_size_str.empty() ? 200.0 : parseNumber(step_size_str);

    std::string max_bends_str = extractValue(roadmap, "max_bends");
    config.max_bends = max_bends_str.empty() ? 2 : parseInt(max_bends_str);

    std::string use_obs_verts_str = extractValue(roadmap, "use_obstacle_vertices");
    config.use_obstacle_vertices = use_obs_verts_str.empty() ? true : parseBool(use_obs_verts_str);

    std::string discretize_obs_orient_str = extractValue(roadmap, "discretize_obstacle_orientations");
    config.discretize_obstacle_orientations = discretize_obs_orient_str.empty() ? true : parseBool(discretize_obs_orient_str);

    std::string allow_dynamic_nodes_str = extractValue(roadmap, "allow_dynamic_nodes");
    config.allow_dynamic_nodes = allow_dynamic_nodes_str.empty() ? false : parseBool(allow_dynamic_nodes_str);

    std::string roadmap_tolerance_scale_str = extractValue(roadmap, "roadmap_tolerance_scale");
    config.roadmap_tolerance_scale = roadmap_tolerance_scale_str.empty() ? 2.0 : parseNumber(roadmap_tolerance_scale_str);

    // ========================================================================
    // Extract waypoint parameters with defaults
    // ========================================================================
    std::string use_custom_waypoints_str = extractValue(run_params, "use_custom_waypoints");
    config.use_custom_waypoints = use_custom_waypoints_str.empty() ? false : parseBool(use_custom_waypoints_str);

    // Parse waypoints array if present
    std::string waypoints_str = extractValue(json_str, "waypoints");
    if (!waypoints_str.empty() && waypoints_str != "[]") {
        // Parse array of pose tuples: [[[x,y,z], [ox,oy,oz]], ...]
        std::string trimmed = trim(waypoints_str);
        if (trimmed.front() == '[') trimmed = trimmed.substr(1);
        if (trimmed.back() == ']') trimmed = trimmed.substr(0, trimmed.size() - 1);

        size_t pos = 0;
        while (pos < trimmed.size()) {
            // Find start of waypoint tuple
            size_t tuple_start = trimmed.find('[', pos);
            if (tuple_start == std::string::npos) break;

            // Find matching bracket for this tuple
            int bracket_count = 1;
            size_t tuple_end = tuple_start + 1;
            while (tuple_end < trimmed.size() && bracket_count > 0) {
                if (trimmed[tuple_end] == '[') bracket_count++;
                if (trimmed[tuple_end] == ']') bracket_count--;
                tuple_end++;
            }

            std::string tuple_str = trimmed.substr(tuple_start, tuple_end - tuple_start);

            // Extract position and orientation from tuple
            // Format: [[x,y,z], [ox,oy,oz]]
            // Skip the outer opening bracket to find the inner arrays
            size_t pos_start = tuple_str.find('[', 1);  // Start search after first bracket
            size_t pos_end = tuple_str.find(']', pos_start);
            std::string position_str = tuple_str.substr(pos_start, pos_end - pos_start + 1);

            size_t ori_start = tuple_str.find('[', pos_end);
            size_t ori_end = tuple_str.find(']', ori_start);
            std::string orientation_str = tuple_str.substr(ori_start, ori_end - ori_start + 1);

            std::array<double, 3> position = parseArray3(position_str);
            std::array<double, 3> orientation = parseArray3(orientation_str);

            config.waypoints.push_back({position, orientation});

            pos = tuple_end;
        }
    }

    // ========================================================================
    // Extract partial abstraction parameters with defaults
    // ========================================================================
    std::string partial_abstraction = extractValue(json_str, "partial_abstraction");

    std::string pa_num_links_str = extractValue(partial_abstraction, "number_of_links");
    config.partial_abstraction_num_links = pa_num_links_str.empty() ? 0 : parseInt(pa_num_links_str);

    std::string pa_check_ee_str = extractValue(partial_abstraction, "check_end_effector");
    config.partial_abstraction_check_end_effector = pa_check_ee_str.empty() ? false : parseBool(pa_check_ee_str);

    std::string pa_random_str = extractValue(partial_abstraction, "randomly_select_link");
    config.partial_abstraction_randomly_select_link = pa_random_str.empty() ? false : parseBool(pa_random_str);

    std::string pa_reselect_str = extractValue(partial_abstraction, "reselect_links_every_call");
    config.partial_abstraction_reselect_links_every_call = pa_reselect_str.empty() ? true : parseBool(pa_reselect_str);

    std::string pa_astar_weight_str = extractValue(partial_abstraction, "astar_weight");
    config.partial_abstraction_astar_weight = pa_astar_weight_str.empty() ? 1.0 : parseNumber(pa_astar_weight_str);

    std::string pa_max_nodes_str = extractValue(partial_abstraction, "max_nodes");
    config.partial_abstraction_max_nodes = pa_max_nodes_str.empty() ? 100000 : parseInt(pa_max_nodes_str);

    std::string pa_collision_cache_str = extractValue(partial_abstraction, "collision_cache_enabled");
    config.partial_abstraction_collision_cache_enabled = pa_collision_cache_str.empty() ? true : parseBool(pa_collision_cache_str);

    // ========================================================================
    // Parallel Parameters
    // ========================================================================
    std::string parallel_params = extractValue(json_str, "parallel_parameters");
    
    std::string use_parallel_runner_str = extractValue(parallel_params, "use_parallel_runner");
    config.use_parallel_runner = use_parallel_runner_str.empty() ? false : parseBool(use_parallel_runner_str);

    std::string execution_threads_str = extractValue(parallel_params, "execution_threads");
    config.execution_threads = execution_threads_str.empty() ? 4 : parseInt(execution_threads_str);

    return config;
}

std::ostream& operator<<(std::ostream& os, const MotionPlannerConfig& config) {
    os << "MotionPlannerConfig:\n";

    // Run parameters
    os << "  Run Parameters:\n";
    os << "    planner: " << config.planner << "\n";
    os << "    astar_weight: " << config.astar_weight << "\n";
    os << "    astar_heuristic: " << config.astar_heuristic << "\n";
    os << "    max_nodes: " << config.max_nodes << "\n";
    os << "    max_memory_mb: " << config.max_memory_mb << "\n";
    os << "    random_seed: " << config.random_seed << "\n";
    os << "    beam_search_open_list_size: " << config.beam_search_open_list_size << "\n";
    os << "    euclidean_global_heuristic_lookahead: " << config.euclidean_global_heuristic_lookahead << "\n";
    os << "    relative_move_actuator_cost: " << config.relative_move_actuator_cost << "\n";
    os << "    use_automatic_subgoals: " << (config.use_automatic_subgoals ? "true" : "false") << "\n";
    os << "    segment_timeout_seconds: " << config.segment_timeout_seconds << "\n";
    os << "    use_progressive_restriction: " << (config.use_progressive_restriction ? "true" : "false") << "\n";
    os << "    active_links_margin: " << config.active_links_margin << "\n";
    os << "    use_roadmap: " << (config.use_roadmap ? "true" : "false") << "\n";

    // Robot parameters
    os << "  Robot Parameters:\n";
    os << "    robot_type: " << config.robot_type << "\n";
    os << "    number_of_links: " << config.number_of_links << "\n";
    os << "    scale: " << config.scale << "\n";
    os << "    base_position: [" << config.base_position[0] << ", "
       << config.base_position[1] << ", " << config.base_position[2] << "]\n";
    os << "    base_orientation: [" << config.base_orientation[0] << ", "
       << config.base_orientation[1] << ", " << config.base_orientation[2] << "]\n";
    os << "    bent_link_angle_rad: " << config.bent_link_angle_rad << "\n";
    os << "    l_dyn: " << config.l_dyn << "\n";
    os << "    l_stat: " << config.l_stat << "\n";
    os << "    r_max: " << config.r_max << "\n";
    os << "    r_min: " << config.r_min << "\n";

    // Environment parameters
    os << "  Environment Parameters:\n";
    os << "    clearance: " << config.clearance << "\n";
    os << "    borders: [" << config.borders[0] << ", " << config.borders[1] << ", "
       << config.borders[2] << ", " << config.borders[3] << "]\n";
    os << "    obstacles: " << config.obstacles.size() << " obstacle(s)\n";
    os << "    quick_collision_detection: " << (config.quick_collision_detection ? "true" : "false") << "\n";

    // Goal parameters
    os << "  Goal Parameters:\n";
    os << "    goal_position: [" << config.goal_position[0] << ", "
       << config.goal_position[1] << ", " << config.goal_position[2] << "]\n";
    os << "    goal_orientation: [" << config.goal_orientation[0] << ", "
       << config.goal_orientation[1] << ", " << config.goal_orientation[2] << "]\n";
    os << "    tolerance_radius: " << config.tolerance_radius << "\n";
    os << "    orientation_tolerance_rad: " << config.orientation_tolerance_rad << "\n";

    // Parallel parameters
    os << "  Parallel Parameters:\n";
    os << "    use_parallel_runner: " << (config.use_parallel_runner ? "true" : "false") << "\n";
    os << "    execution_threads: " << config.execution_threads << "\n";

    // Roadmap parameters
    os << "  Roadmap Parameters:\n";
    os << "    use_roadmap: " << (config.use_roadmap ? "true" : "false") << "\n";
    os << "    solve_for_roadmap: " << (config.solve_for_roadmap ? "true" : "false") << "\n";
    os << "    step_size: " << config.step_size << "\n";
    os << "    max_bends: " << config.max_bends << "\n";
    os << "    use_obstacle_vertices: " << (config.use_obstacle_vertices ? "true" : "false") << "\n";
    os << "    discretize_obstacle_orientations: " << (config.discretize_obstacle_orientations ? "true" : "false") << "\n";
    os << "    allow_dynamic_nodes: " << (config.allow_dynamic_nodes ? "true" : "false") << "\n";

    // Waypoint parameters
    os << "  Waypoint Parameters:\n";
    os << "    use_custom_waypoints: " << (config.use_custom_waypoints ? "true" : "false") << "\n";
    os << "    waypoints: " << config.waypoints.size() << " waypoint(s)\n";
    for (size_t i = 0; i < config.waypoints.size(); ++i) {
        const auto& wp = config.waypoints[i];
        os << "      [" << i << "] pos=[" << wp.first[0] << ", " << wp.first[1] << ", " << wp.first[2]
           << "] ori=[" << wp.second[0] << ", " << wp.second[1] << ", " << wp.second[2] << "]\n";
    }
    os << "    roadmap_tolerance_scale: " << config.roadmap_tolerance_scale << "\n";

    return os;
}

std::string MotionPlannerConfig::toCompactString() const {
    std::ostringstream oss;

    // Format: key=value pairs separated by semicolons
    oss << "planner=" << planner << ";";
    oss << "astar_weight=" << astar_weight << ";";
    oss << "astar_heuristic=" << astar_heuristic << ";";
    oss << "max_nodes=" << max_nodes << ";";
    oss << "max_memory_mb=" << max_memory_mb << ";";
    oss << "max_runtime_seconds=" << max_runtime_seconds << ";";
    oss << "beam_search_open_list_size=" << beam_search_open_list_size << ";";
    oss << "euclidean_global_heuristic_lookahead=" << euclidean_global_heuristic_lookahead << ";";
    oss << "relative_move_actuator_cost=" << relative_move_actuator_cost << ";";
    oss << "fk_cache_mode=" << fk_cache_mode << ";";
    oss << "robot_type=" << robot_type << ";";
    oss << "number_of_links=" << number_of_links << ";";
    oss << "scale=" << scale << ";";
    oss << "base_position=[" << base_position[0] << "," << base_position[1] << "," << base_position[2] << "];";
    oss << "base_orientation=[" << base_orientation[0] << "," << base_orientation[1] << "," << base_orientation[2] << "];";
    oss << "bent_link_angle_rad=" << bent_link_angle_rad << ";";
    oss << "l_dyn=" << l_dyn << ";";
    oss << "l_stat=" << l_stat << ";";
    oss << "r_max=" << r_max << ";";
    oss << "r_min=" << r_min << ";";
    oss << "collision_cache_flag=" << (collision_cache_flag ? "true" : "false") << ";";
    oss << "clearance=" << clearance << ";";
    oss << "borders=[" << borders[0] << "," << borders[1] << "," << borders[2] << "," << borders[3] << "];";
    oss << "num_obstacles=" << obstacles.size() << ";";
    oss << "goal_position=[" << goal_position[0] << "," << goal_position[1] << "," << goal_position[2] << "];";
    oss << "goal_orientation=[" << goal_orientation[0] << "," << goal_orientation[1] << "," << goal_orientation[2] << "];";
    oss << "tolerance_radius=" << tolerance_radius << ";";
    oss << "orientation_tolerance_rad=" << orientation_tolerance_rad << ";";
    oss << "use_automatic_subgoals=" << (use_automatic_subgoals ? "true" : "false") << "|";
    oss << "segment_timeout_seconds=" << segment_timeout_seconds << "|";
    oss << "use_progressive_restriction=" << (use_progressive_restriction ? "true" : "false") << "|";
    oss << "active_links_margin=" << active_links_margin << "|";
    oss << "use_roadmap:" << (use_roadmap ? "true" : "false") << "|";
    oss << "solve_for_roadmap:" << (solve_for_roadmap ? "true" : "false") << "|";
    oss << "step_size:" << step_size << "|";
    oss << "max_bends:" << max_bends << "|";
    oss << "use_obstacle_vertices=" << (use_obstacle_vertices ? "true" : "false") << "|";
    oss << "discretize_obstacle_orientations=" << (discretize_obstacle_orientations ? "true" : "false") << "|";
    oss << "allow_dynamic_nodes=" << (allow_dynamic_nodes ? "true" : "false") << "|";
    oss << "roadmap_tolerance_scale=" << roadmap_tolerance_scale << "|";
    oss << "use_custom_waypoints=" << (use_custom_waypoints ? "true" : "false") << "|";
    oss << "num_waypoints=" << waypoints.size() << "|";
    oss << "partial_abstraction_num_links=" << partial_abstraction_num_links << "|";
    oss << "partial_abstraction_check_end_effector=" << (partial_abstraction_check_end_effector ? "true" : "false") << "|";
    oss << "partial_abstraction_randomly_select_link=" << (partial_abstraction_randomly_select_link ? "true" : "false") << "|";
    oss << "partial_abstraction_reselect_links_every_call=" << (partial_abstraction_reselect_links_every_call ? "true" : "false") << "|";
    oss << "partial_abstraction_astar_weight=" << partial_abstraction_astar_weight << "|";
    oss << "partial_abstraction_max_nodes=" << partial_abstraction_max_nodes << "|";
    oss << "partial_abstraction_collision_cache_enabled=" << (partial_abstraction_collision_cache_enabled ? "true" : "false") << "|";
    oss << "use_parallel_runner=" << (use_parallel_runner ? "true" : "false") << "|";
    oss << "execution_threads=" << execution_threads;

    return oss.str();
}
