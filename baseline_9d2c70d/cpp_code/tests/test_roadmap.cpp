#include "roadmap.hpp"
#include "obstacle_grid.hpp"
#include "msr_kinematic_model.hpp"
#include "motion_planner.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <iomanip>
#include <cmath>
#include <chrono>

// Simple JSON parsing helpers
static std::string read_file_to_string(const std::string &path) {
    std::ifstream in(path);
    if (!in) return std::string();
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

static std::string extract_raw_value(const std::string &content, const std::string &key) {
    std::string pattern = "\"" + key + "\"";
    auto pos = content.find(pattern);
    if (pos == std::string::npos) return {};
    pos = content.find(':', pos);
    if (pos == std::string::npos) return {};
    ++pos;
    while (pos < content.size() && isspace((unsigned char)content[pos])) ++pos;

    // Handle string values
    if (content[pos] == '"') {
        ++pos;
        size_t end = content.find('"', pos);
        if (end == std::string::npos) return {};
        return content.substr(pos, end - pos);
    }

    // Handle arrays
    if (content[pos] == '[') {
        auto end = content.find(']', pos);
        if (end == std::string::npos) return {};
        return content.substr(pos, end - pos + 1);
    }

    // Handle other values (numbers, booleans)
    size_t end = pos;
    while (end < content.size() && content[end] != ',' && content[end] != '\n' &&
           content[end] != '\r' && content[end] != '}') ++end;
    return content.substr(pos, end - pos);
}

static std::vector<double> parse_array_of_doubles(const std::string &s) {
    std::vector<double> out;
    if (s.empty()) return out;
    std::string body = s;
    if (body.front() == '[') body = body.substr(1);
    if (!body.empty() && body.back() == ']') body.pop_back();

    std::istringstream iss(body);
    double value;
    while (iss >> value) {
        out.push_back(value);
        char comma;
        iss >> comma; // Read comma separator
    }
    return out;
}

// Parse obstacles from JSON content
static std::vector<Obstacle> parse_obstacles(const std::string &content) {
    std::vector<Obstacle> obstacles;

    // Find obstacles array
    std::string pattern = "\"obstacles\"";
    auto pos = content.find(pattern);
    if (pos == std::string::npos) return obstacles;

    // Find the opening bracket of the obstacles array
    pos = content.find('[', pos);
    if (pos == std::string::npos) return obstacles;

    // Find each obstacle object
    size_t search_pos = pos + 1;
    while (true) {
        // Find next obstacle object
        auto obj_start = content.find('{', search_pos);
        if (obj_start == std::string::npos) break;

        // Find matching closing brace
        int brace_count = 1;
        size_t obj_end = obj_start + 1;
        while (obj_end < content.size() && brace_count > 0) {
            if (content[obj_end] == '{') brace_count++;
            else if (content[obj_end] == '}') brace_count--;
            obj_end++;
        }
        if (brace_count != 0) break;

        std::string obj_content = content.substr(obj_start, obj_end - obj_start);

        // Extract type
        std::string type_str = extract_raw_value(obj_content, "type");

        if (type_str == "Polygon") {
            // Extract vertices array
            auto vertices_start = obj_content.find("\"vertices\"");
            if (vertices_start != std::string::npos) {
                auto array_start = obj_content.find('[', vertices_start);
                auto array_end = obj_content.rfind(']');
                if (array_start != std::string::npos && array_end != std::string::npos) {
                    std::string vertices_str = obj_content.substr(array_start, array_end - array_start + 1);

                    // Parse vertex pairs
                    std::vector<std::array<double, 2>> vertices;
                    size_t vertex_pos = 1;
                    while (vertex_pos < vertices_str.size()) {
                        auto pair_start = vertices_str.find('[', vertex_pos);
                        if (pair_start == std::string::npos) break;
                        auto pair_end = vertices_str.find(']', pair_start);
                        if (pair_end == std::string::npos) break;

                        std::string pair_str = vertices_str.substr(pair_start + 1, pair_end - pair_start - 1);
                        std::istringstream iss(pair_str);
                        double x, y;
                        char comma;
                        if (iss >> x >> comma >> y) {
                            vertices.push_back({x, y});
                        }
                        vertex_pos = pair_end + 1;
                    }

                    if (vertices.size() >= 3) {
                        obstacles.push_back(Obstacle(vertices, Obstacle::Type::POLYGON));
                    }
                }
            }
        }
        else if (type_str == "Circle") {
            // Extract center and radius
            std::string center_str = extract_raw_value(obj_content, "center");
            std::string radius_str = extract_raw_value(obj_content, "radius");

            auto center_vals = parse_array_of_doubles(center_str);
            if (center_vals.size() >= 2 && !radius_str.empty()) {
                std::array<double, 2> center = {center_vals[0], center_vals[1]};
                double radius = std::stod(radius_str);
                obstacles.push_back(Obstacle::createCircle(center, radius));
            }
        }

        search_pos = obj_end;

        // Check if we've reached the end of obstacles array
        auto next_brace = content.find(']', search_pos);
        auto next_obj = content.find('{', search_pos);
        if (next_brace < next_obj) break;
    }

    return obstacles;
}

int main(int argc, char* argv[]) {
    std::cout << "\n=== Roadmap Construction Test ===\n\n";

    // Get scenario file path
    std::string scenario_file = "Scenarios/test1_collision_test.json";
    if (argc > 1) {
        scenario_file = argv[1];
    }

    std::cout << "Loading scenario: " << scenario_file << "\n";

    // Read and parse scenario file
    std::string content = read_file_to_string(scenario_file);
    if (content.empty()) {
        std::cerr << "❌ Failed to read scenario file: " << scenario_file << "\n";
        return 1;
    }

    // Parse environment borders
    std::string borders_str = extract_raw_value(content, "borders");
    auto borders = parse_array_of_doubles(borders_str);
    if (borders.size() != 4) {
        std::cerr << "❌ Failed to parse borders\n";
        return 1;
    }
    std::cout << "✓ Borders: [" << borders[0] << ", " << borders[1] << ", "
              << borders[2] << ", " << borders[3] << "]\n";

    // Parse clearance
    std::string clearance_str = extract_raw_value(content, "clearance");
    double clearance = clearance_str.empty() ? 1.0 : std::stod(clearance_str);
    std::cout << "✓ Clearance: " << clearance << "\n";

    // Parse obstacles
    auto obstacles = parse_obstacles(content);
    std::cout << "✓ Parsed " << obstacles.size() << " obstacles\n";

    // Parse start pose (from base position and orientation)
    std::string base_pos_str = extract_raw_value(content, "base_position");
    std::string base_orient_str = extract_raw_value(content, "base_orientation");
    auto base_pos_vals = parse_array_of_doubles(base_pos_str);
    auto base_orient_vals = parse_array_of_doubles(base_orient_str);

    if (base_pos_vals.size() != 3 || base_orient_vals.size() != 3) {
        std::cerr << "❌ Failed to parse start pose\n";
        return 1;
    }

    std::array<double, 3> start_position = {base_pos_vals[0], base_pos_vals[1], base_pos_vals[2]};
    std::array<double, 3> start_orientation = {base_orient_vals[0], base_orient_vals[1], base_orient_vals[2]};
    LinkPose start_pose(start_position, start_orientation, -1);
    std::cout << "✓ Start pose: [" << start_position[0] << ", " << start_position[1] << ", " << start_position[2] << "] "
              << "orient: [" << start_orientation[0] << ", " << start_orientation[1] << ", " << start_orientation[2] << "]\n";

    // Parse goal pose
    std::string goal_pos_str = extract_raw_value(content, "position");
    std::string goal_orient_str = extract_raw_value(content, "orientation");
    auto goal_pos_vals = parse_array_of_doubles(goal_pos_str);
    auto goal_orient_vals = parse_array_of_doubles(goal_orient_str);

    if (goal_pos_vals.size() != 3 || goal_orient_vals.size() != 3) {
        std::cerr << "❌ Failed to parse goal pose\n";
        return 1;
    }

    std::array<double, 3> goal_position = {goal_pos_vals[0], goal_pos_vals[1], goal_pos_vals[2]};
    std::array<double, 3> goal_orientation = {goal_orient_vals[0], goal_orient_vals[1], goal_orient_vals[2]};
    LinkPose goal_pose(goal_position, goal_orientation, -1);
    std::cout << "✓ Goal pose: [" << goal_position[0] << ", " << goal_position[1] << ", " << goal_position[2] << "] "
              << "orient: [" << goal_orientation[0] << ", " << goal_orientation[1] << ", " << goal_orientation[2] << "]\n";

    std::cout << "\n--- Creating Obstacle Grid ---\n";

    // Create obstacle grid with proper parameters
    double min_robot_radius = MSR_Kinematic_Model::rmin;
    double max_robot_radius = MSR_Kinematic_Model::rmax;
    std::array<double, 4> borders_array = {borders[0], borders[1], borders[2], borders[3]};

    ObstacleList obstacle_list;
    for (const auto& obstacle : obstacles) {
        obstacle_list.push_back(obstacle);
    }

    ObstacleGrid obstacle_grid(min_robot_radius, max_robot_radius, clearance,
                               borders_array, obstacle_list);
    std::cout << "✓ Obstacle grid created with " << obstacles.size() << " obstacles\n";

    std::cout << "\n--- Constructing Roadmap ---\n";

    // Roadmap parameters
    double step_size = 200.0;  // Distance step for action generation
    int max_bends = 2;  // Maximum bends for action generation

    std::cout << "Parameters:\n";
    std::cout << "  - Step size: " << step_size << "\n";
    std::cout << "  - Max bends: " << max_bends << "\n";

    try {
        // Construct roadmap
        auto start_time = std::chrono::high_resolution_clock::now();

        Roadmap roadmap(start_pose, goal_pose, obstacle_grid,
                       step_size, max_bends);

        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

        std::cout << "\n✅ Roadmap constructed successfully!\n";
        std::cout << "   Construction time: " << duration.count() << " ms\n";
        std::cout << "   Total nodes: " << roadmap.size() << "\n";

        // Analyze roadmap structure
        std::cout << "\n--- Roadmap Analysis ---\n";

        auto start_node = roadmap.get_start_node();
        auto goal_node = roadmap.get_goal_node();

        std::cout << "✓ Start node created\n";
        std::cout << "✓ Goal node created\n";
        std::cout << "✓ Obstacle nodes: " << roadmap.get_obstacle_nodes().size() << "\n";
        std::cout << "  (Edges generated dynamically during search)\n";

        // Test BuildingBlocks_Roadmap
        std::cout << "\n--- Testing BuildingBlocks_Roadmap ---\n";

        auto roadmap_ptr = std::make_shared<Roadmap>(start_pose, goal_pose, obstacle_grid,
                                                       step_size, max_bends);

        auto obstacle_grid_ptr = std::make_shared<ObstacleGrid>(obstacle_grid);

        std::string goal_tol_str = extract_raw_value(content, "tolerance_radius");
        std::string goal_orient_tol_str = extract_raw_value(content, "orientation_tolerance_rad");
        double goal_tol = goal_tol_str.empty() ? 26.0 : std::stod(goal_tol_str);
        double goal_orient_tol = goal_orient_tol_str.empty() ? 0.22 : std::stod(goal_orient_tol_str);

        BuildingBlocks_Roadmap bb_roadmap(roadmap_ptr, obstacle_grid_ptr, goal_pose, goal_tol, goal_orient_tol);

        std::cout << "✓ BuildingBlocks_Roadmap created\n";
        std::cout << "  - Goal tolerance radius: " << goal_tol << "\n";
        std::cout << "  - Goal orientation tolerance: " << goal_orient_tol << "\n";

        // Test heuristic
        Node<RoadmapState, RoadmapAction> start_node_wrapped;
        start_node_wrapped.state = roadmap_ptr->get_start_node();
        start_node_wrapped.cost = 0.0;

        double h = bb_roadmap.heuristic(start_node_wrapped);
        std::cout << "✓ Heuristic from start to goal: " << std::fixed << std::setprecision(2) << h << "\n";

        // Test successors
        auto successors = bb_roadmap.successors(start_node_wrapped);
        std::cout << "✓ Successors from start node: " << successors.size() << "\n";

        // Test goal check
        Node<RoadmapState, RoadmapAction> goal_node_wrapped;
        goal_node_wrapped.state = roadmap_ptr->get_goal_node();
        goal_node_wrapped.cost = 0.0;

        bool at_goal = bb_roadmap.is_goal(goal_node_wrapped);
        std::cout << "✓ Goal check (should be true): " << (at_goal ? "true" : "false") << "\n";

        if (!at_goal) {
            std::cerr << "❌ Goal check failed!\n";
            return 1;
        }

        // Test edge evaluation
        bool edge_valid = bb_roadmap.edge_evaluation(goal_node_wrapped, start_node_wrapped);
        std::cout << "✓ Edge evaluation (always true for roadmap): " << (edge_valid ? "true" : "false") << "\n";

        std::cout << "\n✅ All tests passed!\n\n";

    } catch (const std::exception& e) {
        std::cerr << "❌ Exception during roadmap construction: " << e.what() << "\n";
        return 1;
    }

    return 0;
}
