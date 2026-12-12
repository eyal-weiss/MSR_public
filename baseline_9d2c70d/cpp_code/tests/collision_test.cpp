#include "msr_kinematic_model.hpp"
#include "collision_detection.hpp"
#include "motion_planner.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <iomanip>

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

static std::vector<std::string> parse_array_of_strings(const std::string &s) {
    std::vector<std::string> out;
    if (s.empty()) return out;
    std::string body = s;
    if (body.front() == '[') body = body.substr(1);
    if (!body.empty() && body.back() == ']') body.pop_back();
    
    // Parse quoted strings
    size_t pos = 0;
    while (pos < body.size()) {
        // Skip whitespace and commas
        while (pos < body.size() && (isspace(body[pos]) || body[pos] == ',')) ++pos;
        if (pos >= body.size()) break;
        
        if (body[pos] == '"') {
            ++pos;
            size_t end = body.find('"', pos);
            if (end == std::string::npos) break;
            out.push_back(body.substr(pos, end - pos));
            pos = end + 1;
        } else {
            // Non-quoted token
            size_t end = pos;
            while (end < body.size() && !isspace(body[end]) && body[end] != ',') ++end;
            out.push_back(body.substr(pos, end - pos));
            pos = end;
        }
    }
    return out;
}

int main(int argc, char const *argv[]) {
    if (argc < 3) {
        std::cerr << "Usage: " << argv[0] << " <input_json> <output_json>" << std::endl;
        return 1;
    }

    std::string input_file = argv[1];
    std::string output_file = argv[2];

    try {
        // Read input JSON
        std::string input_content = read_file_to_string(input_file);
        if (input_content.empty()) {
            std::cerr << "Failed to read input file: " << input_file << std::endl;
            return 1;
        }

        // Parse input
        std::string scenario_file = extract_raw_value(input_content, "scenario_file");
        std::string check_type = extract_raw_value(input_content, "check_type");
        
        // Load configuration from scenario file
        auto config = MotionPlannerConfig::fromJsonFile(scenario_file);
        
        // Create collision detector
        MSRCollisionDetection collision_detector(config.obstacles, config.borders, config.clearance);

        bool result = false;
        int actual_num_links = MSR_Kinematic_Model::number_of_links;

        if (check_type == "state") {
            // State collision check
            std::vector<std::string> state = parse_array_of_strings(extract_raw_value(input_content, "state"));
            
            // Scale states to match scaled number of links
            if (static_cast<int>(state.size()) < actual_num_links) {
                std::vector<std::string> scaled_states;
                for (int i = 0; i < actual_num_links; ++i) {
                    scaled_states.push_back(state[i % state.size()]);
                }
                state = scaled_states;
            } else if (static_cast<int>(state.size()) > actual_num_links) {
                state.resize(actual_num_links);
            }
            
            MSR_Kinematic_Model robot(config);
            robot.set_link_states(state);
            robot.ensure_updated();
            result = collision_detector.is_state_in_collision(robot);
            
        } else if (check_type == "edge") {
            // Edge collision check
            std::vector<std::string> state1 = parse_array_of_strings(extract_raw_value(input_content, "state1"));
            std::vector<std::string> state2 = parse_array_of_strings(extract_raw_value(input_content, "state2"));

            // Scale states to match scaled number of links
            if (static_cast<int>(state1.size()) < actual_num_links) {
                std::vector<std::string> scaled_states;
                for (int i = 0; i < actual_num_links; ++i) {
                    scaled_states.push_back(state1[i % state1.size()]);
                }
                state1 = scaled_states;
            } else if (static_cast<int>(state1.size()) > actual_num_links) {
                state1.resize(actual_num_links);
            }

            if (static_cast<int>(state2.size()) < actual_num_links) {
                std::vector<std::string> scaled_states;
                for (int i = 0; i < actual_num_links; ++i) {
                    scaled_states.push_back(state2[i % state2.size()]);
                }
                state2 = scaled_states;
            } else if (static_cast<int>(state2.size()) > actual_num_links) {
                state2.resize(actual_num_links);
            }

            MSR_Kinematic_Model robot1(config), robot2(config);
            robot1.set_link_states(state1);
            robot2.set_link_states(state2);
            robot1.ensure_updated();
            robot2.ensure_updated();

            // Check like Python: both states AND the edge
            // This matches edge_evaluation behavior - collision if any state is in collision OR edge is in collision
            bool state1_collision = collision_detector.is_state_in_collision(robot1);
            bool state2_collision = collision_detector.is_state_in_collision(robot2);
            bool edge_collision = collision_detector.check_edge_collision(robot1, robot2);
            result = state1_collision || state2_collision || edge_collision;

        } else if (check_type == "circle") {
            // Circle collision check (point with radius)
            std::string x_str = extract_raw_value(input_content, "x");
            std::string y_str = extract_raw_value(input_content, "y");
            std::string radius_str = extract_raw_value(input_content, "radius");

            double x = std::stod(x_str);
            double y = std::stod(y_str);
            double radius = std::stod(radius_str);

            // Check if circle collides with obstacles (including clearance)
            // Use the collision detector's obstacle grid to get nearby obstacles
            auto nearby_obstacles = collision_detector.get_borders();  // Placeholder - need proper method

            // For now, create a circular polygon approximation
            std::vector<std::array<double, 3>> circle_vertices;
            int num_segments = 32;
            for (int i = 0; i < num_segments; ++i) {
                double angle = 2.0 * M_PI * i / num_segments;
                circle_vertices.push_back({
                    x + radius * std::cos(angle),
                    y + radius * std::sin(angle),
                    0.0
                });
            }

            result = collision_detector.is_polygon_in_collision(circle_vertices);

        } else {
            std::cerr << "Unknown check_type: " << check_type << std::endl;
            return 1;
        }

        // Write output JSON
        std::ofstream out(output_file);
        if (!out) {
            std::cerr << "Failed to open output file: " << output_file << std::endl;
            return 1;
        }

        out << std::setprecision(6) << std::fixed;
        out << "{\n";
        out << "  \"in_collision\": " << (result ? "true" : "false") << "\n";
        out << "}\n";
        out.close();

        return 0;

    } catch (const std::exception &e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}
