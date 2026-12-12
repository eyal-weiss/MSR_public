#include "msr_kinematic_model.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <tuple>
#include <string>
#include <algorithm>
#include <iomanip>

// Small helpers to extract simple values from the JSON file without introducing
// a dependency on nlohmann::json for this tiny test executable.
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
    // skip whitespace
    while (pos < content.size() && isspace((unsigned char)content[pos])) ++pos;
    // if array
    if (content[pos] == '[') {
        auto end = content.find(']', pos);
        if (end == std::string::npos) return {};
        return content.substr(pos, end - pos + 1);
    }
    // read until comma or newline or brace
    size_t end = pos;
    while (end < content.size() && content[end] != ',' && content[end] != '\n' && content[end] != '\r' && content[end] != '}') ++end;
    return content.substr(pos, end - pos);
}

static std::string extract_object(const std::string &content, const std::string &key) {
    std::string pattern = "\"" + key + "\"";
    auto pos = content.find(pattern);
    if (pos == std::string::npos) return {};
    pos = content.find('{', pos);
    if (pos == std::string::npos) return {};
    int depth = 0;
    size_t i = pos;
    for (; i < content.size(); ++i) {
        if (content[i] == '{') ++depth;
        else if (content[i] == '}') {
            --depth;
            if (depth == 0) break;
        }
    }
    if (i >= content.size()) return {};
    return content.substr(pos, i - pos + 1);
}

static double parse_double(const std::string &s) {
    try { return std::stod(s); } catch (...) { return 0.0; }
}

static int parse_int(const std::string &s) {
    try { return std::stoi(s); } catch (...) { return 0; }
}

static bool parse_bool(const std::string &s) {
    auto lower = s;
    std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
    return (lower.find("true") != std::string::npos);
}

static std::vector<double> parse_array_of_doubles(const std::string &s) {
    std::vector<double> out;
    if (s.empty()) return out;
    std::string body = s;
    // strip brackets
    if (body.front() == '[') body = body.substr(1);
    if (!body.empty() && body.back() == ']') body.pop_back();
    // replace commas with spaces
    for (char &c : body) if (c == ',') c = ' ';
    std::istringstream iss(body);
    double v;
    while (iss >> v) out.push_back(v);
    return out;
}

int main(int argc, char const *argv[])
{
    std::string states_input;
    std::string scenario_file = "Scenarios/test1_collision_test.json";  // Default scenario
    std::string output_file = "frusta_vertices_output.json";
    double scale_override = -1.0;  // -1 means use scenario file value

    if (argc > 1) {
        states_input = argv[1];
    } else {
        std::cerr << "Usage: frusta_vertices_test <states> [--output <file>] [--scale <value>] [--scenario <file>]" << std::endl;
        return 1;
    }

    // Parse optional arguments
    for (int i = 2; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--output" && i + 1 < argc) {
            output_file = argv[++i];
        } else if (arg == "--scale" && i + 1 < argc) {
            scale_override = std::stod(argv[++i]);
        } else if (arg == "--scenario" && i + 1 < argc) {
            scenario_file = argv[++i];
        }
    }

    // Parse JSON file using simple helpers
    std::string json_text = read_file_to_string(scenario_file);
    if (json_text.empty()) {
        std::cerr << "Failed to read scenario file: " << scenario_file << std::endl;
        return 1;
    }

    std::string robot_obj = extract_object(json_text, "robot");
    if (robot_obj.empty()) {
        std::cerr << "Failed to locate 'robot' object in JSON" << std::endl;
        return 1;
    }

    int number_of_links = parse_int(extract_raw_value(robot_obj, "number_of_links"));
    double scale = parse_double(extract_raw_value(robot_obj, "scale"));
    
    // Override scale if provided on command line
    if (scale_override > 0) {
        scale = scale_override;
    }
    
    std::vector<double> base_position = parse_array_of_doubles(extract_raw_value(robot_obj, "base_position"));
    std::vector<double> base_orientation = parse_array_of_doubles(extract_raw_value(robot_obj, "base_orientation"));
    double bent_link_angle_rad = parse_double(extract_raw_value(robot_obj, "bent_link_angle_rad"));
    double l_dyn = parse_double(extract_raw_value(robot_obj, "l_dyn"));
    double l_stat = parse_double(extract_raw_value(robot_obj, "l_stat"));
    double r_max = parse_double(extract_raw_value(robot_obj, "r_max"));
    double r_min = parse_double(extract_raw_value(robot_obj, "r_min"));
    int actuator_bend_delta = parse_int(extract_raw_value(robot_obj, "actuator_bend_delta"));
    int actuator_actuation_length = parse_int(extract_raw_value(robot_obj, "actuator_actuation_length"));
    bool simplified_actuator = parse_bool(extract_raw_value(robot_obj, "simplified_actuator"));

    // Convert vectors to std::array<double,3> for initialize
    std::array<double, 3> base_pos_arr = {0.0, 0.0, 0.0};
    std::array<double, 3> base_orient_arr = {0.0, 0.0, 0.0};
    for (size_t i = 0; i < 3 && i < base_position.size(); ++i) base_pos_arr[i] = base_position[i];
    for (size_t i = 0; i < 3 && i < base_orientation.size(); ++i) base_orient_arr[i] = base_orientation[i];

    // Initialize static MSR parameters (including scale factor)
    MSR_Kinematic_Model::initialize(base_pos_arr, number_of_links, bent_link_angle_rad,
                                    l_dyn, l_stat, r_max, r_min, base_orient_arr, scale);

    // Construct robot instance (using default constructor after initialize())
    MSR_Kinematic_Model msr;

    // Parse states_input into vector<string> (accepts whitespace- or comma-separated tokens)
    std::vector<std::string> states;
    // Replace commas with spaces then split
    for (char &c : states_input) if (c == ',') c = ' ';
    std::istringstream iss(states_input);
    std::string token;
    while (iss >> token) states.push_back(token);

    // Set link states on the model (will only set up to model.links.size())
    try {
        msr.set_link_states(states);
    } catch (const std::exception &e) {
        std::cerr << "Error setting link states: " << e.what() << std::endl;
        return 1;
    }

    // Compute forward kinematics to update link positions and orientations
    auto fk = msr.forward_kinematics();

    // Write output as JSON file
    std::ofstream out(output_file);
    if (!out) {
        std::cerr << "Failed to open output file: " << output_file << std::endl;
        return 1;
    }

    out.setf(std::ios::fixed);
    out << std::setprecision(10);

    // Write JSON output in the format expected by Python test
    out << "{\n";
    out << "  \"links\": [\n";

    for (size_t link_idx = 0; link_idx < msr.links.size(); ++link_idx) {
        const auto& link = msr.links[link_idx];
        auto vertices = link.get_vertices();
        const auto& pos = link.get_position();
        const auto& orient = link.get_orientation();

        out << "    {\n";
        out << "      \"link_id\": " << link.get_link_id() << ",\n";
        out << "      \"state\": \"" << link.get_state() << "\",\n";
        out << "      \"position\": ["
            << pos[0] << ", "
            << pos[1] << ", "
            << pos[2] << "],\n";
        out << "      \"orientation\": ["
            << orient[0] << ", "
            << orient[1] << ", "
            << orient[2] << "],\n";
        out << "      \"vertices\": [\n";

        for (size_t vert_idx = 0; vert_idx < vertices.size(); ++vert_idx) {
            const auto& vertex = vertices[vert_idx];
            out << "        [" 
                << vertex[0] << ", "
                << vertex[1] << ", "
                << vertex[2] << "]";
            if (vert_idx < vertices.size() - 1) {
                out << ",";
            }
            out << "\n";
        }

        out << "      ]\n";
        out << "    }";
        
        if (link_idx < msr.links.size() - 1) {
            out << ",";
        }
        out << "\n";
    }

    out << "  ]\n";
    out << "}\n";
    out.close();

    return 0;
}