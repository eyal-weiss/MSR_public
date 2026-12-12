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
    std::string output_file = "fk_output.json";  // Default output file
    double scale_override = -1.0;  // -1 means use value from scenario file

    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <states> [--output <path>] [--scale <value>]" << std::endl;
        std::cerr << "Example: " << argv[0] << " \"E BR C BL\" --output out.json --scale 2.0" << std::endl;
        return 1;
    }

    states_input = argv[1];

    // Parse optional arguments
    for (int i = 2; i < argc; i++) {
        std::string arg = argv[i];
        if (arg == "--output" && i + 1 < argc) {
            output_file = argv[++i];
        } else if (arg == "--scale" && i + 1 < argc) {
            scale_override = parse_double(argv[++i]);
        } else if (arg == "--scenario" && i + 1 < argc) {
            scenario_file = argv[++i];
        }
    }

    // Optional scenario file path (use default if not provided)
    // Note: The default scenario is relative to the project root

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
    
    // Override scale if provided via command line
    if (scale_override > 0.0) {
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

    // Initialize static MSR parameters WITH scale parameter
    MSR_Kinematic_Model::initialize(base_pos_arr, number_of_links, bent_link_angle_rad,
                                    l_dyn, l_stat, r_max, r_min, base_orient_arr, scale);

    // Construct robot instance (using default constructor after initialize())
    MSR_Kinematic_Model msr;


    // Example: parse the states string into a vector of ints
    // std::vector<std::string> states;
    // // Split states_input by whitespace into vector of strings
    // std::istringstream iss(states_input);
    // std::string state;
    // while (iss >> state) {
    //     states.push_back(state);
    // }

    // Parse states_input into vector<string> (accepts whitespace- or comma-separated tokens)
    std::vector<std::string> states;
    // Replace commas with spaces then split
    for (char &c : states_input) if (c == ',') c = ' ';
    std::istringstream iss(states_input);
    std::string token;
    while (iss >> token) states.push_back(token);

    // Scale the states to match the scaled number of links
    // If we have fewer states than links, repeat the pattern
    int actual_num_links = MSR_Kinematic_Model::number_of_links;
    if (static_cast<int>(states.size()) < actual_num_links) {
        std::vector<std::string> scaled_states;
        for (int i = 0; i < actual_num_links; ++i) {
            scaled_states.push_back(states[i % states.size()]);
        }
        states = scaled_states;
    } else if (static_cast<int>(states.size()) > actual_num_links) {
        // If we have more states than links, truncate
        states.resize(actual_num_links);
    }

    // Set link states on the model
    try {
        msr.set_link_states(states);
    } catch (const std::exception &e) {
        std::cerr << "Error setting link states: " << e.what() << std::endl;
        return 1;
    }

    // Compute forward kinematics for the whole robot and print the end position,
    // then the transform matrix rows, then all link positions (one per line)
    auto fk = msr.forward_kinematics();
    const auto& end_pos = std::get<0>(fk);
    const auto& transform = std::get<1>(fk);
    const auto& all_link_positions = std::get<2>(fk);

    std::cout.setf(std::ios::fixed);
    std::cout<<std::setprecision(6);

    // Print only raw numeric data (space-separated) to stdout.
    // 1) End position: x y z
    std::cout << end_pos[0] << ' ' << end_pos[1] << ' ' << end_pos[2] << '\n';

    // 2) 4x4 homogeneous transform (3D) rows (each row on its own line)
    // The forward_kinematics now returns a proper 4x4 transform matrix
    double r00 = transform[0][0];
    double r01 = transform[0][1];
    double r02 = transform[0][2];
    double tx  = transform[0][3];
    double r10 = transform[1][0];
    double r11 = transform[1][1];
    double r12 = transform[1][2];
    double ty  = transform[1][3];
    double r20 = transform[2][0];
    double r21 = transform[2][1];
    double r22 = transform[2][2];
    double tz  = transform[2][3];

    // Row 0
    std::cout << r00 << ' ' << r01 << ' ' << r02 << ' ' << tx << '\n';
    // Row 1
    std::cout << r10 << ' ' << r11 << ' ' << r12 << ' ' << ty << '\n';
    // Row 2
    std::cout << r20 << ' ' << r21 << ' ' << r22 << ' ' << tz << '\n';
    // Row 3 (homogeneous)
    std::cout << 0.0 << ' ' << 0.0 << ' ' << 0.0 << ' ' << 1.0 << '\n';

    // 3) All link positions (one per line)
    for (const auto &p : all_link_positions) {
        std::cout << p[0] << ' ' << p[1] << ' ' << p[2] << '\n';
    }

    // Save output as JSON file using the output_file variable set from command line
    std::ofstream out(output_file);
    if (!out) {
        std::cerr << "Failed to open output file: " << output_file << std::endl;
        return 1;
    }

    out.setf(std::ios::fixed);
    out<<std::setprecision(6);

    // Reuse the r00,r01,tx,... variables computed above for writing JSON

    out << "{\n";
    // end position
    out << "  \"end_position\": [" << end_pos[0] << ", " << end_pos[1] << ", " << end_pos[2] << "],\n";
    
    // orientation (first column of rotation matrix + 0 for z-component, matching Python)
    out << "  \"orientation\": [" << r00 << ", " << r10 << ", 0.0],\n";
    
    // transform as 4x4
    out << "  \"transform\": [\n";
    out << "    [" << r00 << ", " << r01 << ", " << r02 << ", " << tx << "],\n";
    out << "    [" << r10 << ", " << r11 << ", " << r12 << ", " << ty << "],\n";
    out << "    [" << r20 << ", " << r21 << ", " << r22 << ", " << tz << "],\n";
    out << "    [0.0, 0.0, 0.0, 1.0]\n";
    out << "  ],\n";

    // all_positions array (matches Python naming)
    out << "  \"all_positions\": [\n";
    for (size_t i = 0; i < all_link_positions.size(); ++i) {
        const auto &p = all_link_positions[i];
        out << "    [" << p[0] << ", " << p[1] << ", " << p[2] << "]";
        if (i + 1 < all_link_positions.size()) out << ",\n";
        else out << "\n";
    }
    out << "  ]\n";
    out << "}\n";
    out.close();
    return 0;
}
