#include "msr_kinematic_model.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <tuple>
#include <string>
#include <algorithm>
#include <iomanip>
#include <cctype>
#include <vector>

// Reuse small helpers from forward_kinematics_test.cpp to read the scenario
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
    if (content[pos] == '[') {
        auto end = content.find(']', pos);
        if (end == std::string::npos) return {};
        return content.substr(pos, end - pos + 1);
    }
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
    if (body.front() == '[') body = body.substr(1);
    if (!body.empty() && body.back() == ']') body.pop_back();
    for (char &c : body) if (c == ',') c = ' ';
    std::istringstream iss(body);
    double v;
    while (iss >> v) out.push_back(v);
    return out;
}

// Map token to Actions_MSR
static bool token_to_action(const std::string &tok, Actions_MSR &out) {
    std::string t;
    t.reserve(tok.size());
    for (char c : tok) if (!isspace((unsigned char)c)) t.push_back(std::toupper((unsigned char)c));
    if (t == "B") { out = Actions_MSR::B; return true; }
    if (t == "E") { out = Actions_MSR::E; return true; }
    if (t == "C") { out = Actions_MSR::C; return true; }
    if (t == "O") { out = Actions_MSR::O; return true; }
    if (t == "MF") { out = Actions_MSR::MF; return true; }
    if (t == "MB") { out = Actions_MSR::MB; return true; }
    return false;
}

int main(int argc, char const *argv[]) {
    if (argc <= 1) {
        std::cerr << "Please provide a sequence of actions as argv[1] (e.g. \"E MF B\")." << std::endl;
        return 1;
    }

    std::string actions_input = argv[1];
    std::string scenario_file = "Scenarios/test1_collision_test.json";  // Default scenario

    // Read scenario JSON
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
    double bent_link_angle_rad = parse_double(extract_raw_value(robot_obj, "bent_link_angle_rad"));
    double l_dyn = parse_double(extract_raw_value(robot_obj, "l_dyn"));
    double l_stat = parse_double(extract_raw_value(robot_obj, "l_stat"));
    double r_max = parse_double(extract_raw_value(robot_obj, "r_max"));
    double r_min = parse_double(extract_raw_value(robot_obj, "r_min"));
    std::vector<double> base_position = parse_array_of_doubles(extract_raw_value(robot_obj, "base_position"));
    std::vector<double> base_orientation = parse_array_of_doubles(extract_raw_value(robot_obj, "base_orientation"));

    std::array<double, 3> base_pos_arr = {0.0,0.0,0.0};
    std::array<double, 3> base_orient_arr = {0.0,0.0,0.0};
    for (size_t i = 0; i < 3 && i < base_position.size(); ++i) base_pos_arr[i] = base_position[i];
    for (size_t i = 0; i < 3 && i < base_orientation.size(); ++i) base_orient_arr[i] = base_orientation[i];

    MSR_Kinematic_Model::initialize(base_pos_arr, number_of_links, bent_link_angle_rad, l_dyn, l_stat, r_max, r_min, base_orient_arr);
    MSR_Kinematic_Model msr;

    // Parse actions_input into tokens (commas or whitespace)
    for (char &c : actions_input) if (c == ',') c = ' ';
    std::istringstream iss(actions_input);
    std::string tok;
    std::vector<Actions_MSR> actions;
    while (iss >> tok) {
        Actions_MSR a;
        if (token_to_action(tok, a)) actions.push_back(a);
        else {
            std::cerr << "Unknown action token: '" << tok << "'" << std::endl;
            return 1;
        }
    }

    // Execute actions in order on the robot
    for (const auto &a : actions) {
        msr.do_action(a);
    }

    // Compute FK and output same format as forward_kinematics_test
    auto fk = msr.forward_kinematics();
    const auto &end_pos = std::get<0>(fk);
    const auto &transform = std::get<1>(fk);
    const auto &all_link_positions = std::get<2>(fk);

    std::cout.setf(std::ios::fixed);
    std::cout<<std::setprecision(6);

    // stdout: end position
    std::cout << end_pos[0] << ' ' << end_pos[1] << ' ' << end_pos[2] << '\n';

    // build 4x4 from the returned 4x4 transform matrix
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

    std::cout << r00 << ' ' << r01 << ' ' << r02 << ' ' << tx << '\n';
    std::cout << r10 << ' ' << r11 << ' ' << r12 << ' ' << ty << '\n';
    std::cout << r20 << ' ' << r21 << ' ' << r22 << ' ' << tz << '\n';
    std::cout << 0.0 << ' ' << 0.0 << ' ' << 0.0 << ' ' << 1.0 << '\n';

    for (const auto &p : all_link_positions) {
        std::cout << p[0] << ' ' << p[1] << ' ' << p[2] << '\n';
    }

    // JSON output path
    std::string out_path = "fk_output_actions.json";
    if (argc > 2) out_path = argv[2];
    std::ofstream out(out_path);
    if (!out) {
        std::cerr << "Failed to open output file: " << out_path << std::endl;
        return 1;
    }
    out.setf(std::ios::fixed);
    out<<std::setprecision(6);

    out << "{\n";
    out << "  \"end_position\": [" << end_pos[0] << ", " << end_pos[1] << ", " << end_pos[2] << "],\n";
    out << "  \"transform\": [\n";
    out << "    [" << r00 << ", " << r01 << ", " << r02 << ", " << tx << "],\n";
    out << "    [" << r10 << ", " << r11 << ", " << r12 << ", " << ty << "],\n";
    out << "    [" << r20 << ", " << r21 << ", " << r22 << ", " << tz << "],\n";
    out << "    [0.0, 0.0, 0.0, 1.0]\n";
    out << "  ],\n";
    out << "  \"positions\": [\n";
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
