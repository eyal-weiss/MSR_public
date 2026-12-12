#include "msr_kinematic_model.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <algorithm>
#include <cctype>
#include <vector>

// Helper functions for parsing JSON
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

// Convert link state string to string (no-op, but kept for compatibility)
static std::string linkstate_to_string(const std::string& state) {
    return state;
}

int main(int argc, char const *argv[]) {
    // Usage: actions_config_test <scenario_file> <actions> <output_json>
    if (argc < 4) {
        std::cerr << "Usage: " << argv[0] << " <scenario_file> <actions> <output_json>" << std::endl;
        std::cerr << "  scenario_file: path to scenario JSON" << std::endl;
        std::cerr << "  actions: space-separated action tokens (e.g., \"E MF B\")" << std::endl;
        std::cerr << "  output_json: path to output JSON file" << std::endl;
        return 1;
    }

    std::string scenario_file = argv[1];
    std::string actions_input = argv[2];
    std::string output_file = argv[3];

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

    // Parse robot parameters
    int number_of_links = parse_int(extract_raw_value(robot_obj, "number_of_links"));
    double bent_link_angle_rad = parse_double(extract_raw_value(robot_obj, "bent_link_angle_rad"));
    double l_dyn = parse_double(extract_raw_value(robot_obj, "l_dyn"));
    double l_stat = parse_double(extract_raw_value(robot_obj, "l_stat"));
    double r_max = parse_double(extract_raw_value(robot_obj, "r_max"));
    double r_min = parse_double(extract_raw_value(robot_obj, "r_min"));
    std::vector<double> base_position = parse_array_of_doubles(extract_raw_value(robot_obj, "base_position"));
    std::vector<double> base_orientation = parse_array_of_doubles(extract_raw_value(robot_obj, "base_orientation"));

    std::array<double, 3> base_pos_arr = {0.0, 0.0, 0.0};
    std::array<double, 3> base_orient_arr = {0.0, 0.0, 0.0};
    for (size_t i = 0; i < 3 && i < base_position.size(); ++i) base_pos_arr[i] = base_position[i];
    for (size_t i = 0; i < 3 && i < base_orientation.size(); ++i) base_orient_arr[i] = base_orientation[i];

    // Initialize robot
    MSR_Kinematic_Model::initialize(base_pos_arr, number_of_links, bent_link_angle_rad, l_dyn, l_stat, r_max, r_min, base_orient_arr);
    MSR_Kinematic_Model msr;

    // Parse actions input into tokens
    for (char &c : actions_input) if (c == ',') c = ' ';
    std::istringstream iss(actions_input);
    std::string tok;
    std::vector<Actions_MSR> actions;
    while (iss >> tok) {
        Actions_MSR a;
        if (token_to_action(tok, a)) {
            actions.push_back(a);
        } else {
            std::cerr << "Unknown action token: '" << tok << "'" << std::endl;
            return 1;
        }
    }

    // Execute actions in order
    for (const auto &a : actions) {
        msr.do_action(a);
    }

    // Get final configuration
    const auto &link_states = msr.get_link_states();

    // Write output JSON
    std::ofstream out(output_file);
    if (!out) {
        std::cerr << "Failed to open output file: " << output_file << std::endl;
        return 1;
    }

    // Write configuration as JSON array
    out << "{\n";
    out << "  \"configuration\": [";
    for (size_t i = 0; i < link_states.size(); ++i) {
        if (i > 0) out << ", ";
        out << "\"" << linkstate_to_string(link_states[i]) << "\"";
    }
    out << "]\n";
    out << "}\n";

    out.close();

    return 0;
}
