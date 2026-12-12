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
        std::cerr << "Usage: " << argv[0] << " <action_tokens> [output_json_path]\n";
        std::cerr << "Example: " << argv[0] << " \"E MF B MF E\" frusta_vertices_output.json\n";
        return 1;
    }

    std::string actions_input = argv[1];
    std::string scenario_file = "Scenarios/test1_collision_test.json";

    // Parse JSON scenario file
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
    std::vector<double> base_position = parse_array_of_doubles(extract_raw_value(robot_obj, "base_position"));
    std::vector<double> base_orientation = parse_array_of_doubles(extract_raw_value(robot_obj, "base_orientation"));
    double bent_link_angle_rad = parse_double(extract_raw_value(robot_obj, "bent_link_angle_rad"));
    double l_dyn = parse_double(extract_raw_value(robot_obj, "l_dyn"));
    double l_stat = parse_double(extract_raw_value(robot_obj, "l_stat"));
    double r_max = parse_double(extract_raw_value(robot_obj, "r_max"));
    double r_min = parse_double(extract_raw_value(robot_obj, "r_min"));

    // Convert to arrays
    std::array<double, 3> base_pos_arr = {0.0, 0.0, 0.0};
    std::array<double, 3> base_orient_arr = {0.0, 0.0, 0.0};
    for (size_t i = 0; i < 3 && i < base_position.size(); ++i) base_pos_arr[i] = base_position[i];
    for (size_t i = 0; i < 3 && i < base_orientation.size(); ++i) base_orient_arr[i] = base_orientation[i];

    // Initialize MSR parameters
    MSR_Kinematic_Model::initialize(base_pos_arr, number_of_links, bent_link_angle_rad,
                                    l_dyn, l_stat, r_max, r_min, base_orient_arr);

    // Create robot
    MSR_Kinematic_Model msr;

    // Parse actions input (space/comma separated)
    std::string actions_copy = actions_input;
    for (char &c : actions_copy) if (c == ',') c = ' ';
    std::istringstream iss(actions_copy);
    std::vector<std::string> action_tokens;
    std::string tok;
    while (iss >> tok) action_tokens.push_back(tok);

    // Apply each action
    for (const auto &token : action_tokens) {
        Actions_MSR action;
        if (!token_to_action(token, action)) {
            std::cerr << "Unknown action token: " << token << std::endl;
            return 1;
        }
        msr.do_action(action);
    }

    // Compute forward kinematics to update link positions and orientations
    auto fk = msr.forward_kinematics();

    // Collect all frusta vertices from all links
    std::vector<std::vector<std::array<double, 3>>> all_frusta_vertices;

    for (const auto& link : msr.links) {
        auto vertices = link.get_vertices();
        all_frusta_vertices.push_back(vertices);
    }

    // Save output as JSON file
    std::string out_path = "frusta_vertices_output.json";
    if (argc > 2) out_path = argv[2];

    std::ofstream out(out_path);
    if (!out) {
        std::cerr << "Failed to open output file: " << out_path << std::endl;
        return 1;
    }

    out.setf(std::ios::fixed);
    out << std::setprecision(6);

    // Write JSON output
    out << "{\n";
    out << "  \"frusta_vertices\": [\n";

    for (size_t link_idx = 0; link_idx < all_frusta_vertices.size(); ++link_idx) {
        const auto& link_vertices = all_frusta_vertices[link_idx];
        out << "    [\n";

        for (size_t vert_idx = 0; vert_idx < link_vertices.size(); ++vert_idx) {
            const auto& vertex = link_vertices[vert_idx];
            out << "      [" << vertex[0] << ", " << vertex[1] << ", " << vertex[2] << "]";
            if (vert_idx + 1 < link_vertices.size()) out << ",\n";
            else out << "\n";
        }

        out << "    ]";
        if (link_idx + 1 < all_frusta_vertices.size()) out << ",\n";
        else out << "\n";
    }

    out << "  ]\n";
    out << "}\n";
    out.close();

    // Also print to stdout for easy parsing
    std::cout.setf(std::ios::fixed);
    std::cout << std::setprecision(6);

    std::cout << "Total links: " << all_frusta_vertices.size() << '\n';
    for (size_t link_idx = 0; link_idx < all_frusta_vertices.size(); ++link_idx) {
        const auto& link_vertices = all_frusta_vertices[link_idx];
        std::cout << "Link " << link_idx << " vertices: " << link_vertices.size() << '\n';
        for (const auto& vertex : link_vertices) {
            std::cout << vertex[0] << ' ' << vertex[1] << ' ' << vertex[2] << '\n';
        }
    }

    return 0;
}