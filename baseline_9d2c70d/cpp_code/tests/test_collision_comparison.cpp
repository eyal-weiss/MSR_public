#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <chrono>
#include "msr_kinematic_model.hpp"
#include "collision_detection.hpp"
#include "motion_planner.hpp"

void print_separator() {
    std::cout << std::string(80, '=') << std::endl;
}

// Structure to hold test results
struct TestResult {
    int index;
    std::vector<std::string> configuration;
    bool collision;
    std::array<double, 3> end_position;
};

void test_configuration(MSR_Kinematic_Model& robot, MSRCollisionDetection<MSR_Kinematic_Model>* collision_detector,
                       const std::vector<std::string>& config_states, int test_num,
                       std::vector<TestResult>& results, bool verbose = false) {

    // Set the configuration
    robot.set_link_states(config_states);

    // Run forward kinematics
    auto [end_pos, transform, all_positions] = robot.forward_kinematics();

    // Check collision
    bool is_collision = collision_detector->is_state_in_collision(robot);

    // Store result
    results.push_back({test_num - 1, config_states, is_collision, end_pos});

    // Print test info only if verbose
    if (verbose) {
        std::cout << "\nTest " << test_num << ": ";
        for (size_t i = 0; i < std::min(size_t(5), config_states.size()); ++i) {
            std::cout << config_states[i];
            if (i < 4 && i < config_states.size() - 1) std::cout << ", ";
        }
        std::cout << "... (first 5 links)" << std::endl;
        std::cout << "  Collision detected (C++): " << (is_collision ? "true" : "false") << std::endl;
        std::cout << std::fixed << std::setprecision(2);
        std::cout << "  End effector position: (" << end_pos[0] << ", " << end_pos[1] << ", " << end_pos[2] << ")" << std::endl;

        // Check individual links if collision detected
        if (is_collision) {
            std::cout << "  Checking individual links:" << std::endl;
            for (size_t link_idx = 0; link_idx < robot.links.size(); ++link_idx) {
                const auto& link = robot.links[link_idx];
                auto vertices = link.get_vertices();

                // Calculate centroid
                double cx = 0.0, cy = 0.0;
                for (const auto& v : vertices) {
                    cx += v[0];
                    cy += v[1];
                }
                cx /= vertices.size();
                cy /= vertices.size();

                // Print link info
                const auto& pos = link.get_position();
                const auto& orient = link.get_orientation();
                std::cout << "    Link " << link_idx << ": " << link.get_state() << std::endl;
                std::cout << "      Centroid: (" << cx << ", " << cy << ")" << std::endl;
                std::cout << "      Position: (" << pos[0] << ", " << pos[1] << ")" << std::endl;
                std::cout << std::fixed << std::setprecision(3);
                std::cout << "      Orientation: (" << orient[0] << ", " << orient[1] << ")" << std::endl;
                std::cout << std::fixed << std::setprecision(2);

                // Only show first few links to avoid spam
                if (link_idx >= 3) {
                    std::cout << "    ... (showing only first 3 links)" << std::endl;
                    break;
                }
            }
        }
    }
}

// Parse a simple JSON array of strings (for configuration states)
std::vector<std::string> parse_config_array(const std::string& json_str) {
    std::vector<std::string> result;
    std::string trimmed = json_str;

    // Remove leading/trailing whitespace and brackets
    size_t start = trimmed.find('[');
    size_t end = trimmed.rfind(']');
    if (start == std::string::npos || end == std::string::npos) {
        return result;
    }

    trimmed = trimmed.substr(start + 1, end - start - 1);

    // Parse quoted strings
    size_t pos = 0;
    while (pos < trimmed.size()) {
        // Skip whitespace
        while (pos < trimmed.size() && std::isspace(trimmed[pos])) pos++;
        if (pos >= trimmed.size()) break;

        // Find opening quote
        if (trimmed[pos] == '"') {
            pos++;
            size_t end_quote = trimmed.find('"', pos);
            if (end_quote != std::string::npos) {
                result.push_back(trimmed.substr(pos, end_quote - pos));
                pos = end_quote + 1;
            }
        }

        // Skip comma
        while (pos < trimmed.size() && (trimmed[pos] == ',' || std::isspace(trimmed[pos]))) pos++;
    }

    return result;
}

// Load configurations from JSON file
std::vector<std::vector<std::string>> load_configurations_from_file(const std::string& config_file) {
    std::vector<std::vector<std::string>> configurations;

    std::ifstream file(config_file);
    if (!file.is_open()) {
        std::cerr << "Error: Could not open configuration file: " << config_file << std::endl;
        return configurations;
    }

    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();
    file.close();

    // Find the "configurations" array
    size_t config_start = content.find("\"configurations\"");
    if (config_start == std::string::npos) {
        std::cerr << "Error: Could not find 'configurations' in JSON" << std::endl;
        return configurations;
    }

    // Find the start of the array
    size_t array_start = content.find('[', config_start);
    if (array_start == std::string::npos) {
        std::cerr << "Error: Could not find configurations array" << std::endl;
        return configurations;
    }

    // Parse each configuration (each is an array)
    size_t pos = array_start + 1;
    int bracket_depth = 0;
    std::string current_config;

    while (pos < content.size()) {
        char c = content[pos];

        if (c == '[') {
            bracket_depth++;
            current_config += c;
        } else if (c == ']') {
            if (bracket_depth > 0) {
                current_config += c;
                bracket_depth--;
                if (bracket_depth == 0) {
                    // Parse this configuration
                    auto config = parse_config_array(current_config);
                    if (!config.empty()) {
                        configurations.push_back(config);
                    }
                    current_config.clear();
                }
            } else {
                // End of configurations array
                break;
            }
        } else if (bracket_depth > 0) {
            current_config += c;
        }

        pos++;
    }

    return configurations;
}

int main(int argc, char** argv) {
    std::string scenario_file_path = "Scenarios/test1_collision_test.json";
    std::string config_file_path = "";
    std::string output_file_path = "tests/cpp_collision_results.txt";
    bool verbose = false;

    if (argc > 1) {
        scenario_file_path = argv[1];
    }
    if (argc > 2) {
        config_file_path = argv[2];
    }
    if (argc > 3) {
        output_file_path = argv[3];
    }
    if (argc > 4) {
        std::string verbose_arg = argv[4];
        verbose = (verbose_arg == "true" || verbose_arg == "1" || verbose_arg == "verbose");
    }

    // Load scenario file for robot and environment setup
    std::ifstream scenario_file(scenario_file_path);
    if (!scenario_file.is_open()) {
        std::cerr << "Error: Could not open scenario file: " << scenario_file_path << std::endl;
        return 1;
    }

    std::stringstream buffer;
    buffer << scenario_file.rdbuf();
    std::string json_str = buffer.str();
    scenario_file.close();

    // Parse config using MotionPlannerConfig
    auto config = MotionPlannerConfig::fromJsonString(json_str);

    // Create collision detector
    MSRCollisionDetection<MSR_Kinematic_Model> collision_detector(config.obstacles, config.borders, config.clearance);

    int num_links = MSR_Kinematic_Model::number_of_links;

    // Create robot
    auto robot = MSR_Kinematic_Model(config);

    // Prepare results vector
    std::vector<TestResult> results;

    // Load test configurations
    std::vector<std::vector<std::string>> test_configs;

    if (!config_file_path.empty()) {
        // Load configurations from external file
        test_configs = load_configurations_from_file(config_file_path);

        if (test_configs.empty()) {
            std::cerr << "Error: No configurations loaded from file: " << config_file_path << std::endl;
            return 1;
        }

        std::cout << "Testing collision detection on " << test_configs.size() << " configurations from file:" << std::endl;
        std::cout << "Configuration file: " << config_file_path << std::endl;
        print_separator();

    } else {
        // Use default test configurations
        std::cout << "Testing collision detection on sample configurations:" << std::endl;
        print_separator();

        // Test 1: All contracted
        test_configs.push_back(std::vector<std::string>(num_links, "C"));

        // Test 2: All extended
        test_configs.push_back(std::vector<std::string>(num_links, "E"));

        // Test 3: Few bent left
        std::vector<std::string> config3;
        config3.push_back("BL");
        config3.push_back("BL");
        config3.push_back("BL");
        for (int i = 3; i < num_links; ++i) {
            config3.push_back("C");
        }
        test_configs.push_back(config3);

        // Test 4: Mixed
        std::vector<std::string> config4;
        config4.push_back("E");
        config4.push_back("BR");
        config4.push_back("E");
        config4.push_back("BL");
        for (int i = 4; i < num_links; ++i) {
            config4.push_back("C");
        }
        test_configs.push_back(config4);
    }

    // Run tests with timing
    auto start_time = std::chrono::high_resolution_clock::now();

    for (size_t i = 0; i < test_configs.size(); ++i) {
        test_configuration(robot, &collision_detector, test_configs[i], i + 1, results, verbose);

        // Print progress every 100 tests (if not verbose)
        if (!verbose && (i + 1) % 100 == 0) {
            std::cout << "Progress: " << (i + 1) << " / " << test_configs.size() << " tests completed" << std::endl;
        }
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

    // Write JSON output to file
    std::ofstream output_file(output_file_path);
    if (!output_file.is_open()) {
        std::cerr << "Error: Could not open output file: " << output_file_path << std::endl;
        return 1;
    }

    output_file.setf(std::ios::fixed);
    output_file << std::setprecision(6);

    output_file << "[\n";
    for (size_t i = 0; i < results.size(); ++i) {
        const auto& result = results[i];
        output_file << "  {\n";
        output_file << "    \"index\": " << result.index << ",\n";
        output_file << "    \"configuration\": [";
        for (size_t j = 0; j < result.configuration.size(); ++j) {
            output_file << "\"" << result.configuration[j] << "\"";
            if (j < result.configuration.size() - 1) output_file << ", ";
        }
        output_file << "],\n";
        output_file << "    \"collision\": " << (result.collision ? "true" : "false") << ",\n";
        output_file << "    \"end_position\": [" << result.end_position[0] << ", "
                    << result.end_position[1] << ", " << result.end_position[2] << "]\n";
        output_file << "  }";
        if (i < results.size() - 1) output_file << ",";
        output_file << "\n";
    }
    output_file << "]\n";
    output_file.close();

    // Print to console (with timing info)
    std::cout << std::endl;
    print_separator();
    std::cout << "Test complete." << std::endl;
    std::cout << "Total configurations tested: " << test_configs.size() << std::endl;
    std::cout << "Total time: " << duration.count() << " ms" << std::endl;
    std::cout << "Average time per configuration: " << std::fixed << std::setprecision(3)
              << (duration.count() / (double)test_configs.size()) << " ms" << std::endl;
    std::cout << "Results written to: " << output_file_path << std::endl;

    return 0;
}
