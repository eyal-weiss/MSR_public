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

static std::vector<std::vector<std::string>> parse_array_of_arrays(const std::string &content, const std::string &key) {
    std::vector<std::vector<std::string>> result;
    std::string pattern = "\"" + key + "\"";
    auto pos = content.find(pattern);
    if (pos == std::string::npos) return result;

    pos = content.find('[', pos);
    if (pos == std::string::npos) return result;

    size_t depth = 0;
    size_t start = pos;
    for (size_t i = pos; i < content.size(); ++i) {
        if (content[i] == '[') {
            if (depth == 1) start = i;
            depth++;
        } else if (content[i] == ']') {
            depth--;
            if (depth == 1) {
                std::string array_str = content.substr(start, i - start + 1);
                result.push_back(parse_array_of_strings(array_str));
            } else if (depth == 0) {
                break;
            }
        }
    }
    return result;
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

        // Load configuration from scenario file
        auto config = MotionPlannerConfig::fromJsonFile(scenario_file);

        // Create collision detector
        MSRCollisionDetection collision_detector(config.obstacles, config.borders, config.clearance);

        int actual_num_links = MSR_Kinematic_Model::number_of_links;

        // Parse test states and edges
        auto test_states = parse_array_of_arrays(input_content, "test_states");
        auto test_edges = parse_array_of_arrays(input_content, "test_edges");

        // Results
        bool all_tests_passed = true;
        std::vector<std::string> error_messages;
        int false_positives = 0;
        int false_negatives = 0;

        // Create a second collision detector without cache for verification
        MSRCollisionDetection verification_detector(config.obstacles, config.borders, config.clearance);

        // Reset cache stats
        collision_detector.reset_cache_stats();

        // ====================================================================
        // Test 1: State caching
        // ====================================================================
        std::cout << "Testing state caching..." << std::endl;

        for (size_t i = 0; i < test_states.size(); ++i) {
            auto state = test_states[i];

            // Scale state to match actual number of links
            if (static_cast<int>(state.size()) < actual_num_links) {
                std::vector<std::string> scaled_states;
                for (int j = 0; j < actual_num_links; ++j) {
                    scaled_states.push_back(state[j % state.size()]);
                }
                state = scaled_states;
            } else if (static_cast<int>(state.size()) > actual_num_links) {
                state.resize(actual_num_links);
            }

            MSR_Kinematic_Model robot(config);
            robot.set_link_states(state);
            robot.ensure_updated();

            // First check - should be a cache miss
            auto stats_before = collision_detector.get_cache_stats();
            bool result1 = collision_detector.is_state_in_collision(robot);
            auto stats_after_first = collision_detector.get_cache_stats();

            // Second check - should be a cache hit
            bool result2 = collision_detector.is_state_in_collision(robot);
            auto stats_after_second = collision_detector.get_cache_stats();

            // Verify results are the same (check for false positive/negative)
            if (result1 != result2) {
                all_tests_passed = false;
                std::ostringstream msg;
                msg << "State " << i << ": Cache false " << (result2 ? "positive" : "negative")
                    << " - uncached=" << result1 << ", cached=" << result2;
                error_messages.push_back(msg.str());
                if (result2 && !result1) {
                    false_positives++;
                } else {
                    false_negatives++;
                }
            }

            // Verify cache hit occurred
            if (stats_after_second.state_hits <= stats_after_first.state_hits) {
                all_tests_passed = false;
                std::ostringstream msg;
                msg << "State " << i << ": No cache hit detected on second check";
                error_messages.push_back(msg.str());
            }

            // Third check - verify against clean collision detector (no cached results)
            MSR_Kinematic_Model robot_verify(config);
            robot_verify.set_link_states(state);
            robot_verify.ensure_updated();
            bool result_no_cache = verification_detector.is_state_in_collision(robot_verify);
            
            if (result2 != result_no_cache) {
                all_tests_passed = false;
                std::ostringstream msg;
                msg << "State " << i << ": Cache false " << (result2 ? "positive" : "negative")
                    << " - actual=" << result_no_cache << ", cached=" << result2;
                error_messages.push_back(msg.str());
                if (result2 && !result_no_cache) {
                    false_positives++;
                } else {
                    false_negatives++;
                }
            }
        }

        // ====================================================================
        // Test 2: Edge caching
        // ====================================================================
        std::cout << "Testing edge caching..." << std::endl;

        // Parse edges (pairs of states)
        for (size_t i = 0; i + 1 < test_edges.size(); i += 2) {
            auto state1 = test_edges[i];
            auto state2 = test_edges[i + 1];

            // Scale states
            if (static_cast<int>(state1.size()) < actual_num_links) {
                std::vector<std::string> scaled_states;
                for (int j = 0; j < actual_num_links; ++j) {
                    scaled_states.push_back(state1[j % state1.size()]);
                }
                state1 = scaled_states;
            } else if (static_cast<int>(state1.size()) > actual_num_links) {
                state1.resize(actual_num_links);
            }

            if (static_cast<int>(state2.size()) < actual_num_links) {
                std::vector<std::string> scaled_states;
                for (int j = 0; j < actual_num_links; ++j) {
                    scaled_states.push_back(state2[j % state2.size()]);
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

            // First check - should be a cache miss
            auto stats_before = collision_detector.get_cache_stats();
            bool result1 = collision_detector.check_edge_collision(robot1, robot2);
            auto stats_after_first = collision_detector.get_cache_stats();

            // Second check - should be a cache hit
            bool result2 = collision_detector.check_edge_collision(robot1, robot2);
            auto stats_after_second = collision_detector.get_cache_stats();

            // Verify results are the same (check for false positive/negative)
            if (result1 != result2) {
                all_tests_passed = false;
                std::ostringstream msg;
                msg << "Edge " << i/2 << ": Cache false " << (result2 ? "positive" : "negative")
                    << " - uncached=" << result1 << ", cached=" << result2;
                error_messages.push_back(msg.str());
                if (result2 && !result1) {
                    false_positives++;
                } else {
                    false_negatives++;
                }
            }

            // Verify cache hit occurred (edge or state cache)
            size_t total_hits_before = stats_after_first.state_hits + stats_after_first.edge_hits;
            size_t total_hits_after = stats_after_second.state_hits + stats_after_second.edge_hits;
            if (total_hits_after <= total_hits_before) {
                all_tests_passed = false;
                std::ostringstream msg;
                msg << "Edge " << i/2 << ": No cache hit detected on second check";
                error_messages.push_back(msg.str());
            }
            
            // Third check - verify against clean collision detector (no cached results)
            MSR_Kinematic_Model robot1_verify(config), robot2_verify(config);
            robot1_verify.set_link_states(state1);
            robot2_verify.set_link_states(state2);
            robot1_verify.ensure_updated();
            robot2_verify.ensure_updated();
            bool result_no_cache = verification_detector.check_edge_collision(robot1_verify, robot2_verify);
            
            if (result2 != result_no_cache) {
                all_tests_passed = false;
                std::ostringstream msg;
                msg << "Edge " << i/2 << ": Cache false " << (result2 ? "positive" : "negative")
                    << " - actual=" << result_no_cache << ", cached=" << result2;
                error_messages.push_back(msg.str());
                if (result2 && !result_no_cache) {
                    false_positives++;
                } else {
                    false_negatives++;
                }
            }
        }

        // Get final statistics
        auto final_stats = collision_detector.get_cache_stats();

        // Write output JSON
        std::ofstream out(output_file);
        if (!out) {
            std::cerr << "Failed to open output file: " << output_file << std::endl;
            return 1;
        }

        out << std::setprecision(6) << std::fixed;
        out << "{\n";
        out << "  \"all_tests_passed\": " << (all_tests_passed ? "true" : "false") << ",\n";
        out << "  \"num_errors\": " << error_messages.size() << ",\n";
        out << "  \"false_positives\": " << false_positives << ",\n";
        out << "  \"false_negatives\": " << false_negatives << ",\n";
        out << "  \"errors\": [";
        for (size_t i = 0; i < error_messages.size(); ++i) {
            if (i > 0) out << ", ";
            out << "\"" << error_messages[i] << "\"";
        }
        out << "],\n";
        out << "  \"cache_stats\": {\n";
        out << "    \"state_hits\": " << final_stats.state_hits << ",\n";
        out << "    \"state_misses\": " << final_stats.state_misses << ",\n";
        out << "    \"edge_hits\": " << final_stats.edge_hits << ",\n";
        out << "    \"edge_misses\": " << final_stats.edge_misses << ",\n";
        out << "    \"state_cache_size\": " << final_stats.state_cache_size << ",\n";
        out << "    \"edge_cache_size\": " << final_stats.edge_cache_size << "\n";
        out << "  }\n";
        out << "}\n";
        out.close();

        std::cout << "Cache verification test completed." << std::endl;
        std::cout << "State hits: " << final_stats.state_hits
                  << ", misses: " << final_stats.state_misses << std::endl;
        std::cout << "Edge hits: " << final_stats.edge_hits
                  << ", misses: " << final_stats.edge_misses << std::endl;
        if (false_positives > 0 || false_negatives > 0) {
            std::cout << "WARNING: False positives: " << false_positives 
                      << ", False negatives: " << false_negatives << std::endl;
        }
        std::cout << "State cache size: " << final_stats.state_cache_size << std::endl;
        std::cout << "Edge cache size: " << final_stats.edge_cache_size << std::endl;

        return all_tests_passed ? 0 : 1;

    } catch (const std::exception &e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}
