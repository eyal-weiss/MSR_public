#include "building_blocks.hpp"
#include "astar_planner.hpp"
#include "msr_abstracted_collision_detection.hpp"
#include "obstacle_aware_distance.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <iostream>
#include <limits>
#include <chrono>

// ========================================
// BuildingBlocks Implementation
// ========================================

// Specialized debug function for MSR that prints action names
// template<>
// void AstarAgent<MSR_Kinematic_Model, Actions_MSR>::debugPrintQueue(int expansion_num, int max_expansions) const {
//     if (expansion_num > max_expansions) return;

//     std::cout << "\n=== DEBUG: Node Expansion #" << expansion_num << " ===" << std::endl;
//     std::cout << "Priority Queue Size: " << openList_.size() << std::endl;

//     auto temp_queue = openList_;
//     int count = 0;

//     std::cout << "Queue Contents (ordered by f-value):" << std::endl;
//     while (!temp_queue.empty() && count < 10) {
//         const auto& entry = temp_queue.top();

//         // Get the action that created this node - use MSR-specific converter
//         std::string action_str = entry.node->parent ? actionMSRToString(entry.node->action) : "START";

//         std::cout << "  [" << count << "] f=" << entry.f_value
//                  << ", g=" << entry.cumulative_cost
//                  << ", h=" << (entry.f_value - entry.cumulative_cost)
//                  << ", action=" << action_str << std::endl;

//         temp_queue.pop();
//         count++;
//     }

//     if (openList_.size() > 10) {
//         std::cout << "  ... (" << (openList_.size() - 10) << " more entries)" << std::endl;
//     }
//     std::cout << "========================================\n" << std::endl;
// }

BuildingBlocks::BuildingBlocks(
    const LinkPose& goal,
    double goal_tolerance_radius,
    double goal_orientation_tolerance_angle,
    double move_cost_val,
    double relative_move_actuator_cost_val)
    : move_cost(move_cost_val),
      relative_move_actuator_cost(relative_move_actuator_cost_val) {

    // Initialize base class goal parameters
    goal_pose = goal;
    this->goal_tolerance_radius = goal_tolerance_radius;
    this->goal_orientation_tolerance_angle = goal_orientation_tolerance_angle;

    // Store local copies for backward compatibility (not used in calculations)
    length_of_extension = 2*MSR_Kinematic_Model::ldyn;
    bend_angle = MSR_Kinematic_Model::bent_link_angle;
}

double BuildingBlocks::cost(
    const CompactState_MSR& state,
    const CompactState_MSR& prev_state,
    Actions_MSR action) const {

    // Apply relative_move_actuator_cost multiplier for actuator actions (MF, MB, O)
    if (action == Actions_MSR::MF || action == Actions_MSR::MB || action == Actions_MSR::O) {
        return move_cost * relative_move_actuator_cost;
    }

    // Other actions (B, E, C) use the base move_cost
    return move_cost;
}

double BuildingBlocks::heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const {
    // If partial abstraction heuristic is initialized, use it
    if (partial_abstraction_initialized_) {
        return partial_abstraction_heuristic(node);
    }

    // Otherwise, use the standard Euclidean heuristic
    return euclidean_heuristic(node);
}

double BuildingBlocks::euclidean_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const {
    // Use cached tip if available (FK cache modes 1-3)
    if (node.state.has_cached_tip) {
        return euclidean_heuristic_from_pose(
            node.state.cached_tip_position,
            node.state.cached_tip_orientation);
    }

    // Reconstruct robot from compact state
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);
    LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);

    double euclidean_dist = MSR_Utils::calc_dist(current_pose.position, goal_pose.position);
    double angular_dist = MSR_Utils::calc_angular_dist(current_pose.orientation, goal_pose.orientation);

    // Estimate minimum number of extensions needed (with one decimal point precision)
    double min_extensions = std::round(euclidean_dist * MSR_Kinematic_Model::inv_length_of_extension * 10.0) / 10.0;

    // If angular_dist is 0 (due to zero norm), only use distance
    double min_num_bends = 0.0;
    if (angular_dist > 0.0) {
        // Estimate minimum number of bends needed (with one decimal point precision)
        min_num_bends = std::round(std::abs(angular_dist) * MSR_Kinematic_Model::inv_bend_angle * 10.0) / 10.0;
    }

    return (min_num_bends + min_extensions)*2;
}

double BuildingBlocks::angular_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const {
    // Reconstruct robot from compact state
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);
    LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);

    double angular_dist = MSR_Utils::calc_angular_dist(current_pose.orientation, goal_pose.orientation);

    // Estimate minimum number of bends needed
    double min_num_bends = std::abs(angular_dist) * MSR_Kinematic_Model::inv_bend_angle;

    // Return as integer cost (multiply by 2 to match Python implementation)
    return min_num_bends*2;
}

double BuildingBlocks::distance_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const {
    // Reconstruct robot from compact state
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);
    LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);

    double euclidean_dist = MSR_Utils::calc_dist(current_pose.position, goal_pose.position);

    // Estimate minimum number of extensions needed
    double min_extensions = std::abs(euclidean_dist) * MSR_Kinematic_Model::inv_length_of_extension;

    // Return as integer cost (multiply by 2 to match Python implementation)
    return (min_extensions * 2);
}

double BuildingBlocks::no_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const {
    return 0.0;
}

double BuildingBlocks::contraction_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const {
    // Reconstruct robot from compact state
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);

    int non_contracted_count = 0;

    // Count non-contracted links
    for (const auto& link : robot.links) {
        // A link is contracted when it's in the C state
        if (link.state != LinkStateEnum::C) {
            non_contracted_count++;
        }
    }

    double result = non_contracted_count * 2.0;

    // If the current link isn't contracted, add 1
    int current_link_idx = robot.actuator.current_link;
    if (current_link_idx >= 0 && current_link_idx < static_cast<int>(robot.links.size())) {
        const auto& current_link = robot.links[current_link_idx];
        if (current_link.state != LinkStateEnum::C) {
            result += 1.0;
        }
    }

    return result;
}

double BuildingBlocks::euclidean_heuristic_from_robot(const MSR_Kinematic_Model& robot) const {
    LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);

    double euclidean_dist = MSR_Utils::calc_dist(current_pose.position, goal_pose.position);
    double angular_dist = MSR_Utils::calc_angular_dist(current_pose.orientation, goal_pose.orientation);

    // Estimate minimum number of extensions needed (with one decimal point precision)
    double min_extensions = std::round(euclidean_dist * MSR_Kinematic_Model::inv_length_of_extension * 10.0) / 10.0;

    // If angular_dist is 0 (due to zero norm), only use distance
    double min_num_bends = 0.0;
    if (angular_dist > 0.0) {
        // Estimate minimum number of bends needed (with one decimal point precision)
        min_num_bends = std::round(std::abs(angular_dist) * MSR_Kinematic_Model::inv_bend_angle * 10.0) / 10.0;
    }

    return (min_num_bends + min_extensions) * 2;
}

double BuildingBlocks::euclidean_heuristic_from_pose(
    const std::array<double, 3>& end_position,
    const std::array<double, 3>& end_orientation) const {

    double euclidean_dist = MSR_Utils::calc_dist(end_position, goal_pose.position);
    double angular_dist = MSR_Utils::calc_angular_dist(end_orientation, goal_pose.orientation);

    // Estimate minimum number of extensions needed (with one decimal point precision)
    double min_extensions = std::round(euclidean_dist * MSR_Kinematic_Model::inv_length_of_extension * 10.0) / 10.0;

    // If angular_dist is 0 (due to zero norm), only use distance
    double min_num_bends = 0.0;
    if (angular_dist > 0.0) {
        // Estimate minimum number of bends needed (with one decimal point precision)
        min_num_bends = std::round(std::abs(angular_dist) * MSR_Kinematic_Model::inv_bend_angle * 10.0) / 10.0;
    }

    return (min_num_bends + min_extensions) * 2;
}

void BuildingBlocks::calculate_incremental_end_effector(
    const std::array<double, 3>& current_end_pos,
    double current_end_angle,
    const std::array<double, 3>& link_pos,
    double link_angle,
    LinkStateEnum old_state,
    LinkStateEnum new_state,
    std::array<double, 3>& new_end_pos,
    double& new_end_angle) const {

    // Calculate the displacement and angle change caused by the old state
    double old_length = 0.0;
    double old_angle_change = 0.0;
    switch (old_state) {
        case LinkStateEnum::E:
            old_length = MSR_Kinematic_Model::ldyn + MSR_Kinematic_Model::lstat;
            break;
        case LinkStateEnum::BL:
            old_length = MSR_Kinematic_Model::lstat;
            old_angle_change = MSR_Kinematic_Model::bent_link_angle;
            break;
        case LinkStateEnum::BR:
            old_length = MSR_Kinematic_Model::lstat;
            old_angle_change = -MSR_Kinematic_Model::bent_link_angle;
            break;
        case LinkStateEnum::C:
        default:
            old_length = MSR_Kinematic_Model::lstat - MSR_Kinematic_Model::ldyn;
            break;
    }

    // Calculate the displacement and angle change caused by the new state
    double new_length = 0.0;
    double new_angle_change = 0.0;
    switch (new_state) {
        case LinkStateEnum::E:
            new_length = MSR_Kinematic_Model::ldyn + MSR_Kinematic_Model::lstat;
            break;
        case LinkStateEnum::BL:
            new_length = MSR_Kinematic_Model::lstat;
            new_angle_change = MSR_Kinematic_Model::bent_link_angle;
            break;
        case LinkStateEnum::BR:
            new_length = MSR_Kinematic_Model::lstat;
            new_angle_change = -MSR_Kinematic_Model::bent_link_angle;
            break;
        case LinkStateEnum::C:
        default:
            new_length = MSR_Kinematic_Model::lstat - MSR_Kinematic_Model::ldyn;
            break;
    }

    // The key insight:
    // - The links after the modified link are unchanged relative to the link's end
    // - We need to:
    //   1. Calculate where the old link ended: link_pos + old_length * [cos(link_angle), sin(link_angle)]
    //   2. Calculate the relative position of end effector from old link end
    //   3. Apply rotation for angle difference
    //   4. Calculate new link end position: link_pos + new_length * [cos(link_angle), sin(link_angle)]
    //   5. Transform relative end position to new absolute position

    // Old link end position (after old link, before rotation for subsequent links)
    double old_link_end_x = link_pos[0] + old_length * std::cos(link_angle);
    double old_link_end_y = link_pos[1] + old_length * std::sin(link_angle);

    // The angle after the old link
    double angle_after_old_link = link_angle + old_angle_change;

    // The end effector position relative to the old link end, in the old link's local frame
    double rel_x = current_end_pos[0] - old_link_end_x;
    double rel_y = current_end_pos[1] - old_link_end_y;

    // Rotate to local frame of old link end (rotate by -angle_after_old_link)
    double cos_neg_old = std::cos(-angle_after_old_link);
    double sin_neg_old = std::sin(-angle_after_old_link);
    double local_x = rel_x * cos_neg_old - rel_y * sin_neg_old;
    double local_y = rel_x * sin_neg_old + rel_y * cos_neg_old;

    // New link end position
    double new_link_end_x = link_pos[0] + new_length * std::cos(link_angle);
    double new_link_end_y = link_pos[1] + new_length * std::sin(link_angle);

    // The angle after the new link
    double angle_after_new_link = link_angle + new_angle_change;

    // Rotate local position to world frame using new angle
    double cos_new = std::cos(angle_after_new_link);
    double sin_new = std::sin(angle_after_new_link);
    double world_x = local_x * cos_new - local_y * sin_new;
    double world_y = local_x * sin_new + local_y * cos_new;

    // New end position
    new_end_pos[0] = new_link_end_x + world_x;
    new_end_pos[1] = new_link_end_y + world_y;
    new_end_pos[2] = current_end_pos[2];  // Z unchanged

    // New end angle = current_end_angle + (new_angle_change - old_angle_change)
    new_end_angle = current_end_angle + (new_angle_change - old_angle_change);
}

void BuildingBlocks::initialize_obstacle_aware_distance(
    const ObstacleList& obstacles,
    const std::array<double, 4>& borders,
    double clearance,
    double robot_radius) {

    obstacle_aware_distance_ = std::make_unique<ObstacleAwareDistance>(
        obstacles, borders, clearance, robot_radius,
        goal_pose.position[0], goal_pose.position[1]);
    obstacle_aware_initialized_ = true;
}

double BuildingBlocks::obstacle_aware_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const {
    std::array<double, 3> tip_pos;
    std::array<double, 3> tip_orient;

    if (node.state.has_cached_tip) {
        tip_pos = node.state.cached_tip_position;
        tip_orient = node.state.cached_tip_orientation;
    } else {
        MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);
        LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);
        tip_pos = current_pose.position;
        tip_orient = current_pose.orientation;
    }

    double dist;
    if (obstacle_aware_initialized_) {
        dist = obstacle_aware_distance_->distance_to_goal(tip_pos[0], tip_pos[1]);
    } else {
        dist = MSR_Utils::calc_dist(tip_pos, goal_pose.position);
    }

    double angular_dist = MSR_Utils::calc_angular_dist(tip_orient, goal_pose.orientation);

    // Estimate minimum number of extensions needed (with one decimal point precision)
    double min_extensions = std::round(dist * MSR_Kinematic_Model::inv_length_of_extension * 10.0) / 10.0;

    // If angular_dist is 0 (due to zero norm), only use distance
    double min_num_bends = 0.0;
    if (angular_dist > 0.0) {
        min_num_bends = std::round(std::abs(angular_dist) * MSR_Kinematic_Model::inv_bend_angle * 10.0) / 10.0;
    }

    return (min_num_bends + min_extensions) * 2;
}

double BuildingBlocks::euclidean_global_heuristic(const Node<CompactState_MSR, Actions_MSR>& node, int lookahead) const {
    // If lookahead is 0, just use regular euclidean heuristic (no lookahead computation)
    if (lookahead == 0) {
        return euclidean_heuristic(node);
    }

    // Reconstruct robot from compact state and compute full FK once
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);

    // Compute forward kinematics once to get all link poses and end effector
    auto [end_pos, transform, all_positions] = robot.forward_kinematics();

    // Extract end effector orientation from transform matrix (multiply [1,0,0] by rotation)
    double end_angle = std::atan2(transform[1][0], transform[0][0]);
    std::array<double, 3> end_orientation = {std::cos(end_angle), std::sin(end_angle), 0.0};

    // Start with current euclidean heuristic
    double min_heuristic = euclidean_heuristic_from_pose(end_pos, end_orientation);

    // Get current actuator position and bounds
    int current_link = robot.actuator.current_link;
    int num_links = static_cast<int>(robot.links.size());

    // Explore all positions within lookahead range (forward and backward)
    // For each position, consider: Extend, Bend, Orient+Bend
    for (int offset = -lookahead; offset <= lookahead; ++offset) {
        int target_link = current_link + offset;

        // Skip if out of bounds
        if (target_link < 0 || target_link >= num_links) {
            continue;
        }

        // Calculate cost to move actuator to target position
        int move_cost_to_target = std::abs(offset);

        // Skip if the link at target is not contracted (we can only act on contracted links)
        if (robot.links[target_link].state != LinkStateEnum::C) {
            continue;
        }

        // Get the pose at the target link from pre-computed forward kinematics
        const auto& link_pos = robot.links[target_link].pose.position;
        double link_angle = std::atan2(robot.links[target_link].pose.orientation[1],
                                        robot.links[target_link].pose.orientation[0]);

        // Old state is always C (contracted) since we checked above
        LinkStateEnum old_state = LinkStateEnum::C;

        // Try Extend action
        {
            std::array<double, 3> new_end_pos;
            double new_end_angle;
            calculate_incremental_end_effector(
                end_pos, end_angle,
                link_pos, link_angle,
                old_state, LinkStateEnum::E,
                new_end_pos, new_end_angle);

            std::array<double, 3> new_orientation = {std::cos(new_end_angle), std::sin(new_end_angle), 0.0};

            // Check collision if enabled - only check cache
            bool skip = false;
            if (heuristic_collision_check_enabled_ && collision_detector) {
                // Build the new link states string for cache lookup
                std::vector<std::string> new_states;
                new_states.reserve(robot.links.size());
                for (size_t i = 0; i < robot.links.size(); ++i) {
                    if (static_cast<int>(i) == target_link) {
                        new_states.push_back("E");
                    } else {
                        new_states.push_back(robot.links[i].get_state());
                    }
                }
                auto cached_result = collision_detector->check_cache(new_states, new_states);
                skip = cached_result.has_value() && cached_result.value();
            }

            if (!skip) {
                double total_cost = move_cost_to_target + 1.0 + euclidean_heuristic_from_pose(new_end_pos, new_orientation);
                min_heuristic = std::min(min_heuristic, total_cost);
            }
        }

        // Try Bend action (in current orientation)
        {
            LinkStateEnum new_state = robot.actuator.is_oriented_right ? LinkStateEnum::BR : LinkStateEnum::BL;
            const char* new_state_str = robot.actuator.is_oriented_right ? "BR" : "BL";

            std::array<double, 3> new_end_pos;
            double new_end_angle;
            calculate_incremental_end_effector(
                end_pos, end_angle,
                link_pos, link_angle,
                old_state, new_state,
                new_end_pos, new_end_angle);

            std::array<double, 3> new_orientation = {std::cos(new_end_angle), std::sin(new_end_angle), 0.0};

            // Check collision if enabled - only check cache
            bool skip = false;
            if (heuristic_collision_check_enabled_ && collision_detector) {
                std::vector<std::string> new_states;
                new_states.reserve(robot.links.size());
                for (size_t i = 0; i < robot.links.size(); ++i) {
                    if (static_cast<int>(i) == target_link) {
                        new_states.push_back(new_state_str);
                    } else {
                        new_states.push_back(robot.links[i].get_state());
                    }
                }
                auto cached_result = collision_detector->check_cache(new_states, new_states);
                skip = cached_result.has_value() && cached_result.value();
            }

            if (!skip) {
                double total_cost = move_cost_to_target + 1.0 + euclidean_heuristic_from_pose(new_end_pos, new_orientation);
                min_heuristic = std::min(min_heuristic, total_cost);
            }
        }

        // Try Orient + Bend action (bend in opposite orientation)
        {
            // After orient, actuator orientation is flipped
            LinkStateEnum new_state = robot.actuator.is_oriented_right ? LinkStateEnum::BL : LinkStateEnum::BR;
            const char* new_state_str = robot.actuator.is_oriented_right ? "BL" : "BR";

            std::array<double, 3> new_end_pos;
            double new_end_angle;
            calculate_incremental_end_effector(
                end_pos, end_angle,
                link_pos, link_angle,
                old_state, new_state,
                new_end_pos, new_end_angle);

            std::array<double, 3> new_orientation = {std::cos(new_end_angle), std::sin(new_end_angle), 0.0};

            // Check collision if enabled - only check cache
            bool skip = false;
            if (heuristic_collision_check_enabled_ && collision_detector) {
                std::vector<std::string> new_states;
                new_states.reserve(robot.links.size());
                for (size_t i = 0; i < robot.links.size(); ++i) {
                    if (static_cast<int>(i) == target_link) {
                        new_states.push_back(new_state_str);
                    } else {
                        new_states.push_back(robot.links[i].get_state());
                    }
                }
                auto cached_result = collision_detector->check_cache(new_states, new_states);
                skip = cached_result.has_value() && cached_result.value();
            }

            if (!skip) {
                // Cost = move to target + orient (1) + bend (1) + heuristic from new state
                double total_cost = move_cost_to_target + 2.0 + euclidean_heuristic_from_pose(new_end_pos, new_orientation);
                min_heuristic = std::min(min_heuristic, total_cost);
            }
        }
    }

    return min_heuristic;
}

// Euclidean Global heuristic cache and collision check methods
ValueCache<CompactState_MSR, double, CompactState_MSR::Hash>::CacheStats
BuildingBlocks::get_euclidean_global_cache_stats() const {
    return euclidean_global_cache_.get_stats();
}

void BuildingBlocks::clear_euclidean_global_cache() {
    euclidean_global_cache_.clear();
}

void BuildingBlocks::set_heuristic_collision_check_enabled(bool enabled) {
    heuristic_collision_check_enabled_ = enabled;
}

bool BuildingBlocks::is_heuristic_collision_check_enabled() const {
    return heuristic_collision_check_enabled_;
}

bool BuildingBlocks::is_state_in_collision(MSR_Kinematic_Model& robot) const {
    // If no collision detector is set, assume no collision (optimistic)
    if (!collision_detector) {
        return false;
    }

    // Only check the collision cache - don't perform actual collision detection
    // This is an optimization: we only skip states that are KNOWN to be in collision
    // States with unknown collision status are considered potentially valid
    auto seq = robot.get_link_states_cache_strings();
    auto cached_result = collision_detector->check_cache(seq, seq);

    // If cached and known to be in collision, return true
    // If not cached or cached as collision-free, return false (optimistic)
    return cached_result.has_value() && cached_result.value();
}

std::vector<std::function<double(const Node<CompactState_MSR, Actions_MSR>&)>>
BuildingBlocks::get_mhastar_heuristics(bool use_partial_abstraction) {
    std::vector<std::function<double(const Node<CompactState_MSR, Actions_MSR>&)>> heuristics;

    // Add heuristics in the same order as Python: no_heuristic, distance_heuristic, angular_heuristic, contraction_heuristic
    // heuristics.push_back([this](const Node<CompactState_MSR, Actions_MSR>& node) {
    //     return this->no_heuristic(node);
    // });

    heuristics.push_back([this](const Node<CompactState_MSR, Actions_MSR>& node) {
        return this->distance_heuristic(node);
    });

    heuristics.push_back([this](const Node<CompactState_MSR, Actions_MSR>& node) {
        return this->angular_heuristic(node);
    });

    //heuristics.push_back([this](const Node<CompactState_MSR, Actions_MSR>& node) {
    //    return this->contraction_heuristic(node);
    //});

    // Add partial abstraction heuristic if requested and initialized
    if (use_partial_abstraction && partial_abstraction_initialized_) {
        heuristics.push_back([this](const Node<CompactState_MSR, Actions_MSR>& node) {
            return this->partial_abstraction_heuristic(node);
        });
    }

    return heuristics;
}

std::vector<std::tuple<Actions_MSR, CompactState_MSR, double>>
BuildingBlocks::successors(const Node<CompactState_MSR, Actions_MSR>& node) const {
    std::vector<std::tuple<Actions_MSR, CompactState_MSR, double>> result;

    // Reconstruct robot from compact state
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);

    // Get valid actions from the robot state
    std::vector<Actions_MSR> actions = robot.get_valid_actions();

    // Filter actions based on previous action
    const Actions_MSR* last_action = node.parent ? &node.action : nullptr;
    actions = filter_actions(actions, last_action);

    // Enforce min_actuator_link restriction (progressive actuator range)
    if (min_actuator_link_ > 0 && robot.actuator.current_link <= min_actuator_link_) {
        actions.erase(
            std::remove(actions.begin(), actions.end(), Actions_MSR::MB),
            actions.end()
        );
    }

    // Sort actions by their enum values to ensure consistent ordering
    std::sort(actions.begin(), actions.end(), [](Actions_MSR a, Actions_MSR b) {
        return static_cast<int>(a) < static_cast<int>(b);
    });

    // For FK cache modes, pre-compute parent tip data
    std::array<double, 3> parent_tip_pos = {0, 0, 0};
    std::array<double, 3> parent_tip_orient = {0, 0, 0};
    double parent_tip_angle = 0.0;
    bool parent_tip_valid = false;

    if (fk_cache_mode_ > 0) {
        // Check if parent already has cached tip
        if (node.state.has_cached_tip) {
            parent_tip_pos = node.state.cached_tip_position;
            parent_tip_orient = node.state.cached_tip_orientation;
            parent_tip_valid = true;
        } else {
            // Compute FK for parent once
            LinkPose parent_pose = get_link_pose(robot, goal_pose.link_id);
            parent_tip_pos = parent_pose.position;
            parent_tip_orient = parent_pose.orientation;
            parent_tip_valid = true;
            // Cache in parent state for future use
            node.state.cached_tip_position = parent_tip_pos;
            node.state.cached_tip_orientation = parent_tip_orient;
            node.state.has_cached_tip = true;
        }
        // Compute parent tip angle for incremental mode
        if (fk_cache_mode_ == 2) {
            parent_tip_angle = std::atan2(parent_tip_orient[1], parent_tip_orient[0]);
        }
    }

    for (Actions_MSR action : actions) {
        // Create a copy of the robot
        MSR_Kinematic_Model new_robot = robot;

        // Try to apply the action
        if (new_robot.do_action(action)) {
            // Convert to compact state
            CompactState_MSR new_compact = new_robot.toCompactState();

            // Populate FK cache based on mode
            if (fk_cache_mode_ == 1 && parent_tip_valid) {
                // Mode 1: Full FK on the child robot to get tip
                LinkPose child_pose = get_link_pose(new_robot, goal_pose.link_id);
                new_compact.cached_tip_position = child_pose.position;
                new_compact.cached_tip_orientation = child_pose.orientation;
                new_compact.has_cached_tip = true;
            } else if (fk_cache_mode_ == 2 && parent_tip_valid) {
                // Mode 2: Incremental FK — only B/E actions change geometry
                if (action == Actions_MSR::B || action == Actions_MSR::E) {
                    // Get the link where action was applied (actuator position on parent)
                    int action_link_idx = robot.actuator.current_link;
                    // Compute link pose at action point (need FK up to that link)
                    LinkPose link_pose = get_link_pose(robot, action_link_idx);
                    double link_angle = std::atan2(link_pose.orientation[1], link_pose.orientation[0]);

                    // Determine old and new link states
                    LinkStateEnum old_state = robot.links[action_link_idx].state;  // Always C (contracted)
                    LinkStateEnum new_state = new_robot.links[action_link_idx].state;

                    std::array<double, 3> new_end_pos;
                    double new_end_angle;
                    calculate_incremental_end_effector(
                        parent_tip_pos, parent_tip_angle,
                        link_pose.position, link_angle,
                        old_state, new_state,
                        new_end_pos, new_end_angle);

                    new_compact.cached_tip_position = new_end_pos;
                    new_compact.cached_tip_orientation = {std::cos(new_end_angle), std::sin(new_end_angle), 0.0};
                    new_compact.has_cached_tip = true;
                } else {
                    // MF/MB/O don't change link geometry, tip stays the same
                    new_compact.cached_tip_position = parent_tip_pos;
                    new_compact.cached_tip_orientation = parent_tip_orient;
                    new_compact.has_cached_tip = true;
                }
            }

            double action_cost = cost(new_compact, node.state, action);
            result.push_back({action, new_compact, action_cost});
        }
    }

    return result;
}

std::vector<std::tuple<MacroActionMSR, CompactState_MSR, double>>
BuildingBlocks::successors(const Node<CompactState_MSR, MacroActionMSR>& node,
                           const std::vector<MacroActionMSR>& macro_actions) const {
    std::vector<std::tuple<MacroActionMSR, CompactState_MSR, double>> result;

    // Reconstruct robot from compact state
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);

    for (const MacroActionMSR& macro_action : macro_actions) {
        // Create a copy of the robot
        MSR_Kinematic_Model new_robot = robot;

        // Try to apply the macro action (expands to primitives internally)
        if (new_robot.do_action(macro_action)) {
            // Convert to compact state
            CompactState_MSR new_compact = new_robot.toCompactState();

            // Cost is the sum of all primitive actions with relative actuator cost
            double action_cost = macro_action.getCost(move_cost, relative_move_actuator_cost);
            result.push_back({macro_action, new_compact, action_cost});
        }
    }

    return result;
}

std::vector<Actions_MSR> BuildingBlocks::filter_actions(
    const std::vector<Actions_MSR>& actions,
    const Actions_MSR* last_action) const {

    if (last_action == nullptr) {
        return actions;
    }

    std::vector<Actions_MSR> filtered;

    // First pass: Always remove C and MB (contract and move backward)
    for (Actions_MSR action : actions) {
        if (action != Actions_MSR::C) {
            filtered.push_back(action);
        }
    }

    // Second pass: Apply last_action specific filters
    std::vector<Actions_MSR> final_filtered;
    for (Actions_MSR action : filtered) {
        bool should_filter = false;

        // If last action was E (extend), don't allow another E
        if (*last_action == Actions_MSR::E && action == Actions_MSR::E) {
            should_filter = true;
        }

        // If last action was O (orient), don't allow another O
        if (*last_action == Actions_MSR::O && action == Actions_MSR::O) {
            should_filter = true;
        }

        // If last action was MF (move forward), don't allow MB (move backward)
        if (*last_action == Actions_MSR::MF && action == Actions_MSR::MB) {
            should_filter = true;
        }

        // If last action was MB (move backward), don't allow MF (move forward)
        if (*last_action == Actions_MSR::MB && action == Actions_MSR::MF) {
            should_filter = true;
        }

        if (!should_filter) {
            final_filtered.push_back(action);
        }
    }

    return final_filtered;
}

bool BuildingBlocks::is_goal(const Node<CompactState_MSR, Actions_MSR>& node) const {
    if (node.state.has_cached_tip) {
        LinkPose cached_pose(node.state.cached_tip_position, node.state.cached_tip_orientation, goal_pose.link_id);
        return is_at_goal(cached_pose);
    }
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);
    LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);
    return is_at_goal(current_pose);
}

bool BuildingBlocks::is_goal(const Node<CompactState_MSR, MacroActionMSR>& node) const {
    if (node.state.has_cached_tip) {
        LinkPose cached_pose(node.state.cached_tip_position, node.state.cached_tip_orientation, goal_pose.link_id);
        return is_at_goal(cached_pose);
    }
    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);
    LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);
    return is_at_goal(current_pose);
}

bool BuildingBlocks::edge_evaluation(
    const Node<CompactState_MSR, Actions_MSR>& node,
    const Node<CompactState_MSR, Actions_MSR>& prev_node
) const {
    // If no collision detector, assume edge is valid
    if (!collision_detector) {
        return true;
    }

    // MF/MB/O don't change link geometry — parent was already validated,
    // so child has identical link positions and is also collision-free.
    // Edge check would find no differing links and return no collision.
    if (node.action == Actions_MSR::MF || node.action == Actions_MSR::MB ||
        node.action == Actions_MSR::O) {
        return true;
    }

    // B/E: only check links from actuator onward (links before actuator
    // are unchanged from parent, which was already validated)
    MSR_Kinematic_Model current_state = MSR_Kinematic_Model::fromCompactState(node.state);
    auto msr_detector = std::dynamic_pointer_cast<MSRCollisionDetection<MSR_Kinematic_Model>>(collision_detector);
    if (msr_detector) {
        if (msr_detector->is_state_in_collision_from_link(current_state, node.state.actuator_link)) {
            return false;
        }
    } else {
        if (collision_detector->is_state_in_collision(current_state)) {
            return false;
        }
    }

    // Only construct prev robot if child state is valid (edge check needed)
    MSR_Kinematic_Model prev_state = MSR_Kinematic_Model::fromCompactState(prev_node.state);
    if (msr_detector) {
        return !msr_detector->check_edge_collision_from_link(
            prev_state, current_state, node.state.actuator_link);
    }
    return !collision_detector->check_edge_collision(prev_state, current_state);
}

double BuildingBlocks::heuristic(const Node<CompactState_MSR, MacroActionMSR>& node) const {
    // Heuristic only depends on state, not action type
    // Reuse the same logic as primitive actions
    if (partial_abstraction_initialized_) {
        return partial_abstraction_heuristic(
            *reinterpret_cast<const Node<CompactState_MSR, Actions_MSR>*>(&node)
        );
    }

    // Otherwise, use the standard Euclidean heuristic
    if (node.state.has_cached_tip) {
        return euclidean_heuristic_from_pose(
            node.state.cached_tip_position,
            node.state.cached_tip_orientation);
    }

    MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);
    LinkPose current_pose = get_link_pose(robot, goal_pose.link_id);

    double euclidean_dist = MSR_Utils::calc_dist(current_pose.position, goal_pose.position);
    double angular_dist = MSR_Utils::calc_angular_dist(current_pose.orientation, goal_pose.orientation);

    // Estimate minimum number of extensions needed (with one decimal point precision)
    double min_extensions = std::round(euclidean_dist * MSR_Kinematic_Model::inv_length_of_extension * 10.0) / 10.0;

    // If angular_dist is 0 (due to zero norm), only use distance
    double min_num_bends = 0.0;
    if (angular_dist > 0.0) {
        // Estimate minimum number of bends needed (with one decimal point precision)
        min_num_bends = std::round(std::abs(angular_dist) * MSR_Kinematic_Model::inv_bend_angle * 10.0) / 10.0;
    }

    return (min_num_bends + min_extensions)*2;
}

bool BuildingBlocks::edge_evaluation(
    const Node<CompactState_MSR, MacroActionMSR>& node,
    const Node<CompactState_MSR, MacroActionMSR>& prev_node
) const {
    // If no collision detector, assume edge is valid
    if (!collision_detector) {
        return true;
    }

    // For macro actions, we need to check collision for the entire sequence
    // Reconstruct the path by expanding the macro action
    MSR_Kinematic_Model prev_state = MSR_Kinematic_Model::fromCompactState(prev_node.state);

    // Expand the macro action to get primitive actions
    auto primitive_actions = node.action.expand();

    // Execute each primitive action and check for collision
    for (const auto& primitive : primitive_actions) {
        MSR_Kinematic_Model next_state = prev_state;

        // Apply the primitive action
        if (!next_state.do_action(primitive)) {
            // Action failed - invalid edge
            return false;
        }

        // Check collision between prev_state and next_state
        bool in_collision = collision_detector->collision_detection(next_state, &prev_state);

        if (in_collision) {
            // Collision detected - invalid edge
            return false;
        }

        // Move to next state
        prev_state = next_state;
    }

    // No collisions detected - valid edge
    return true;
}

std::pair<std::shared_ptr<Node<MSR_Kinematic_Model, Actions_MSR>>, std::pair<double, double>>
BuildingBlocks::pop_from_open_list(
    std::map<std::shared_ptr<Node<MSR_Kinematic_Model, Actions_MSR>>, std::pair<double, double>>& open_list) const {

    if (open_list.empty()) {
        return {nullptr, {0.0, 0.0}};
    }

    // Find the node with minimum f-value
    auto min_it = std::min_element(
        open_list.begin(),
        open_list.end(),
        [](const auto& a, const auto& b) {
            return a.second.first < b.second.first;  // Compare f-values
        }
    );

    auto result = *min_it;
    open_list.erase(min_it);

    return result;
}

void BuildingBlocks::initialize_partial_abstraction_heuristic(
    int num_links,
    bool check_end_effector,
    bool randomly_select_link,
    bool log_enabled,
    double astar_weight,
    int max_nodes,
    bool collision_cache_enabled,
    unsigned int random_seed) {

    // Get obstacle data if collision detector exists
    ObstacleList obstacles;
    std::shared_ptr<MSRCollisionDetection<MSR_Kinematic_Model>> msr_collision_detector;
    
    if (collision_detector) {
        msr_collision_detector = std::dynamic_pointer_cast<MSRCollisionDetection<MSR_Kinematic_Model>>(collision_detector);
        if (msr_collision_detector) {
            // Get obstacle data from main collision detector
            const auto& obstacles_2d = msr_collision_detector->get_all_obstacles();

            // Convert to ObstacleList
            for (const auto& obs_vertices : obstacles_2d) {
                obstacles.emplace_back(obs_vertices);  // Construct Obstacle from vertices
            }
        }
    }

    // Create abstracted collision detector - share cache with main detector if available
    std::array<double, 4> borders = {-1000, 2000, -1000, 1000};  // Large enough borders
    double clearance = 1.0;  // Minimal clearance for heuristic

    if (msr_collision_detector) {
        // Share the cache from main collision detector!
        abstracted_collision_detector_ = std::make_shared<MSRAbstractedCollisionDetection<MSR_Kinematic_Model>>(
            *msr_collision_detector,  // Share obstacles, grid, and cache
            num_links,
            check_end_effector,
            randomly_select_link,
            false,  // enable_link_selection_cache for faster repeated lookups
            collision_cache_enabled,  // enable_collision_cache
            false,  // reselect_links_every_call (use deterministic selection)
            random_seed  // Use provided seed for deterministic results
        );
    } else {
        // No main detector, create standalone
        abstracted_collision_detector_ = std::make_shared<MSRAbstractedCollisionDetection<MSR_Kinematic_Model>>(
            obstacles,
            borders,
            clearance,
            num_links,
            check_end_effector,
            randomly_select_link,
            false,  // enable_link_selection_cache for faster repeated lookups
            collision_cache_enabled,  // enable_collision_cache
            false,  // reselect_links_every_call (use deterministic selection)
            random_seed  // Use provided seed for deterministic results
        );
    }

    // Debug output for partial abstraction configuration
    std::cout << "\n=== Partial Abstraction Heuristic Configuration ===" << std::endl;
    std::cout << "  Number of links to check: " << num_links << std::endl;
    std::cout << "  Check end effector: " << (check_end_effector ? "true" : "false") << std::endl;
    std::cout << "  Randomly select links: " << (randomly_select_link ? "true" : "false") << std::endl;
    std::cout << "  Collision cache enabled: " << (collision_cache_enabled ? "true" : "false") << std::endl;
    std::cout << "==================================================\n" << std::endl;

    // Create building blocks for heuristic planner with same goal
    heuristic_building_blocks_ = std::make_unique<BuildingBlocks>(
        goal_pose,
        goal_tolerance_radius,
        goal_orientation_tolerance_angle,
        move_cost
    );

    // Set the abstracted collision detector on the heuristic building blocks
    heuristic_building_blocks_->set_collision_detector(abstracted_collision_detector_);

    // Disable logging for heuristic building blocks
    heuristic_building_blocks_->set_logging_enabled(false);

    // Create function wrappers for heuristic planner
    std::function<double(const Node<CompactState_MSR, Actions_MSR>&)> heuristic_fn =
        [this](const Node<CompactState_MSR, Actions_MSR>& node) {
            return heuristic_building_blocks_->heuristic(node);
        };

    std::function<bool(const Node<CompactState_MSR, Actions_MSR>&)> goal_test_fn =
        [this](const Node<CompactState_MSR, Actions_MSR>& node) {
            return heuristic_building_blocks_->is_goal(node);
        };

    std::function<std::vector<std::tuple<Actions_MSR, CompactState_MSR, double>>(const Node<CompactState_MSR, Actions_MSR>&)> successors_fn =
        [this](const Node<CompactState_MSR, Actions_MSR>& node) {
            return heuristic_building_blocks_->successors(node);
        };

    std::function<bool(const Node<CompactState_MSR, Actions_MSR>&, const Node<CompactState_MSR, Actions_MSR>&)> edge_eval_fn =
        [this](const Node<CompactState_MSR, Actions_MSR>& node,
               const Node<CompactState_MSR, Actions_MSR>& prev_node) {
            return heuristic_building_blocks_->edge_evaluation(node, prev_node);
        };

    // Create A* planner for heuristic computation with reasonable limits
    heuristic_planner_ = std::make_unique<AstarAgent<CompactState_MSR, Actions_MSR>>(
        astar_weight,  // Use provided weight (default: 1.0)
        max_nodes,  // max_nodes (limit for heuristic computation)
        nullptr,  // heuristicWeight (unused)
        heuristic_fn,
        goal_test_fn,
        successors_fn,
        edge_eval_fn,
        std::numeric_limits<double>::max(),  // maxCost
        nullptr,  // expansion callback
        std::numeric_limits<double>::max()  // maxMemory
    );

    // Disable logging for heuristic planner
    heuristic_planner_->setLoggingEnabled(false);

    partial_abstraction_initialized_ = true;

    if (log_enabled) {
        std::cout << "  - Partial abstraction heuristic initialized:" << std::endl;
        std::cout << "    - Number of links to check: " << num_links << std::endl;
        std::cout << "    - Check end effector: " << (check_end_effector ? "true" : "false") << std::endl;
        std::cout << "    - Randomly select links: " << (randomly_select_link ? "true" : "false") << std::endl;
    }
}

double BuildingBlocks::partial_abstraction_heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const {
    // Return infinity if not initialized
    if (!partial_abstraction_initialized_ || !heuristic_planner_) {
        return std::numeric_limits<double>::infinity();
    }

    // Start a new query - this will cause the first collision check to select links,
    // and all subsequent collision checks in this query will reuse those same links
    abstracted_collision_detector_->start_query();

    // Track timing
    auto start_time = std::chrono::high_resolution_clock::now();
    
    // Run A* search from this node's state to the goal
    auto result = heuristic_planner_->search(node.state);

    // End query and clear cached links
    abstracted_collision_detector_->end_query();

    // Calculate timing
    auto end_time = std::chrono::high_resolution_clock::now();
    double elapsed_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    
    // Extract node expansions from result (0 if no solution)
    int expansions_for_this_call = result ? result->getNodeExpansions() : 0;
    
    // Accumulate statistics
    heuristic_total_calls_++;
    heuristic_total_expansions_ += expansions_for_this_call;
    heuristic_total_time_ms_ += elapsed_ms;
    
    // Log every 100 calls (to avoid excessive output)
    if (heuristic_total_calls_ % 100 == 0 && logging_enabled_) {
        double avg_expansions_per_call = static_cast<double>(heuristic_total_expansions_) / heuristic_total_calls_;
        double avg_time_per_call = heuristic_total_time_ms_ / heuristic_total_calls_;
        double expansions_per_second = (avg_time_per_call > 0) ? (1000.0 * avg_expansions_per_call / avg_time_per_call) : 0.0;
        
        std::cout << "  [Partial Abstraction Stats] Calls: " << heuristic_total_calls_ 
                  << " | Avg Expansions/Call: " << avg_expansions_per_call
                  << " | Avg Time/Call: " << avg_time_per_call << "ms"
                  << " | Expansion Rate: " << expansions_per_second << " nodes/sec" << std::endl;
    }

    // If no solution found (failed or exceeded max_nodes), return infinity
    if (!result) {
        return std::numeric_limits<double>::infinity();
    }

    // Return the number of actions (cost) to reach goal
    return static_cast<double>(result->actions.size());
}
