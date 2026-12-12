#include "roadmap.hpp"
#include "roadmap_collision_detection.hpp"
#include "msr_kinematic_model.hpp"
#include "utilities.hpp"
#include "json_config_parser.hpp"
#include <cmath>
#include <algorithm>

// =============================================================================
/**
 * @brief Constructor with start and goal poses only
 * @param start_pose Starting pose
 * @param goal_pose Goal pose
 */
Roadmap::Roadmap(const Pose& start_pose, const Pose& goal_pose)
    : max_bends_(2), step_size_(10.0) {
    // Create start and goal nodes (not obstacle nodes)
    start_node = std::make_shared<Roadmap_node>(start_pose, false);
    goal_node = std::make_shared<Roadmap_node>(goal_pose, false);
}

/**
 * @brief Constructor with obstacle nodes generation
 */
Roadmap::Roadmap(const Pose& start_pose, const Pose& goal_pose,
                 const ObstacleGrid& obstacle_grid,
                 double step_size,
                 int max_bends,
                 bool allow_dynamic_nodes,
                 bool discretize_obstacle_orientations,
                 const std::vector<Pose>& custom_waypoints)
    : max_bends_(max_bends), step_size_(step_size), allow_dynamic_nodes_(allow_dynamic_nodes),
      discretize_obstacle_orientations_(discretize_obstacle_orientations) {

    std::cout << "Constructing roadmap..." << std::endl;
    std::cout << "  - Mode: " << (allow_dynamic_nodes ? "dynamic nodes" : "static visibility graph") << std::endl;
    std::cout << "  - Obstacle orientations: " << (discretize_obstacle_orientations ? "discretized" : "zero") << std::endl;
    std::cout << "  - Custom waypoints: " << (custom_waypoints.empty() ? "none" : std::to_string(custom_waypoints.size())) << std::endl;

    // Create start and goal nodes (not obstacle nodes)
    start_node = std::make_shared<Roadmap_node>(start_pose, false);
    goal_node = std::make_shared<Roadmap_node>(goal_pose, false);

    // Create collision detector for node and edge validation (used in both branches)
    RoadMapCollisionDetection<std::shared_ptr<Roadmap_node>> collision_detector(
        obstacle_grid.get_all_original_obstacles(),
        obstacle_grid.get_borders(),
        obstacle_grid.get_clearance()
    );

    // If custom waypoints are provided, use them instead of obstacle vertices
    if (!custom_waypoints.empty()) {
        std::cout << "  - Using custom waypoints instead of obstacle vertices..." << std::endl;

        // Add each custom waypoint as a node
        for (const auto& waypoint_pose : custom_waypoints) {
            auto node = std::make_shared<Roadmap_node>(waypoint_pose, false);  // Not an obstacle node

            // Validate waypoint before adding
            if (!collision_detector.is_state_in_collision(node)) {
                obstacle_nodes.push_back(node);
            } else {
                std::cerr << "WARNING: Custom waypoint at ["
                          << waypoint_pose.position[0] << ", "
                          << waypoint_pose.position[1] << ", "
                          << waypoint_pose.position[2] << "] is in collision!" << std::endl;
            }
        }

        std::cout << "  - Total custom waypoint nodes: " << obstacle_nodes.size() << std::endl;
    } else {
        std::cout << "  - Generating obstacle vertex nodes..." << std::endl;
        // Generate nodes from obstacle vertices
        // IMPORTANT: Buffer obstacles by 2*radius + clearance to ensure nodes are OUTSIDE
        // the collision-checked obstacles.
        // Collision detection checks: obstacle buffered by (radius + clearance) + circle of radius
        // Total distance needed: (radius + clearance) + radius = 2*radius + clearance
        auto radius = MSR_Kinematic_Model::rmax;
        auto clearance = obstacle_grid.get_clearance();
        auto obstacles = obstacle_grid.get_all_buffered_obstacles(2.0 * radius + clearance);

        for (const auto& obstacle : obstacles) {
            auto vertices = obstacle.getVertices();
            for (const auto& vertex : vertices) {
                // Convert 2D vertex to 3D position (x, y, 0)
                std::array<double, 3> position = {vertex[0], vertex[1], 0.0};

                if (discretize_obstacle_orientations_) {
                    // Generate discretized orientations at this position
                    // Use max_bends to determine orientation spacing
                    auto poses = Pose::generate_discretized_orientations(position, max_bends_);
                    for (const auto& pose : poses) {
                        auto node = std::make_shared<Roadmap_node>(pose, true);  // Mark as obstacle node

                        // Validate node before adding
                        if (!collision_detector.is_state_in_collision(node)) {
                            obstacle_nodes.push_back(node);
                        }
                    }
                } else {
                    // Obstacle nodes have zero orientation
                    std::array<double, 3> zero_orientation = {0.0, 0.0, 0.0};
                    Pose pose(position, zero_orientation, -1);
                    auto node = std::make_shared<Roadmap_node>(pose, true);  // Mark as obstacle node

                    // Validate node before adding
                    if (!collision_detector.is_state_in_collision(node)) {
                        obstacle_nodes.push_back(node);
                    }
                }
            }
        }

        std::cout << "  - Total obstacle nodes: " << obstacle_nodes.size() << std::endl;
    }

    // Pre-compute visibility graph if static mode
    if (!allow_dynamic_nodes_) {
        std::cout << "  - Pre-computing visibility graph..." << std::endl;

        // Collect all nodes: start, goal, and obstacle nodes
        std::vector<std::shared_ptr<Roadmap_node>> all_nodes;
        all_nodes.push_back(start_node);
        all_nodes.push_back(goal_node);
        all_nodes.insert(all_nodes.end(), obstacle_nodes.begin(), obstacle_nodes.end());

        // Validate start and goal nodes
        if (collision_detector.is_state_in_collision(start_node)) {
            std::cerr << "WARNING: Start node is in collision!" << std::endl;
        }
        if (collision_detector.is_state_in_collision(goal_node)) {
            std::cerr << "WARNING: Goal node is in collision!" << std::endl;
        }

        // For each pair of nodes, check if they can see each other
        int edge_count = 0;
        for (size_t i = 0; i < all_nodes.size(); ++i) {
            for (size_t j = i + 1; j < all_nodes.size(); ++j) {
                const auto& node1 = all_nodes[i];
                const auto& node2 = all_nodes[j];

                // Calculate distance between nodes
                double dx = node2->pose.position[0] - node1->pose.position[0];
                double dy = node2->pose.position[1] - node1->pose.position[1];
                double distance = std::sqrt(dx * dx + dy * dy);

                if (distance < 1e-6) continue;  // Skip same position (same obstacle vertex)

                // Check bend angle constraint for nodes with non-zero orientations
                // This applies to: start/goal nodes always, and obstacle nodes when discretized
                int bends = calculate_bends(node1->pose, node2->pose);

                // If both nodes have non-zero orientations, check bend constraint
                // (bends will be 0 if either orientation is zero)
                if (bends > 0 && bends > max_bends_) {
                    continue;  // Skip this edge - orientation change exceeds max_bends
                }

                // Use collision detector for proper edge validation with swept rectangle
                // Create mutable copies for collision detection (API requires non-const)
                auto node1_copy = node1;
                auto node2_copy = node2;
                bool collision_free = !collision_detector.check_edge_collision(node1_copy, node2_copy);

                if (!collision_free) {
                    continue;  // Skip if path has collision
                }

                // Check BOTH directions separately for potentially asymmetric visibility
                // Edge node1→node2 is valid if node1 can reach toward node2
                bool node1_to_node2_valid = is_direction_valid(node1->pose, node2->pose);

                // Edge node2→node1 is valid if node2 can reach toward node1
                bool node2_to_node1_valid = is_direction_valid(node2->pose, node1->pose);

                // Add directed edges based on validity
                if (node1_to_node2_valid) {
                    neighbors_[node1].push_back(node2);
                    edge_count++;
                }
                if (node2_to_node1_valid) {
                    neighbors_[node2].push_back(node1);
                    if (!node1_to_node2_valid) {
                        edge_count++;  // Only count if this is a new unique edge
                    }
                }
            }
        }

        std::cout << "  - Visibility graph edges: " << edge_count << std::endl;
    }

    std::cout << "  - Roadmap construction complete!" << std::endl;
}

int Roadmap::calculate_bends(const Pose& pose1, const Pose& pose2) const {
    // Calculate magnitudes
    double mag1 = std::sqrt(pose1.orientation[0] * pose1.orientation[0] +
                           pose1.orientation[1] * pose1.orientation[1] +
                           pose1.orientation[2] * pose1.orientation[2]);
    double mag2 = std::sqrt(pose2.orientation[0] * pose2.orientation[0] +
                           pose2.orientation[1] * pose2.orientation[1] +
                           pose2.orientation[2] * pose2.orientation[2]);
    
    // If either orientation has zero norm, ignore angular distance (return 0 bends)
    if (mag1 < 1e-10 || mag2 < 1e-10) {
        return 0;
    }
    
    // Calculate angular difference between orientations
    // orientation is a unit vector [x, y, z]
    double dot_product = pose1.orientation[0] * pose2.orientation[0] +
                         pose1.orientation[1] * pose2.orientation[1] +
                         pose1.orientation[2] * pose2.orientation[2];

    // Clamp to [-1, 1] to avoid numerical issues
    dot_product = std::max(-1.0, std::min(1.0, dot_product));

    // Calculate angle in radians
    double angle = std::acos(dot_product);

    // Calculate number of bends based on max_bends discretization
    // Orientations are discretized at intervals of (max_bends * bent_link_angle)
    // So the number of "bend steps" is angle divided by this interval
    double bend_step = max_bends_ * MSR_Kinematic_Model::bent_link_angle;
    int num_bends = static_cast<int>(std::round(angle / bend_step));

    return num_bends;
}

bool Roadmap::is_direction_valid(const Pose& from_pose, const Pose& to_pose) const {
    // Calculate displacement vector
    double dx = to_pose.position[0] - from_pose.position[0];
    double dy = to_pose.position[1] - from_pose.position[1];
    double distance = std::sqrt(dx * dx + dy * dy);

    // Skip position check if nodes are at the same position
    if (distance < 1e-6) {
        return true;  // Same position is always valid
    }

    // Check if from_pose has a valid orientation
    double mag = std::sqrt(from_pose.orientation[0] * from_pose.orientation[0] +
                          from_pose.orientation[1] * from_pose.orientation[1] +
                          from_pose.orientation[2] * from_pose.orientation[2]);
    
    if (mag < 1e-10) {
        return true;  // No orientation constraint if orientation is zero
    }

    // Calculate angle of displacement vector
    double displacement_angle = std::atan2(dy, dx);

    // Calculate expected angle range based on from_pose orientation and max bends
    double from_angle = std::atan2(from_pose.orientation[1], from_pose.orientation[0]);
    double bend_angle = MSR_Kinematic_Model::bent_link_angle;
    double max_angular_deviation = max_bends_ * bend_angle;

    // Calculate angular difference between displacement and from_pose orientation
    double angle_diff = displacement_angle - from_angle;

    // Normalize angle difference to [-π, π]
    while (angle_diff > M_PI) angle_diff -= 2.0 * M_PI;
    while (angle_diff < -M_PI) angle_diff += 2.0 * M_PI;

    // Check if displacement direction is within allowed angular range
    // Important: Clamp max_angular_deviation to 90 degrees to prevent connections
    // that require going backwards, even if max_bends is set very high
    double effective_max_deviation = std::min(max_angular_deviation, M_PI / 2.0);
    return std::abs(angle_diff) <= effective_max_deviation;
}

bool Roadmap::is_displacement_valid_for_orientation(double dx, double dy, const Pose& pose) const {
    // Check if a displacement vector (dx, dy) is within max_bends of the given orientation
    // This is used to check if a node can "accept" incoming edges from a certain direction

    // Check if pose has a valid orientation
    double mag = std::sqrt(pose.orientation[0] * pose.orientation[0] +
                          pose.orientation[1] * pose.orientation[1] +
                          pose.orientation[2] * pose.orientation[2]);

    if (mag < 1e-10) {
        return true;  // No orientation constraint if orientation is zero
    }

    // Calculate angle of displacement vector
    double displacement_angle = std::atan2(dy, dx);

    // Calculate angle of the pose's orientation
    double pose_angle = std::atan2(pose.orientation[1], pose.orientation[0]);
    double bend_angle = MSR_Kinematic_Model::bent_link_angle;
    double max_angular_deviation = max_bends_ * bend_angle;

    // Calculate angular difference
    double angle_diff = displacement_angle - pose_angle;

    // Normalize angle difference to [-π, π]
    while (angle_diff > M_PI) angle_diff -= 2.0 * M_PI;
    while (angle_diff < -M_PI) angle_diff += 2.0 * M_PI;

    // Check if displacement direction is within allowed angular range
    // Clamp to prevent backwards connections
    double effective_max_deviation = std::min(max_angular_deviation, M_PI / 2.0);
    return std::abs(angle_diff) <= effective_max_deviation;
}

// =============================================================================
// BuildingBlocks_Roadmap Implementation
// =============================================================================

BuildingBlocks_Roadmap::BuildingBlocks_Roadmap(
    std::shared_ptr<Roadmap> roadmap_ptr,
    std::shared_ptr<ObstacleGrid> obstacle_grid_ptr,
    const LinkPose& goal,
    double goal_tolerance_radius,
    double goal_orientation_tolerance_angle
) : roadmap(roadmap_ptr), obstacle_grid(obstacle_grid_ptr) {
    // Set goal parameters
    this->goal_pose = goal;
    this->goal_tolerance_radius = goal_tolerance_radius;
    this->goal_orientation_tolerance_angle = goal_orientation_tolerance_angle;
}

double BuildingBlocks_Roadmap::heuristic(const Node<StateType, ActionType>& node) const {
    // Get the pose from the current node's state
    const auto& current_pose = node.state->getPose();

    // Calculate number of bends needed to align orientation with goal
    int bends = roadmap->calculate_bends(current_pose, goal_pose);

    return static_cast<double>(bends);
}

std::vector<std::tuple<RoadmapAction, RoadmapState, double>>
BuildingBlocks_Roadmap::successors(const Node<StateType, ActionType>& node) const {
    std::vector<std::tuple<ActionType, StateType, double>> result;

    // Get the current pose
    const auto& current_pose = node.state->getPose();

    int max_bends = roadmap->get_max_bends();
    double step_size = roadmap->get_step_size();

    // 1. Add pre-computed roadmap neighbors (always included)
    if (!roadmap->get_allow_dynamic_nodes()) {
        // Static mode: ONLY pre-computed neighbors from visibility graph
        auto neighbors = roadmap->get_neighbors(node.state);
        for (const auto& neighbor : neighbors) {
            int bends = roadmap->calculate_bends(current_pose, neighbor->getPose());
            result.push_back({neighbor, neighbor, static_cast<double>(bends)});
        }
        
        // NOTE: In static mode, we rely entirely on the pre-computed visibility graph.
        // Do NOT add goal node dynamically - it should only be reachable via pre-computed edges.
        // This ensures all edges are properly collision-checked during graph construction.
        
        return result;
    }

    // Dynamic mode: pre-computed neighbors + dynamically generated nodes
    
    // First, add pre-computed neighbors (start, goal, obstacle nodes)
    auto neighbors = roadmap->get_neighbors(node.state);
    for (const auto& neighbor : neighbors) {
        int bends = roadmap->calculate_bends(current_pose, neighbor->getPose());
        result.push_back({neighbor, neighbor, static_cast<double>(bends)});
    }

    // 2. Add obstacle nodes within max_bends angular distance and correct relative direction
    for (const auto& obstacle_node : roadmap->get_obstacle_nodes()) {
        const auto& obs_pose = obstacle_node->getPose();
        
        // Check orientation difference
        int bends = roadmap->calculate_bends(current_pose, obs_pose);
        if (bends > max_bends) {
            continue;  // Orientation difference too large
        }
        
        // Check relative direction (displacement angle should be within max_bends from current orientation)
        double dx = obs_pose.position[0] - current_pose.position[0];
        double dy = obs_pose.position[1] - current_pose.position[1];
        double distance = std::sqrt(dx * dx + dy * dy);
        
        if (distance > 1e-6) {  // Not same position
            double displacement_angle = std::atan2(dy, dx);
            double current_angle = std::atan2(current_pose.orientation[1], current_pose.orientation[0]);
            double bend_angle = MSR_Kinematic_Model::bent_link_angle;
            double max_angular_deviation = max_bends * bend_angle;
            
            double angle_diff = displacement_angle - current_angle;
            while (angle_diff > M_PI) angle_diff -= 2.0 * M_PI;
            while (angle_diff < -M_PI) angle_diff += 2.0 * M_PI;
            
            if (std::abs(angle_diff) > max_angular_deviation) {
                continue;  // Relative direction outside allowed range
            }
        }
        
        result.push_back({obstacle_node, obstacle_node, static_cast<double>(bends)});
    }

    // 3. Generate new positions in direction of current orientation ± bend angles
    double bend_angle = MSR_Kinematic_Model::bent_link_angle;
    
    // Current orientation is a unit vector - convert to angle
    double current_angle = std::atan2(current_pose.orientation[1], current_pose.orientation[0]);

    // For each movement direction offset (-max_bends to +max_bends)
    for (int direction_offset = -max_bends; direction_offset <= max_bends; ++direction_offset) {
        // Calculate the direction angle (direction we move in = relative direction)
        double movement_angle = current_angle + direction_offset * bend_angle;

        // Calculate new position by moving in this direction
        std::array<double, 3> new_position = {
            current_pose.position[0] + step_size * std::cos(movement_angle),
            current_pose.position[1] + step_size * std::sin(movement_angle),
            0.0
        };

        // At each position, create up to 3 nodes with different orientations:
        // 1. Orientation = movement direction
        // 2. Orientation = movement direction + bend_angle (if in range)
        // 3. Orientation = movement direction - bend_angle (if in range)
        
        for (int orient_offset = -1; orient_offset <= 1; ++orient_offset) {
            double orientation_angle = movement_angle + orient_offset * bend_angle;
            
            // Check if this orientation is within max_bends from current orientation
            double angle_diff = orientation_angle - current_angle;
            while (angle_diff > M_PI) angle_diff -= 2.0 * M_PI;
            while (angle_diff < -M_PI) angle_diff += 2.0 * M_PI;
            
            if (std::abs(angle_diff) > max_bends * bend_angle) {
                continue;  // Orientation change exceeds max_bends
            }

            std::array<double, 3> new_orientation = {
                std::cos(orientation_angle),
                std::sin(orientation_angle),
                0.0
            };

            // Create new pose
            LinkPose new_pose(new_position, new_orientation, -1);

            // Create new node (not an obstacle node)
            auto new_node = std::make_shared<Roadmap::Roadmap_node>(new_pose, false);

            // Add to roadmap's generated nodes cache
            roadmap->add_generated_node(new_node);

            // Calculate cost (number of bends)
            int bends = roadmap->calculate_bends(current_pose, new_pose);

            result.push_back({new_node, new_node, static_cast<double>(bends)});
        }
    }

    // Always add goal node if within max_bends range (and not already at goal)
    const auto& goal_pose = roadmap->get_goal_node()->getPose();
    int goal_bends = roadmap->calculate_bends(current_pose, goal_pose);
    if (goal_bends <= max_bends && node.state != roadmap->get_goal_node()) {
        // Also check relative direction
        double dx = goal_pose.position[0] - current_pose.position[0];
        double dy = goal_pose.position[1] - current_pose.position[1];
        double distance = std::sqrt(dx * dx + dy * dy);
        
        bool direction_ok = true;
        if (distance > 1e-6) {  // Not same position
            double displacement_angle = std::atan2(dy, dx);
            double max_angular_deviation = max_bends * bend_angle;
            
            double angle_diff = displacement_angle - current_angle;
            while (angle_diff > M_PI) angle_diff -= 2.0 * M_PI;
            while (angle_diff < -M_PI) angle_diff += 2.0 * M_PI;
            
            direction_ok = (std::abs(angle_diff) <= max_angular_deviation);
        }
        
        if (direction_ok) {
            result.push_back({roadmap->get_goal_node(), roadmap->get_goal_node(), static_cast<double>(goal_bends)});
        }
    }

    return result;
}

bool BuildingBlocks_Roadmap::is_goal(const Node<StateType, ActionType>& node) const {
    // Check if the current state is the goal node
    return node.state == roadmap->get_goal_node();
}

bool BuildingBlocks_Roadmap::edge_evaluation(
    const Node<StateType, ActionType>& node,
    const Node<StateType, ActionType>& prev_node
) const {
    const auto& prev_pose = prev_node.state->getPose();
    const auto& current_pose = node.state->getPose();

    // For static roadmap, edges are pre-validated for collision and orientation constraints
    // BUT we still need to check direction constraints during search because:
    // - Zero-orientation nodes can be approached from any direction in the graph
    // - But during search, the robot has an actual orientation from the previous move
    // - We must ensure the movement direction respects the previous node's actual orientation
    
    bool is_static_mode = !roadmap->get_allow_dynamic_nodes();
    
    // Check direction constraint for ALL modes (static and dynamic)
    // This prevents back-and-forth movement between nodes with zero orientations
    
    // 1. Check orientation constraint: angular change must be within max_bends
    int bends = roadmap->calculate_bends(prev_pose, current_pose);
    int max_bends = roadmap->get_max_bends();

    if (bends > 0 && bends > max_bends) {
        return false;  // Orientation change exceeds maximum allowed bends
    }

    // 2. Check position constraint: movement direction should be reachable from prev_pose
    // Calculate displacement vector
    double dx = current_pose.position[0] - prev_pose.position[0];
    double dy = current_pose.position[1] - prev_pose.position[1];
    double distance = std::sqrt(dx * dx + dy * dy);

    // Skip position check if nodes are at the same position (same obstacle vertex)
    if (distance < 1e-6) {
        // Orientation-only transition: already checked via bends above
        return true;
    }

    // Check if prev_pose has a non-zero orientation
    double prev_mag = std::sqrt(prev_pose.orientation[0] * prev_pose.orientation[0] +
                                prev_pose.orientation[1] * prev_pose.orientation[1] +
                                prev_pose.orientation[2] * prev_pose.orientation[2]);

    if (prev_mag > 1e-10) {
        // Previous node has orientation - check movement direction constraint
        // Calculate angle of displacement vector (actual movement direction)
        double displacement_angle = std::atan2(dy, dx);

        // Get previous node's orientation angle
        double prev_angle = std::atan2(prev_pose.orientation[1], prev_pose.orientation[0]);
        double bend_angle = MSR_Kinematic_Model::bent_link_angle;
        
        // Calculate angular difference between movement direction and previous orientation
        double angle_diff = displacement_angle - prev_angle;

        // Normalize angle difference to [-π, π]
        while (angle_diff > M_PI) angle_diff -= 2.0 * M_PI;
        while (angle_diff < -M_PI) angle_diff += 2.0 * M_PI;

        // The movement direction must match the orientation within max_bends * bend_angle
        // This ensures we only move in directions we can actually reach
        double max_angular_deviation = max_bends * bend_angle;
        
        if (std::abs(angle_diff) > max_angular_deviation) {
            return false;  // Movement direction doesn't match orientation
        }
    }

    // If in static mode, collision was already checked during graph construction
    if (is_static_mode) {
        return true;
    }

    // Dynamic mode: perform full collision checking
    
    // 3. Check that current node position is collision-free with robot radius
    std::array<double, 2> current_pos = {current_pose.position[0], current_pose.position[1]};
    if (!is_position_collision_free(current_pos)) {
        return false;  // Current position is in collision
    }

    // 4. Check collision-free path between nodes
    std::array<double, 2> prev_pos = {prev_pose.position[0], prev_pose.position[1]};

    return is_line_collision_free(prev_pos, current_pos);
}

double BuildingBlocks_Roadmap::cost(
    const StateType& state,
    const StateType& prev_state,
    ActionType action
) const {
    // Calculate cost based on Euclidean distance and angular distance
    if (prev_state && state) {
        const auto& prev_pose = prev_state->getPose();
        const auto& current_pose = state->getPose();

        // Calculate Euclidean and angular distances
        double euclidean_dist = MSR_Utils::calc_dist(current_pose.position, prev_pose.position);
        double angular_dist = MSR_Utils::calc_angular_dist(current_pose.orientation, prev_pose.orientation);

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

    // If no previous state, return default cost
    return 1.0;
}

// =============================================================================
// BuildingBlocks_Roadmap Helper Functions
// =============================================================================

bool BuildingBlocks_Roadmap::is_line_collision_free(const std::array<double, 2>& pos1,
                                                     const std::array<double, 2>& pos2) const {
    // Sample along the line
    double dx = pos2[0] - pos1[0];
    double dy = pos2[1] - pos1[1];
    double distance = std::sqrt(dx * dx + dy * dy);

    // Use fine sampling based on step size
    double sample_distance = roadmap->get_step_size() * 0.5;
    int num_samples = static_cast<int>(std::ceil(distance / sample_distance)) + 1;

    for (int i = 0; i <= num_samples; ++i) {
        double t = static_cast<double>(i) / num_samples;
        std::array<double, 2> sample_pos = {
            pos1[0] + t * dx,
            pos1[1] + t * dy
        };

        if (!is_position_collision_free(sample_pos)) {
            return false;
        }
    }

    return true;
}

bool BuildingBlocks_Roadmap::is_position_collision_free(const std::array<double, 2>& position) const {
    // Use robot radius for collision checking (clearance already included in buffered obstacles)
    double check_radius = MSR_Kinematic_Model::rmax;
    auto nearby_obstacles = obstacle_grid->get_buffered_obstacle_objects(position, check_radius);

    // Check if point is inside any of the nearby obstacles
    for (const auto& obstacle : nearby_obstacles) {
        if (obstacle.contains(position)) {
            return false;  // Point is inside obstacle
        }
    }

    return true;  // Point is not inside any obstacle
}

// =============================================================================
// RoadmapRobot Implementation
// =============================================================================

#include "motion_planner.hpp"

RoadmapRobot::RoadmapRobot(const MotionPlannerConfig& config) {
    std::cout << "Creating RoadmapRobot..." << std::endl;
    std::cout.flush();
    
    // Initialize MSR_Kinematic_Model static parameters if not already done
    // This ensures link radii are precomputed
    std::cout << "  - Checking MSR initialization (current contracted_radius: " 
              << MSR_Kinematic_Model::contracted_link_radius << ")..." << std::endl;
    std::cout.flush();
    
    if (MSR_Kinematic_Model::contracted_link_radius == 0.0) {
        std::cout << "  - Initializing MSR parameters..." << std::endl;
        std::cout.flush();
        MSR_Kinematic_Model::initialize(
            config.base_position,        // init_base_pos
            config.number_of_links,      // num_links
            config.bent_link_angle_rad,  // bent_angle
            config.l_dyn,                // l_dyn
            config.l_stat,               // l_stat
            config.r_max,                // r_max
            config.r_min,                // r_min
            config.base_orientation,     // init_base_orient
            config.scale                 // scale_factor
        );
    }
    
    std::cout << "  - Creating poses..." << std::endl;
    std::cout.flush();

    // For roadmap planning, we need the initial end-effector position, not base position
    // Create a temporary MSR robot to calculate the end-effector pose
    MSR_Kinematic_Model temp_robot(config);
    
    // Get the end-effector pose from the initial robot configuration
    LinkPose ee_pose = temp_robot.get_link_pose(-1);  // -1 for end-effector
    LinkPose start_pose(ee_pose.position, ee_pose.orientation, -1);

    std::cout << "  - Start pose (end-effector):" << std::endl;
    std::cout << "    Position: [" << start_pose.position[0] << ", "
              << start_pose.position[1] << ", " << start_pose.position[2] << "]" << std::endl;
    std::cout << "    Orientation: [" << start_pose.orientation[0] << ", "
              << start_pose.orientation[1] << ", " << start_pose.orientation[2] << "]" << std::endl;

    // Create start and goal poses from config
    LinkPose goal_pose(config.goal_position, config.goal_orientation, -1);

    std::cout << "  - Creating obstacle grid..." << std::endl;
    std::cout << "    min_radius: " << MSR_Kinematic_Model::contracted_link_radius << std::endl;
    std::cout << "    max_radius: " << MSR_Kinematic_Model::extended_link_radius << std::endl;
    std::cout.flush();
    
    // Create obstacle grid for collision checking
    // Use the same robot parameters as MSR_Kinematic_Model (precomputed link radii)
    double min_robot_radius = MSR_Kinematic_Model::contracted_link_radius;
    double max_robot_radius = MSR_Kinematic_Model::extended_link_radius;

    obstacle_grid = std::make_shared<ObstacleGrid>(
        min_robot_radius,
        max_robot_radius,
        config.clearance,
        config.borders,
        config.obstacles
    );

    std::cout << "  - Creating roadmap..." << std::endl;

    // Get roadmap flags from config
    bool allow_dynamic_nodes = config.allow_dynamic_nodes;
    bool discretize_obstacle_orientations = config.discretize_obstacle_orientations;

    // Convert step_size from multiples of contracted link length to absolute distance
    double actual_step_size = config.step_size * MSR_Kinematic_Model::lstat;

    // Prepare custom waypoints if use_custom_waypoints is enabled
    std::vector<Pose> waypoint_poses;
    if (config.use_custom_waypoints && !config.waypoints.empty()) {
        std::cout << "  - Converting " << config.waypoints.size() << " custom waypoints to poses..." << std::endl;
        for (const auto& wp : config.waypoints) {
            LinkPose waypoint_pose(wp.first, wp.second, -1);  // position, orientation, link_id=-1 for end-effector
            waypoint_poses.push_back(waypoint_pose);
        }
    }

    // Create roadmap with obstacle nodes or custom waypoints
    roadmap = std::make_shared<Roadmap>(
        start_pose,
        goal_pose,
        *obstacle_grid,
        actual_step_size,
        config.max_bends,
        allow_dynamic_nodes,
        discretize_obstacle_orientations,
        waypoint_poses  // Pass custom waypoints (empty if not using custom waypoints)
    );

    std::cout << "Roadmap constructed:" << std::endl;
    if (config.use_custom_waypoints && !config.waypoints.empty()) {
        std::cout << "  - Custom waypoint nodes: " << roadmap->get_obstacle_nodes().size() << std::endl;
    } else {
        std::cout << "  - Obstacle nodes: " << roadmap->get_obstacle_nodes().size() << std::endl;
    }
    std::cout << "  - Step size (multiples): " << config.step_size << std::endl;
    std::cout << "  - Step size (absolute): " << actual_step_size << std::endl;
    std::cout << "  - Max bends: " << config.max_bends << std::endl;
}