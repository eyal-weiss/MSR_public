#include "msr_collision_detection.hpp"
#include "msr_dynamic_model.hpp"
#include <cmath>

template <typename RobotType>
MSRCollisionDetection<RobotType>::MSRCollisionDetection(
    const ObstacleList& obstacles,
    const std::array<double, 4>& borders,
    double clearance,
    bool enable_cache)
    : cache_(std::make_shared<CollisionCache>()),
      cache_enabled_(enable_cache),
      is_abstracted_(false) {

    // Use precomputed link radii for obstacle grid initialization
    // These are computed once during MSR_Kinematic_Model::initialize()
    // and represent the exact max distance from centroid to vertices
    double min_robot_radius = MSR_Kinematic_Model::contracted_link_radius;
    double max_robot_radius = MSR_Kinematic_Model::extended_link_radius;

    // Create ObstacleGrid - it will handle buffering internally with caching
    obstacle_grid_ = std::make_unique<ObstacleGrid>(min_robot_radius, max_robot_radius,
                                                      clearance, borders, obstacles);

    // Get buffered obstacles from the grid and precompute polygons
    // The grid maintains both original and buffered obstacles with matching indices
    const auto& buffered_obstacles = obstacle_grid_->get_all_buffered_obstacles();

    all_obstacles_.reserve(buffered_obstacles.size());
    precomputed_obstacle_polys_.reserve(buffered_obstacles.size());

    for (const auto& buffered_obstacle : buffered_obstacles) {
        // Get vertices from buffered obstacle (already has clearance applied)
        auto vertices = buffered_obstacle.getVertices();
        all_obstacles_.push_back(vertices);

        // Precompute obstacle polygons for fast collision checking
        std::vector<std::array<double, 3>> obstacle_3d;
        obstacle_3d.reserve(vertices.size());
        for (const auto& p : vertices) {
            obstacle_3d.push_back({p[0], p[1], 0.0});
        }
        precomputed_obstacle_polys_.push_back(ConvexPoly::from_vertices(obstacle_3d));
    }
}

template <typename RobotType>
MSRCollisionDetection<RobotType>::MSRCollisionDetection(
    const ObstacleGrid& obstacle_grid,
    bool enable_cache)
    : obstacle_grid_(std::make_unique<ObstacleGrid>(obstacle_grid)),
      cache_(std::make_shared<CollisionCache>()),
      cache_enabled_(enable_cache),
      is_abstracted_(false) {

    // Get buffered obstacles from the grid and precompute polygons
    const auto& buffered_obstacles = obstacle_grid_->get_all_buffered_obstacles();

    all_obstacles_.reserve(buffered_obstacles.size());
    precomputed_obstacle_polys_.reserve(buffered_obstacles.size());

    for (const auto& buffered_obstacle : buffered_obstacles) {
        // Get vertices from buffered obstacle (already has clearance applied)
        auto vertices = buffered_obstacle.getVertices();
        all_obstacles_.push_back(vertices);

        // Precompute obstacle polygons for fast collision checking
        std::vector<std::array<double, 3>> obstacle_3d;
        obstacle_3d.reserve(vertices.size());
        for (const auto& p : vertices) {
            obstacle_3d.push_back({p[0], p[1], 0.0});
        }
        precomputed_obstacle_polys_.push_back(ConvexPoly::from_vertices(obstacle_3d));
    }
}

template <typename RobotType>
template <typename OtherRobotType>
MSRCollisionDetection<RobotType>::MSRCollisionDetection(
    const MSRCollisionDetection<OtherRobotType>& other,
    bool enable_cache)
    : obstacle_grid_(std::make_unique<ObstacleGrid>(*other.get_obstacle_grid())),
      cache_(other.cache_),  // Share the cache pointer!
      cache_enabled_(enable_cache),
      is_abstracted_(false),  // Default to non-abstracted
      precomputed_obstacle_polys_(other.get_precomputed_obstacle_polys()),
      all_obstacles_(other.get_all_obstacles()) {
    // Cache is now properly shared - both detectors use the same cache instance
}

template <typename RobotType>
std::optional<bool> MSRCollisionDetection<RobotType>::check_cache(const std::vector<std::string>& seq1,
                                                       const std::vector<std::string>& seq2) {
    return cache_->check_cache(seq1, seq2);
}

template <typename RobotType>
CollisionCache::CacheStats MSRCollisionDetection<RobotType>::get_cache_stats() const {
    return cache_->get_stats();
}

template <typename RobotType>
void MSRCollisionDetection<RobotType>::reset_cache_stats() {
    cache_->reset_stats();
}

template <typename RobotType>
bool MSRCollisionDetection<RobotType>::is_state_in_collision(RobotType& state) {
    // Ensure forward kinematics is up-to-date
    state.ensure_updated();

    // Get end positi   on
    auto end_pos = state.get_end_position();

    // Check cache
    if (cache_enabled_) {
        auto config = state.get_configuration_cache_strings();
        auto cache_result = cache_->check_state(config);
        if (cache_result.has_value()) {
            return cache_result.value();
        }
    }

    // Full link-by-link collision checking
    // Iterate through each link and check for collisions
    for (size_t i = 0; i < state.links.size(); ++i) {
        const auto& link = state.links[i];

        // Get vertices for this link's frustum (uses stored position and orientation)
        auto vertices = link.get_vertices();

        // Check if this link collides with any obstacles
        if (this->is_polygon_in_collision(vertices)) {
            if (cache_enabled_) {
                cache_->set_collision(state.get_configuration_cache_strings(), true);
            }
            return true;
        }
    }

    // Only cache non-collision if this is not an abstracted detector
    // Abstracted detectors can only confirm collisions, not absence of collisions
    if (cache_enabled_ && !is_abstracted_) {
        cache_->set_collision(state.get_configuration_cache_strings(), false);
    }
    return false;
}

template <typename RobotType>
bool MSRCollisionDetection<RobotType>::is_state_in_collision_from_link(RobotType& state, int start_link) {
    // Ensure forward kinematics is up-to-date
    state.ensure_updated();

    // Check cache (full configuration key — partial check result is valid for full state
    // because links 0..start_link-1 were validated through the parent chain)
    if (cache_enabled_) {
        auto config = state.get_configuration_cache_strings();
        auto cache_result = cache_->check_state(config);
        if (cache_result.has_value()) {
            return cache_result.value();
        }
    }

    // Partial link-by-link collision checking (only from start_link onward)
    for (size_t i = start_link; i < state.links.size(); ++i) {
        const auto& link = state.links[i];
        auto vertices = link.get_vertices();

        if (this->is_polygon_in_collision(vertices)) {
            if (cache_enabled_) {
                cache_->set_collision(state.get_configuration_cache_strings(), true);
            }
            return true;
        }
    }

    if (cache_enabled_ && !is_abstracted_) {
        cache_->set_collision(state.get_configuration_cache_strings(), false);
    }
    return false;
}

template <typename RobotType>
bool MSRCollisionDetection<RobotType>::check_edge_collision(RobotType& state1, RobotType& state2) {
    auto seq1 = state1.get_configuration_cache_strings();
    auto seq2 = state2.get_configuration_cache_strings();

    // Check cache
    if (cache_enabled_) {
        auto edge_in_cache = cache_->check_edge(seq1, seq2);
        if (edge_in_cache.has_value()) {
            return edge_in_cache.value();
        }
    }

    // CRITICAL FIX: Check endpoint states first
    // If either endpoint is in collision, the edge is invalid
    if (is_state_in_collision(state1) || is_state_in_collision(state2)) {
        if (cache_enabled_) {
            cache_->set_edge(seq1, seq2, true);
        }
        return true;
    }

    // Find the first link index where the links differ
    int first_diff_index = -1;
    for (size_t i = 0; i < state1.links.size() && i < state2.links.size(); ++i) {
        if (state1.links[i].get_state() != state2.links[i].get_state()) {
            first_diff_index = static_cast<int>(i);
            break;
        }
    }

    if (first_diff_index == -1) {
        // No difference, so no edge to check
        // Only cache non-collision if not abstracted
        if (cache_enabled_ && !is_abstracted_) {
            cache_->set_edge(seq1, seq2, false);
        }
        return false;
    }

    // Get the angular difference for the pivot link
    const auto& pivot_link1 = state1.links[first_diff_index];
    const auto& pivot_link2 = state2.links[first_diff_index];

    // Compute the angle between the orientation vectors
    std::array<double, 3> v1 = pivot_link1.get_orientation();
    std::array<double, 3> v2;

    // Take the orientation from the link after the pivot link, if it exists
    if (first_diff_index + 1 < static_cast<int>(state2.links.size())) {
        v2 = state2.links[first_diff_index + 1].get_orientation();
    } else {
        v2 = pivot_link2.get_orientation();
    }

    // Normalize the vectors
    double len1 = std::sqrt(v1[0] * v1[0] + v1[1] * v1[1] + v1[2] * v1[2]);
    double len2 = std::sqrt(v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2]);

    if (len1 > 0) {
        v1[0] /= len1; v1[1] /= len1; v1[2] /= len1;
    }
    if (len2 > 0) {
        v2[0] /= len2; v2[1] /= len2; v2[2] /= len2;
    }

    // Calculate the angle between the two vectors
    double dot_product = std::max(-1.0, std::min(1.0, v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2]));
    double theta = std::acos(dot_product);

    // Note: Python code also returns false when theta < 1e-6
    // This means if the orientation doesn't change significantly, no edge collision
    // However, this might miss cases where both states are in collision but orientations are similar
    if (std::abs(theta) < 1e-6) {
        // Only cache non-collision if not abstracted
        if (cache_enabled_ && !is_abstracted_) {
            cache_->set_edge(seq1, seq2, false);
        }
        return false;
    }

    // Iterate through links starting from the first different one
    for (size_t i = first_diff_index; i < state1.links.size(); ++i) {
        const auto& link1 = state1.links[i];
        const auto& link2 = state2.links[i];

        // OPTIMIZATION: Get vertices and state once, determine which link has larger area
        auto vertices1 = link1.get_vertices();
        auto vertices2 = link2.get_vertices();
        std::string state1_str = link1.get_state();
        std::string state2_str = link2.get_state();

        // Determine which link has max area based on state comparison
        // Priority: E > BR/BL > C, and prefer link1 if states are equal
        bool use_link1_as_start;
        if (state1_str == state2_str || state1_str == "E") {
            use_link1_as_start = true;
        } else if (state2_str == "E") {
            use_link1_as_start = false;
        } else if (state1_str == "BR" || state1_str == "BL") {
            use_link1_as_start = true;
        } else {
            use_link1_as_start = false;
        }

        // Select start/end based on which link has larger area
        const std::vector<std::array<double, 3>>& start_vertices = use_link1_as_start ? vertices1 : vertices2;
        const std::vector<std::array<double, 3>>& end_vertices = use_link1_as_start ? vertices2 : vertices1;
        const LinkState& start_link = use_link1_as_start ? link1 : link2;
        const LinkState& end_link = use_link1_as_start ? link2 : link1;
        
        const auto& start_orient = start_link.get_orientation();
        const auto& end_orient = end_link.get_orientation();
        double start_theta = std::atan2(start_orient[1], start_orient[0]);
        double end_theta = std::atan2(end_orient[1], end_orient[0]);
        double link_radius = start_link.get_radius();  // OPTIMIZATION: Use precomputed radius

        // Calculate centroids
        std::array<double, 3> start_centroid = {0.0, 0.0, 0.0};
        std::array<double, 3> end_centroid = {0.0, 0.0, 0.0};

        for (const auto& v : start_vertices) {
            start_centroid[0] += v[0];
            start_centroid[1] += v[1];
            start_centroid[2] += v[2];
        }
        start_centroid[0] /= start_vertices.size();
        start_centroid[1] /= start_vertices.size();
        start_centroid[2] /= start_vertices.size();

        for (const auto& v : end_vertices) {
            end_centroid[0] += v[0];
            end_centroid[1] += v[1];
            end_centroid[2] += v[2];
        }
        end_centroid[0] /= end_vertices.size();
        end_centroid[1] /= end_vertices.size();
        end_centroid[2] /= end_vertices.size();

        // Compute distance and number of steps
        double dx = end_centroid[0] - start_centroid[0];
        double dy = end_centroid[1] - start_centroid[1];
        double dz = end_centroid[2] - start_centroid[2];
        double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
        int num_steps = std::max(1, static_cast<int>(std::ceil(distance / link_radius)));

        // OPTIMIZATION: Query obstacles once for the swept region
        // Use max radius to cover entire swept path
        double sweep_radius = link_radius + distance;
        std::array<double, 2> sweep_center = {
            (start_centroid[0] + end_centroid[0]) / 2.0,
            (start_centroid[1] + end_centroid[1]) / 2.0
        };
        auto obstacle_indices = obstacle_grid_->get_obstacle_indices(sweep_center, sweep_radius);

        // Translate start vertices to origin
        std::vector<std::array<double, 3>> vertices_at_origin;
        vertices_at_origin.reserve(start_vertices.size());  // OPTIMIZATION: Reserve capacity
        for (const auto& v : start_vertices) {
            vertices_at_origin.push_back({
                v[0] - start_centroid[0],
                v[1] - start_centroid[1],
                v[2] - start_centroid[2]
            });
        }

        // Interpolate and check collision at each step
        for (int step = 1; step <= num_steps; ++step) {
            double alpha = static_cast<double>(step) / num_steps;

            // Interpolated centroid and angle
            std::array<double, 3> interp_centroid = {
                (1 - alpha) * start_centroid[0] + alpha * end_centroid[0],
                (1 - alpha) * start_centroid[1] + alpha * end_centroid[1],
                (1 - alpha) * start_centroid[2] + alpha * end_centroid[2]
            };
            double interp_theta = (1 - alpha) * start_theta + alpha * end_theta;

            // Relative rotation from start
            double relative_rotation = interp_theta - start_theta;

            // Transform vertices: rotate then translate to interpolated centroid
            auto transformed_vertices = CollisionUtils::vertices_rotation_translation(
                vertices_at_origin,
                interp_centroid,
                relative_rotation
            );

            // OPTIMIZATION: Check collision with precomputed obstacle set
            if (this->is_polygon_in_collision_with_indices(transformed_vertices, obstacle_indices)) {
                if (cache_enabled_) {
                    cache_->set_edge(seq1, seq2, true);
                }
                return true;
            }
        }
    }

    // Only cache non-collision if not abstracted
    // Abstracted detectors can only confirm collisions, not absence of collisions
    if (cache_enabled_ && !is_abstracted_) {
        cache_->set_edge(seq1, seq2, false);
    }
    return false;
}

template <typename RobotType>
bool MSRCollisionDetection<RobotType>::check_edge_collision_from_link(
    RobotType& state1, RobotType& state2, int first_diff_index) {
    // Ensure FK is up-to-date (needed for link positions in swept volume check)
    state1.ensure_updated();
    state2.ensure_updated();

    auto seq1 = state1.get_configuration_cache_strings();
    auto seq2 = state2.get_configuration_cache_strings();

    // Check edge cache
    if (cache_enabled_) {
        auto edge_in_cache = cache_->check_edge(seq1, seq2);
        if (edge_in_cache.has_value()) {
            return edge_in_cache.value();
        }
    }

    // Caller guarantees both endpoints are collision-free and first_diff_index is valid.
    // Go straight to swept volume checking from first_diff_index.

    // Get the angular difference for the pivot link
    const auto& pivot_link1 = state1.links[first_diff_index];
    const auto& pivot_link2 = state2.links[first_diff_index];

    std::array<double, 3> v1 = pivot_link1.get_orientation();
    std::array<double, 3> v2;

    if (first_diff_index + 1 < static_cast<int>(state2.links.size())) {
        v2 = state2.links[first_diff_index + 1].get_orientation();
    } else {
        v2 = pivot_link2.get_orientation();
    }

    double len1 = std::sqrt(v1[0] * v1[0] + v1[1] * v1[1] + v1[2] * v1[2]);
    double len2 = std::sqrt(v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2]);

    if (len1 > 0) { v1[0] /= len1; v1[1] /= len1; v1[2] /= len1; }
    if (len2 > 0) { v2[0] /= len2; v2[1] /= len2; v2[2] /= len2; }

    double dot_product = std::max(-1.0, std::min(1.0, v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2]));
    double theta = std::acos(dot_product);

    if (std::abs(theta) < 1e-6) {
        if (cache_enabled_ && !is_abstracted_) {
            cache_->set_edge(seq1, seq2, false);
        }
        return false;
    }

    for (size_t i = first_diff_index; i < state1.links.size(); ++i) {
        const auto& link1 = state1.links[i];
        const auto& link2 = state2.links[i];

        auto vertices1 = link1.get_vertices();
        auto vertices2 = link2.get_vertices();
        std::string state1_str = link1.get_state();
        std::string state2_str = link2.get_state();

        bool use_link1_as_start;
        if (state1_str == state2_str || state1_str == "E") {
            use_link1_as_start = true;
        } else if (state2_str == "E") {
            use_link1_as_start = false;
        } else if (state1_str == "BR" || state1_str == "BL") {
            use_link1_as_start = true;
        } else {
            use_link1_as_start = false;
        }

        const std::vector<std::array<double, 3>>& start_vertices = use_link1_as_start ? vertices1 : vertices2;
        const std::vector<std::array<double, 3>>& end_vertices = use_link1_as_start ? vertices2 : vertices1;
        const LinkState& start_link = use_link1_as_start ? link1 : link2;
        const LinkState& end_link = use_link1_as_start ? link2 : link1;

        const auto& start_orient = start_link.get_orientation();
        const auto& end_orient = end_link.get_orientation();
        double start_theta = std::atan2(start_orient[1], start_orient[0]);
        double end_theta = std::atan2(end_orient[1], end_orient[0]);
        double link_radius = start_link.get_radius();

        std::array<double, 3> start_centroid = {0.0, 0.0, 0.0};
        std::array<double, 3> end_centroid = {0.0, 0.0, 0.0};

        for (const auto& v : start_vertices) {
            start_centroid[0] += v[0]; start_centroid[1] += v[1]; start_centroid[2] += v[2];
        }
        start_centroid[0] /= start_vertices.size();
        start_centroid[1] /= start_vertices.size();
        start_centroid[2] /= start_vertices.size();

        for (const auto& v : end_vertices) {
            end_centroid[0] += v[0]; end_centroid[1] += v[1]; end_centroid[2] += v[2];
        }
        end_centroid[0] /= end_vertices.size();
        end_centroid[1] /= end_vertices.size();
        end_centroid[2] /= end_vertices.size();

        double dx = end_centroid[0] - start_centroid[0];
        double dy = end_centroid[1] - start_centroid[1];
        double dz = end_centroid[2] - start_centroid[2];
        double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
        int num_steps = std::max(1, static_cast<int>(std::ceil(distance / link_radius)));

        double sweep_radius = link_radius + distance;
        std::array<double, 2> sweep_center = {
            (start_centroid[0] + end_centroid[0]) / 2.0,
            (start_centroid[1] + end_centroid[1]) / 2.0
        };
        auto obstacle_indices = obstacle_grid_->get_obstacle_indices(sweep_center, sweep_radius);

        std::vector<std::array<double, 3>> vertices_at_origin;
        vertices_at_origin.reserve(start_vertices.size());
        for (const auto& v : start_vertices) {
            vertices_at_origin.push_back({
                v[0] - start_centroid[0],
                v[1] - start_centroid[1],
                v[2] - start_centroid[2]
            });
        }

        for (int step = 1; step <= num_steps; ++step) {
            double alpha = static_cast<double>(step) / num_steps;

            std::array<double, 3> interp_centroid = {
                (1 - alpha) * start_centroid[0] + alpha * end_centroid[0],
                (1 - alpha) * start_centroid[1] + alpha * end_centroid[1],
                (1 - alpha) * start_centroid[2] + alpha * end_centroid[2]
            };
            double interp_theta = (1 - alpha) * start_theta + alpha * end_theta;
            double relative_rotation = interp_theta - start_theta;

            auto transformed_vertices = CollisionUtils::vertices_rotation_translation(
                vertices_at_origin, interp_centroid, relative_rotation);

            if (this->is_polygon_in_collision_with_indices(transformed_vertices, obstacle_indices)) {
                if (cache_enabled_) {
                    cache_->set_edge(seq1, seq2, true);
                }
                return true;
            }
        }
    }

    if (cache_enabled_ && !is_abstracted_) {
        cache_->set_edge(seq1, seq2, false);
    }
    return false;
}

template <typename RobotType>
bool MSRCollisionDetection<RobotType>::collision_detection(RobotType& current_state,
                                               RobotType* prev_state) {
    // Check current state (ensure_updated is called inside is_state_in_collision)
    if (is_state_in_collision(current_state)) {
        return true;
    }

    // If no previous state, we're done
    if (prev_state == nullptr) {
        return false;
    }

    // Check previous state (ensure_updated is called inside is_state_in_collision)
    if (is_state_in_collision(*prev_state)) {
        return true;
    }

    // Check edge
    return check_edge_collision(*prev_state, current_state);
}

// Explicit template instantiations
template class MSRCollisionDetection<MSR_Kinematic_Model>;
template class MSRCollisionDetection<MSR_Dynamic_Model>;

// Explicit instantiations for copy constructors between different robot types
template MSRCollisionDetection<MSR_Kinematic_Model>::MSRCollisionDetection(const MSRCollisionDetection<MSR_Kinematic_Model>&, bool);
template MSRCollisionDetection<MSR_Kinematic_Model>::MSRCollisionDetection(const MSRCollisionDetection<MSR_Dynamic_Model>&, bool);
template MSRCollisionDetection<MSR_Dynamic_Model>::MSRCollisionDetection(const MSRCollisionDetection<MSR_Kinematic_Model>&, bool);
template MSRCollisionDetection<MSR_Dynamic_Model>::MSRCollisionDetection(const MSRCollisionDetection<MSR_Dynamic_Model>&, bool);
