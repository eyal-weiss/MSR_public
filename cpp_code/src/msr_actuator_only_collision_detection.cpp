#include "msr_actuator_only_collision_detection.hpp"
#include <cmath>

MSRActuatorOnlyCollisionDetection::MSRActuatorOnlyCollisionDetection(
    const ObstacleList& obstacles,
    const std::array<double, 4>& borders,
    double clearance,
    bool enable_cache)
    : obstacle_grid_(MSR_Actuator_Only::contracted_link_radius,
                     MSR_Actuator_Only::extended_link_radius,
                     clearance, borders, obstacles),
      cache_enabled_(enable_cache) {

    // Get buffered obstacles from the grid
    const auto& buffered_obstacles = obstacle_grid_.get_all_buffered_obstacles();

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

MSRActuatorOnlyCollisionDetection::MSRActuatorOnlyCollisionDetection(
    const ObstacleGrid& obstacle_grid,
    bool enable_cache)
    : obstacle_grid_(obstacle_grid),
      cache_enabled_(enable_cache) {

    // Get buffered obstacles from the grid
    const auto& buffered_obstacles = obstacle_grid_.get_all_buffered_obstacles();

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

bool MSRActuatorOnlyCollisionDetection::collision_detection(
    MSR_Actuator_Only& current_state,
    MSR_Actuator_Only* prev_state) {
    // For actuator-only robot, we only check state collision (ignore prev_state)
    return is_state_in_collision(current_state);
}

bool MSRActuatorOnlyCollisionDetection::is_state_in_collision(MSR_Actuator_Only& state) {
    // For actuator-only, position/orientation are kept up-to-date incrementally
    // Only need to update link poses if they haven't been computed yet
    if (!state.isUpdated) {
        state.ensure_updated();
    }

    // Check cache if enabled
    if (cache_enabled_) {
        auto config = state.get_configuration_cache_strings();
        auto cache_result = cache_.check_state(config);
        if (cache_result.has_value()) {
            return cache_result.value();
        }
    }

    // Check collision for all actuated links
    bool in_collision = check_actuated_links_collision(state);

    // Cache the result
    if (cache_enabled_) {
        cache_.set_collision(state.get_configuration_cache_strings(), in_collision);
    }

    return in_collision;
}

bool MSRActuatorOnlyCollisionDetection::check_edge_collision(
    MSR_Actuator_Only& state1,
    MSR_Actuator_Only& state2) {
    // For actuator-only robot, we don't check edge collision
    // Links are placed sequentially and don't move after actuation
    return false;
}

std::optional<bool> MSRActuatorOnlyCollisionDetection::check_cache(
    const std::vector<std::string>& seq1,
    const std::vector<std::string>& seq2) {
    return cache_.check_cache(seq1, seq2);
}

CollisionCache::CacheStats MSRActuatorOnlyCollisionDetection::get_cache_stats() const {
    return cache_.get_stats();
}

void MSRActuatorOnlyCollisionDetection::reset_cache_stats() {
    cache_.reset_stats();
}

bool MSRActuatorOnlyCollisionDetection::check_actuated_links_collision(MSR_Actuator_Only& state) {
    // Get the current link index (next link to be actuated)
    int current_link = state.get_current_link();

    // Check all links that have been actuated (0 to current_link - 1)
    // If current_link == 0, no links have been actuated yet, so no collision
    for (int i = 0; i < current_link; ++i) {
        if (i >= static_cast<int>(state.links.size())) {
            break;  // Safety check
        }

        const auto& link = state.links[i];

        // Get vertices for this link's frustum
        auto vertices = link.get_vertices();

        // Check if this link collides with any obstacles using shared implementation
        if (is_polygon_in_collision(vertices)) {
            return true;  // Collision detected
        }
    }

    return false;  // No collision
}

bool MSRActuatorOnlyCollisionDetection::check_link_collision(const ConvexPoly& link_polygon) {
    // This method is no longer needed - we use is_polygon_in_collision instead
    return false;
}
