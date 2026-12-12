#pragma once

#include "collision_detection.hpp"
#include "msr_actuator_only.hpp"

/**
 * @brief Collision detection class for MSR_Actuator_Only robot.
 * 
 * This collision detector treats the actuator-only robot as a single-link robot
 * that checks only the currently actuated links (up to current_link index).
 * It uses the same geometric properties as MSR_Kinematic_Model links.
 * 
 * Key differences from MSR collision detection:
 * - Only checks state collision (all actuated links up to current_link)
 * - No edge collision detection (returns false for edge checks)
 * - Simpler implementation for sequential actuation model
 */
class MSRActuatorOnlyCollisionDetection : public ICollisionDetection<MSR_Actuator_Only> {
public:
    /**
     * @brief Constructor from obstacles, borders, and clearance.
     * 
     * @param obstacles List of obstacle polygons
     * @param borders Environment borders [x_min, x_max, y_min, y_max]
     * @param clearance Clearance distance around obstacles (default: 5.0)
     * @param enable_cache Whether to enable collision caching (default: true)
     */
    MSRActuatorOnlyCollisionDetection(
        const ObstacleList& obstacles,
        const std::array<double, 4>& borders,
        double clearance = 5.0,
        bool enable_cache = true);

    /**
     * @brief Constructor from ObstacleGrid.
     * 
     * @param obstacle_grid Pre-built obstacle grid
     * @param enable_cache Whether to enable collision caching
     */
    MSRActuatorOnlyCollisionDetection(
        const ObstacleGrid& obstacle_grid,
        bool enable_cache = true);

    /**
     * @brief Check if robot state is in collision.
     * 
     * For actuator-only robot, this checks all links that have been actuated
     * (i.e., links 0 through current_link - 1).
     * 
     * @param current_state Current robot state
     * @param prev_state Previous state (unused for actuator-only)
     * @return true if any actuated link is in collision
     */
    bool collision_detection(MSR_Actuator_Only& current_state,
                            MSR_Actuator_Only* prev_state = nullptr) override;

    /**
     * @brief Check if a single state is in collision.
     * 
     * Same as collision_detection() for actuator-only robot.
     * 
     * @param state Robot state to check
     * @return true if any actuated link is in collision
     */
    bool is_state_in_collision(MSR_Actuator_Only& state) override;

    /**
     * @brief Check if an edge between two states is in collision.
     * 
     * For actuator-only robot, we don't check edge collision since links
     * are placed sequentially and don't move after actuation.
     * 
     * @param state1 First state
     * @param state2 Second state
     * @return Always returns false (no edge collision)
     */
    bool check_edge_collision(MSR_Actuator_Only& state1, MSR_Actuator_Only& state2) override;

    /**
     * @brief Check cache for collision results.
     * 
     * @param seq1 First state sequence (link configuration)
     * @param seq2 Second state sequence (unused for actuator-only)
     * @return Cached collision result if available
     */
    std::optional<bool> check_cache(const std::vector<std::string>& seq1,
                                   const std::vector<std::string>& seq2) override;

    /**
     * @brief Get cache statistics.
     */
    CollisionCache::CacheStats get_cache_stats() const;

    /**
     * @brief Reset cache statistics.
     */
    void reset_cache_stats();

    /**
     * @brief Enable or disable collision caching.
     */
    void set_cache_enabled(bool enabled) { cache_enabled_ = enabled; }

    /**
     * @brief Check if caching is enabled.
     */
    bool is_cache_enabled() const { return cache_enabled_; }

    /**
     * @brief Get obstacle grid pointer.
     */
    const ObstacleGrid* get_obstacle_grid() const override {
        return &obstacle_grid_;
    }

    /**
     * @brief Get precomputed obstacle polygons.
     */
    const std::vector<ConvexPoly>& get_precomputed_obstacle_polys() const override {
        return precomputed_obstacle_polys_;
    }

protected:
    /**
     * @brief Check if all actuated links (up to current_link) are in collision.
     * 
     * @param state Robot state
     * @return true if any link is in collision with obstacles or borders
     */
    bool check_actuated_links_collision(MSR_Actuator_Only& state);

    /**
     * @brief Check if a single link polygon collides with obstacles.
     * 
     * @param link_polygon Link polygon to check
     * @return true if collision detected
     */
    bool check_link_collision(const ConvexPoly& link_polygon);

    // Obstacle grid for spatial queries
    ObstacleGrid obstacle_grid_;

    // Collision cache
    CollisionCache cache_;
    bool cache_enabled_;

    // All obstacles (for collision checking)
    std::vector<std::vector<std::array<double, 2>>> all_obstacles_;

    // Precomputed obstacle polygons
    std::vector<ConvexPoly> precomputed_obstacle_polys_;
};
