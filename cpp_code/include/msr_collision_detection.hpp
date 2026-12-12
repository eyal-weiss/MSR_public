#pragma once

#include "collision_detection.hpp"
#include "msr_kinematic_model.hpp"

/**
 * @brief Main collision detection class for MSR robot.
 * 
 * @tparam RobotType The MSR robot type (MSR_Kinematic_Model or MSR_Dynamic_Model)
 */
template<typename RobotType = MSR_Kinematic_Model>
class MSRCollisionDetection : public ICollisionDetection<RobotType> {
public:
    /**
     * @brief Constructor from obstacles, borders, and clearance.
     */
    MSRCollisionDetection(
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
    MSRCollisionDetection(
        const ObstacleGrid& obstacle_grid,
        bool enable_cache = true);

    /**
     * @brief Constructor from existing collision detector.
     * 
     * Shares the obstacle grid and cache from another collision detector.
     * 
     * @tparam OtherRobotType The robot type of the source collision detector
     * @param other Existing collision detector to copy data from
     * @param enable_cache Whether to enable collision caching (overrides other's setting)
     */
    template<typename OtherRobotType>
    MSRCollisionDetection(const MSRCollisionDetection<OtherRobotType>& other, bool enable_cache = true);

    /**
     * @brief Check if robot state is in collision.
     */
    bool collision_detection(RobotType& current_state,
                            RobotType* prev_state = nullptr) override;

    /**
     * @brief Check if a single state is in collision.
     */
    bool is_state_in_collision(RobotType& state) override;

    /**
     * @brief Check if a state is in collision, only checking links from start_link onward.
     *
     * Used for incremental collision detection: when a B/E action changes link k,
     * links 0..k-1 retain their parent's positions (already validated), so only
     * links k..N-1 need checking. Cache behavior is identical to full check.
     */
    bool is_state_in_collision_from_link(RobotType& state, int start_link);

    /**
     * @brief Check if an edge between two states is in collision.
     */
    bool check_edge_collision(RobotType& state1, RobotType& state2) override;

    /**
     * @brief Check edge collision with known changed-link index.
     *
     * Skips endpoint state checks (caller guarantees both are collision-free)
     * and the diff-search loop (caller provides the changed link directly).
     * Still uses edge cache for deduplication.
     */
    bool check_edge_collision_from_link(RobotType& state1, RobotType& state2, int first_diff_index);

    /**
     * @brief Check cache.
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
     * @brief Get all obstacles (for sharing with other collision detectors).
     */
    const std::vector<std::vector<std::array<double, 2>>>& get_all_obstacles() const { return all_obstacles_; }

    /**
     * @brief Enable or disable collision caching.
     */
    void set_cache_enabled(bool enabled) { cache_enabled_ = enabled; }

    /**
     * @brief Check if caching is enabled.
     */
    bool is_cache_enabled() const { return cache_enabled_; }

    /**
     * @brief Mark this collision detector as abstracted (only checks subset of robot).
     * Abstracted detectors can cache collision results but not non-collision results.
     */
    void set_is_abstracted(bool abstracted) { is_abstracted_ = abstracted; }

    /**
     * @brief Check if this is an abstracted collision detector.
     */
    bool is_abstracted() const { return is_abstracted_; }

    /**
     * @brief Get the shared cache (for sharing between collision detectors).
     */
    std::shared_ptr<CollisionCache> get_shared_cache() { return cache_; }

protected:
    /**
     * @brief Get obstacle grid (for sharing with other collision detectors).
     */
    const ObstacleGrid* get_obstacle_grid() const override { return obstacle_grid_.get(); }

    /**
     * @brief Get precomputed obstacle polygons (for sharing with other collision detectors).
     */
    const std::vector<ConvexPoly>& get_precomputed_obstacle_polys() const override { return precomputed_obstacle_polys_; }

protected:
    // Allow other template instantiations to access protected members
    template<typename> friend class MSRCollisionDetection;
    template<typename> friend class MSRAbstractedCollisionDetection;

    std::unique_ptr<ObstacleGrid> obstacle_grid_;
    std::shared_ptr<CollisionCache> cache_;  // Shared cache for collision detection
    bool cache_enabled_;  // Whether to use collision caching
    bool is_abstracted_;  // Whether this is an abstracted collision detector (can only cache collisions, not non-collisions)

    // Precomputed obstacle polygons for fast collision checking
    std::vector<ConvexPoly> precomputed_obstacle_polys_;
    std::vector<std::vector<std::array<double, 2>>> all_obstacles_;  // Store original 2D obstacles
};
