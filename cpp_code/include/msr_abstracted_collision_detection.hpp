#pragma once

#include "msr_collision_detection.hpp"
#include "msr_kinematic_model.hpp"
#include <unordered_map>
#include <functional>
#include <random>

/**
 * @brief Abstracted collision detection for MSR robot using partial abstraction heuristic.
 *
 * This class extends MSRCollisionDetection to support partial abstraction,
 * where collision checking can be performed on a subset of robot links.
 *
 * @tparam RobotType The MSR robot type (MSR_Kinematic_Model or MSR_Dynamic_Model)
 */
template<typename RobotType = MSR_Kinematic_Model>
class MSRAbstractedCollisionDetection : public MSRCollisionDetection<RobotType> {
public:
    /**
     * @brief Constructor.
     *
     * @param obstacles List of obstacles in the environment
     * @param borders Environment boundaries [xmin, xmax, ymin, ymax]
     * @param clearance Minimum clearance distance from obstacles
     * @param num_links_to_check Number of links to check (0 = check all links)
     * @param check_end_effector Whether to always check the end effector
     * @param randomly_select_link Whether to randomly select which link to check
     * @param disable_link_selection_cache Whether to disable link selection caching
     * @param enable_collision_cache Whether to enable collision detection caching
     * @param reselect_links_every_call Whether to select new random links on every collision check
     * @param random_seed Random seed for RNG initialization (default: 42)
     */
    MSRAbstractedCollisionDetection(
        const ObstacleList& obstacles,
        const std::array<double, 4>& borders,
        double clearance = 5.0,
        int num_links_to_check = 0,
        bool check_end_effector = false,
        bool randomly_select_link = false,
        bool disable_link_selection_cache = false,
        bool enable_collision_cache = true,
        bool reselect_links_every_call = false,
        unsigned int random_seed = 42);

    /**
     * @brief Constructor from ObstacleGrid.
     *
     * @param obstacle_grid Pre-built obstacle grid
     * @param num_links_to_check Number of links to check (0 = check all links)
     * @param check_end_effector Whether to always check the end effector
     * @param randomly_select_link Whether to randomly select which link to check
     * @param disable_link_selection_cache Whether to disable link selection caching
     * @param enable_collision_cache Whether to enable collision detection caching
     * @param reselect_links_every_call Whether to select new random links on every collision check
     * @param random_seed Random seed for RNG initialization (default: 42)
     */
    MSRAbstractedCollisionDetection(
        const ObstacleGrid& obstacle_grid,
        int num_links_to_check = 0,
        bool check_end_effector = false,
        bool randomly_select_link = false,
        bool disable_link_selection_cache = false,
        bool enable_collision_cache = true,
        bool reselect_links_every_call = false,
        unsigned int random_seed = 42);

    /**
     * @brief Constructor from existing MSR collision detector.
     *
     * Shares the obstacle grid and cache from another collision detector.
     *
     * @tparam OtherRobotType The robot type of the source collision detector
     * @param other Existing MSR collision detector to copy data from
     * @param num_links_to_check Number of links to check (0 = check all links)
     * @param check_end_effector Whether to always check the end effector
     * @param randomly_select_link Whether to randomly select which link to check
     * @param disable_link_selection_cache Whether to disable link selection caching
     * @param enable_collision_cache Whether to enable collision detection caching
     * @param reselect_links_every_call Whether to select new random links on every collision check
     * @param random_seed Random seed for RNG initialization (default: 42)
     */
    template<typename OtherRobotType>
    MSRAbstractedCollisionDetection(
        const MSRCollisionDetection<OtherRobotType>& other,
        int num_links_to_check = 0,
        bool check_end_effector = false,
        bool randomly_select_link = false,
        bool disable_link_selection_cache = false,
        bool enable_collision_cache = true,
        bool reselect_links_every_call = false,
        unsigned int random_seed = 42);

    /**
     * @brief Check if robot state is in collision using abstracted collision detection.
     *
     * Uses partial abstraction to check only a subset of links.
     */
    bool collision_detection(RobotType& current_state,
                            RobotType* prev_state = nullptr) override;

    /**
     * @brief Check if a single state is in collision using abstracted collision detection.
     */
    bool is_state_in_collision(RobotType& state) override;

    /**
     * @brief Check if an edge between two states is in collision using abstracted collision detection.
     */
    bool check_edge_collision(RobotType& state1, RobotType& state2) override;

    /**
     * @brief Set the number of links to check.
     */
    void set_num_links_to_check(int num_links);

    /**
     * @brief Set whether to check the end effector.
     */
    void set_check_end_effector(bool check);

    /**
     * @brief Set whether to randomly select links.
     */
    void set_randomly_select_link(bool random);

    /**
     * @brief Get the number of links being checked.
     */
    int get_num_links_to_check() const { return num_links_to_check_; }

    /**
     * @brief Get whether end effector is being checked.
     */
    bool get_check_end_effector() const { return check_end_effector_; }

    /**
     * @brief Get whether links are randomly selected.
     */
    bool get_randomly_select_link() const { return randomly_select_link_; }

    /**
     * @brief Get link selection cache statistics.
     */
    struct LinkSelectionCacheStats {
        size_t link_selection_hits = 0;
        size_t link_selection_misses = 0;
    };

    LinkSelectionCacheStats get_link_selection_cache_stats() const;
    void reset_link_selection_cache_stats();

    /**
     * @brief Start a new query - selects links once and reuses them throughout the query.
     * 
     * Call this before running a heuristic search. The first collision check will
     * select links, and subsequent checks in the same query will reuse those links.
     */
    void start_query();

    /**
     * @brief End the current query and clear cached links.
     * 
     * Call this after completing a heuristic search.
     */
    void end_query();

    /**
     * @brief Initialize link selection for a query and print the selected links.
     * 
     * This explicitly selects links before planning starts (not lazy) and prints
     * which links were selected for debugging purposes.
     * 
     * @param state A representative robot state to use for link selection
     */
    void initialize_links_for_query(const RobotType& state);

private:
    /**
     * @brief Select which links to check for collision.
     *
     * @param state The robot state
     * @return Vector of link indices to check
     */
    std::vector<int> select_links_to_check(const RobotType& state);

    /**
     * @brief Check collision for selected links only.
     *
     * @param state The robot state
     * @param link_indices Indices of links to check
     * @return true if any selected link is in collision
     */
    bool check_selected_links(RobotType& state, const std::vector<int>& link_indices);

    /**
     * @brief Compute hash for a robot state (for deterministic random selection).
     */
    size_t compute_state_hash(const RobotType& state) const;

    int num_links_to_check_;      // Number of links to check (0 = all)
    bool check_end_effector_;     // Whether to always check end effector
    bool randomly_select_link_;   // Whether to randomly select links
    bool disable_link_selection_cache_;  // Whether to disable link selection caching
    bool reselect_links_every_call_;  // Whether to select new random links on every call

    // Link selection cache (for deterministic selection)
    std::unordered_map<size_t, std::vector<int>> link_selection_cache_;  // state_hash -> selected_links

    // Cache statistics
    mutable size_t link_selection_hits_ = 0;
    mutable size_t link_selection_misses_ = 0;

    // Query-based link caching (select once per query, reuse throughout)
    mutable size_t current_query_id_ = 0;  // Incremented each time start_query() is called
    mutable size_t last_selected_query_id_ = 0;  // Query ID when links were last selected
    mutable std::vector<int> query_cached_links_;  // Links selected for current query
    
    // Random number generator for efficient random selection (when reselect_links_every_call_ is true)
    mutable std::mt19937 rng_;
};
