#pragma once

#include "obstacle.hpp"
#include <array>
#include <unordered_map>
#include <vector>

/**
 * @brief Hash function for std::pair<int, int>
 */
struct PairHash {
    template <class T1, class T2>
    std::size_t operator()(const std::pair<T1, T2>& p) const {
        auto h1 = std::hash<T1>{}(p.first);
        auto h2 = std::hash<T2>{}(p.second);
        return h1 ^ (h2 << 1);
    }
};

/**
 * @brief Obstacle grid for efficient spatial queries.
 *
 * The grid partitions space into cells, where each cell stores pointers to obstacles
 * that might intersect with objects of a given radius centered in that cell.
 *
 * Multiple grids are maintained, one for each radius level. When querying with radius R,
 * the appropriate grid is selected. If R exceeds the maximum radius, all obstacles are returned.
 */
class ObstacleGrid {
public:
    /**
     * @brief Constructor.
     *
     * @param min_robot_radius Minimum robot radius (contracted frustum)
     * @param max_robot_radius Maximum robot radius (extended frustum)
     * @param clearance Clearance around obstacles
     * @param borders Environment borders [xmin, xmax, ymin, ymax]
     * @param obstacles List of Obstacle objects
     */
    ObstacleGrid(
        double min_robot_radius,
        double max_robot_radius,
        double clearance,
        const std::array<double, 4>& borders,
        const ObstacleList& obstacles);

    /**
     * @brief Get obstacle indices near a given point with radius.
     *
     * @param key The xy coordinates of the query point
     * @param radius The radius of the object at that point
     * @return Vector of obstacle indices that might intersect with an object of given radius at key
     */
    std::vector<size_t> get_obstacle_indices(
        const std::array<double, 2>& key,
        double radius) const;

    /**
     * @brief Quick check if a position has any obstacles in its grid cell.
     *
     * This is used for fast collision detection - if no obstacles are in the cell,
     * we can immediately return "no collision" without SAT checks.
     *
     * @param key The xy coordinates of the query point
     * @param radius The radius of the object at that point
     * @return true if there are obstacles in the cell (collision possible), false if definitely free
     */
    bool has_obstacles_in_cell(
        const std::array<double, 2>& key,
        double radius) const;

    /**
     * @brief Get borders.
     */
    const double get_clearance() const { return clearance_; }
    std::array<double, 4> get_borders() const;

    /**
     * @brief Get original (unbuffered) Obstacle objects near a given point with radius.
     *
     * @param key The xy coordinates of the query point
     * @param radius The radius of the object at that point
     * @return Vector of original Obstacle objects that might intersect
     */
    ObstacleList get_original_obstacle_objects(
        const std::array<double, 2>& key,
        double radius) const;

    /**
     * @brief Get buffered Obstacle objects near a given point with radius.
     *
     * @param key The xy coordinates of the query point
     * @param radius The radius of the object at that point
     * @return Vector of buffered Obstacle objects (with clearance applied)
     */
    ObstacleList get_buffered_obstacle_objects(
        const std::array<double, 2>& key,
        double radius) const;

    /**
     * @brief Get all original obstacles as Obstacle objects.
     *
     * @return Reference to the list of all original obstacles
     */
    const ObstacleList& get_all_original_obstacles() const;

    /**
     * @brief Get all buffered obstacles as Obstacle objects.
     *
     * @return Reference to the list of all buffered obstacles
     */
    const ObstacleList& get_all_buffered_obstacles() const;

    /**
     * @brief return all obstacles buffered at a custom radius
     * @param radius The radius to buffer obstacles
     * @return List of obstacles buffered at the specified radius
     */
    ObstacleList get_all_buffered_obstacles(double radius) const;

private:
    std::vector<double> radii_for_collision_detection_;
    double clearance_;
    std::array<double, 4> borders_;

    // For each radius level, maintain a grid: map from (grid_x, grid_y) -> obstacle indices
    // Each grid cell stores indices into the obstacle lists
    std::vector<std::unordered_map<std::pair<int, int>, std::vector<size_t>, PairHash>> grids_;

    // Original obstacles (untouched, no clearance applied)
    // Indices correspond to buffered_obstacles_
    ObstacleList original_obstacles_;

    // Buffered obstacles (with clearance applied)
    // Indices correspond to original_obstacles_
    // These have caches for buffering at different radii
    ObstacleList buffered_obstacles_;

    /**
     * @brief Convert continuous coordinates to discrete grid cell coordinates
     * @param x X-coordinate
     * @param y Y-coordinate
     * @param cell_size Size of grid cells
     * @return Pair of grid cell coordinates (grid_x, grid_y)
     */
    std::pair<int, int> xy_to_grid_cell(double x, double y, double cell_size) const;

    /**
     * @brief Get axis-aligned bounding box for a polygon
     * @param polygon Polygon vertices
     * @return Array [minx, miny, maxx, maxy]
     */
    std::array<double, 4> get_bounds(const std::vector<std::array<double, 2>>& polygon) const;

    /**
     * @brief Check if a circle intersects with a polygon
     * @param cx Circle center x-coordinate
     * @param cy Circle center y-coordinate  
     * @param radius Circle radius
     * @param polygon Polygon vertices
     * @return true if circle intersects polygon, false otherwise
     */
    bool circle_intersects_polygon(double cx, double cy, double radius,
                                   const std::vector<std::array<double, 2>>& polygon) const;

    /**
     * @brief Add an obstacle to the appropriate grid cells
     * @param obstacle_idx Index of the obstacle in the obstacle lists
     * @param buffered_obstacle Clearance-buffered obstacle
     */
    void add_obstacle_to_grid(size_t obstacle_idx, const Obstacle& buffered_obstacle);
};
