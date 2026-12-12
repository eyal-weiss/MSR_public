#pragma once

#include "obstacle.hpp"
#include <array>
#include <vector>
#include <limits>

/**
 * @brief Pre-computes obstacle-aware distances using a 2D visibility graph.
 *
 * Builds a visibility graph from buffered obstacle vertices and the goal position,
 * runs Dijkstra from the goal to pre-compute shortest obstacle-free path distances.
 * Provides a fast per-query distance_to_goal(x, y) that returns the shortest
 * obstacle-free path distance, which is always >= Euclidean distance (admissible).
 */
class ObstacleAwareDistance {
public:
    /**
     * @brief Construct and pre-compute the visibility graph + Dijkstra distances.
     *
     * @param obstacles List of obstacles in the environment
     * @param borders Environment borders [xmin, xmax, ymin, ymax]
     * @param clearance Environment clearance
     * @param robot_radius Maximum robot radius (rmax) for buffering
     * @param goal_x Goal x position
     * @param goal_y Goal y position
     */
    ObstacleAwareDistance(
        const ObstacleList& obstacles,
        const std::array<double, 4>& borders,
        double clearance,
        double robot_radius,
        double goal_x,
        double goal_y);

    /**
     * @brief Get the shortest obstacle-free path distance from (x, y) to the goal.
     *
     * Checks direct visibility to goal first (returns Euclidean distance).
     * Otherwise finds the minimum over all visible VG nodes of
     * euclidean(query, node) + node.dist_to_goal.
     * Falls back to Euclidean distance if nothing is visible.
     *
     * @param x Query x position
     * @param y Query y position
     * @return Shortest obstacle-free path distance to goal
     */
    double distance_to_goal(double x, double y) const;

    /**
     * @brief Reconstruct shortest path from (start_x, start_y) to goal.
     *
     * Uses the pre-computed Dijkstra predecessor tree to reconstruct the path.
     * Returns [start, vg_nodes..., goal] or empty if unreachable.
     *
     * @param start_x Start x position
     * @param start_y Start y position
     * @return Ordered list of 2D waypoints from start to goal
     */
    std::vector<std::array<double, 2>> get_shortest_path(double start_x, double start_y) const;

    /**
     * @brief Get shortest path with intermediate waypoints shifted to passage midpoints.
     *
     * Each VG vertex is shifted away from its obstacle toward the middle of the
     * nearest passage, giving the robot maximum clearance for maneuvering.
     *
     * @param start_x Start x position
     * @param start_y Start y position
     * @return Ordered list of 2D waypoints with clearance-shifted intermediate points
     */
    std::vector<std::array<double, 2>> get_clearance_shifted_path(double start_x, double start_y) const;

private:
    // Visibility graph nodes (buffered obstacle vertices + goal)
    std::vector<std::array<double, 2>> nodes_;
    int goal_node_idx_;

    // Pre-computed Dijkstra distances from goal to each VG node
    std::vector<double> dist_to_goal_;

    // Adjacency list: for each node, list of (neighbor_idx, edge_distance)
    std::vector<std::vector<std::pair<int, double>>> adjacency_;

    // Buffered obstacles for visibility checks
    std::vector<std::vector<std::array<double, 2>>> buffered_obstacles_;

    // Track which polygon and vertex index each node belongs to (-1 for goal)
    std::vector<int> node_polygon_id_;
    std::vector<int> node_vertex_idx_;

    /**
     * @brief Check if a line segment is visible (doesn't intersect any buffered obstacle).
     */
    bool is_visible(double x1, double y1, double x2, double y2) const;

    /**
     * @brief Check if two line segments intersect (proper intersection only).
     */
    static bool segments_intersect(
        double ax, double ay, double bx, double by,
        double cx, double cy, double dx, double dy);

    /**
     * @brief Compute Euclidean distance between two 2D points.
     */
    static double euclidean_dist(double x1, double y1, double x2, double y2);

    /**
     * @brief Run Dijkstra from goal node to compute dist_to_goal_ for all nodes.
     */
    void run_dijkstra();

    /**
     * @brief Cast ray from point in direction, find nearest intersection with any
     * buffered obstacle (excluding exclude_polygon_id) or workspace border.
     * @return Distance to nearest hit (or large value if no hit)
     */
    double ray_cast_clearance(double px, double py, double dx, double dy,
                              int exclude_polygon_id) const;

    /**
     * @brief Check if a point has clearance from all buffered obstacles.
     * @return true if the point is outside all buffered obstacle polygons
     */
    bool has_clearance(double x, double y) const;

    /**
     * @brief Apply iterative Laplacian smoothing to intermediate path points.
     *
     * Pulls each intermediate point toward the midpoint of its neighbors,
     * distributing turning effort evenly across segments. Start and goal are fixed.
     *
     * @param path The path to smooth (modified in place)
     * @param iterations Number of smoothing passes (default: 3)
     * @param alpha Smoothing strength per pass, 0..1 (default: 0.5)
     */
    void smooth_path(std::vector<std::array<double, 2>>& path,
                     int iterations = 3, double alpha = 0.5) const;

    // Dijkstra predecessor for path reconstruction (-1 = no predecessor)
    std::vector<int> predecessor_;

    // Workspace borders [xmin, xmax, ymin, ymax]
    std::array<double, 4> borders_;
};
