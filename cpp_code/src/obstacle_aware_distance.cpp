#include "obstacle_aware_distance.hpp"
#include <cmath>
#include <queue>
#include <algorithm>
#include <iostream>

ObstacleAwareDistance::ObstacleAwareDistance(
    const ObstacleList& obstacles,
    const std::array<double, 4>& borders,
    double clearance,
    double robot_radius,
    double goal_x,
    double goal_y)
{
    double buffer_radius = robot_radius + clearance;
    borders_ = borders;

    // Step 1: Buffer obstacles and extract vertices as VG nodes.
    // Track which polygon and vertex index each node belongs to.
    for (size_t obs_idx = 0; obs_idx < obstacles.size(); ++obs_idx) {
        const auto& buffered_verts = obstacles[obs_idx].getBufferedVertices(buffer_radius);
        buffered_obstacles_.push_back(buffered_verts);

        for (size_t v_idx = 0; v_idx < buffered_verts.size(); ++v_idx) {
            nodes_.push_back(buffered_verts[v_idx]);
            node_polygon_id_.push_back(static_cast<int>(obs_idx));
            node_vertex_idx_.push_back(static_cast<int>(v_idx));
        }
    }

    // Add goal as the last node (polygon_id = -1 means not part of any polygon)
    goal_node_idx_ = static_cast<int>(nodes_.size());
    nodes_.push_back({goal_x, goal_y});
    node_polygon_id_.push_back(-1);
    node_vertex_idx_.push_back(-1);

    int n = static_cast<int>(nodes_.size());

    std::cout << "  - ObstacleAwareDistance: " << n << " VG nodes ("
              << (n - 1) << " obstacle vertices + goal)" << std::endl;

    // Step 2: Build visibility graph
    adjacency_.resize(n);

    int edge_count = 0;
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            // For vertices of the same polygon, only connect adjacent vertices.
            // Non-adjacent vertices of the same polygon have diagonals that pass
            // through the polygon interior.
            if (node_polygon_id_[i] >= 0 && node_polygon_id_[i] == node_polygon_id_[j]) {
                int poly_id = node_polygon_id_[i];
                int nv = static_cast<int>(buffered_obstacles_[poly_id].size());
                int vi = node_vertex_idx_[i];
                int vj = node_vertex_idx_[j];
                int diff = std::abs(vi - vj);
                bool adjacent = (diff == 1) || (diff == nv - 1);
                if (!adjacent) continue;
            }

            if (is_visible(nodes_[i][0], nodes_[i][1], nodes_[j][0], nodes_[j][1])) {
                double d = euclidean_dist(nodes_[i][0], nodes_[i][1], nodes_[j][0], nodes_[j][1]);
                adjacency_[i].push_back({j, d});
                adjacency_[j].push_back({i, d});
                edge_count++;
            }
        }
    }

    std::cout << "  - ObstacleAwareDistance: " << edge_count << " visibility edges" << std::endl;

    // Step 3: Run Dijkstra from goal
    run_dijkstra();

    // Print reachability info
    int reachable = 0;
    for (int i = 0; i < n; ++i) {
        if (dist_to_goal_[i] < 1e18) reachable++;
    }
    std::cout << "  - ObstacleAwareDistance: " << reachable << "/" << n
              << " nodes reachable from goal, initialized successfully" << std::endl;
}

double ObstacleAwareDistance::distance_to_goal(double x, double y) const {
    double goal_x = nodes_[goal_node_idx_][0];
    double goal_y = nodes_[goal_node_idx_][1];
    double direct_dist = euclidean_dist(x, y, goal_x, goal_y);

    // Check direct visibility to goal
    if (is_visible(x, y, goal_x, goal_y)) {
        return direct_dist;
    }

    // Find shortest obstacle-free path via VG nodes.
    // This will be >= Euclidean distance (the path goes around obstacles).
    double best = 1e18;

    int n = static_cast<int>(nodes_.size());
    for (int i = 0; i < n; ++i) {
        if (dist_to_goal_[i] >= 1e18) continue;  // Node not reachable from goal

        if (is_visible(x, y, nodes_[i][0], nodes_[i][1])) {
            double d = euclidean_dist(x, y, nodes_[i][0], nodes_[i][1]) + dist_to_goal_[i];
            if (d < best) {
                best = d;
            }
        }
    }

    // Fallback to Euclidean if no VG node is visible (shouldn't normally happen)
    if (best >= 1e18) {
        return direct_dist;
    }
    return best;
}

bool ObstacleAwareDistance::is_visible(double x1, double y1, double x2, double y2) const {
    for (const auto& poly : buffered_obstacles_) {
        int nv = static_cast<int>(poly.size());
        for (int i = 0; i < nv; ++i) {
            int j = (i + 1) % nv;
            if (segments_intersect(x1, y1, x2, y2,
                                   poly[i][0], poly[i][1],
                                   poly[j][0], poly[j][1])) {
                return false;
            }
        }
    }
    return true;
}

bool ObstacleAwareDistance::segments_intersect(
    double ax, double ay, double bx, double by,
    double cx, double cy, double dx, double dy)
{
    // Cross product helper: (b-a) x (c-a)
    auto cross = [](double ax, double ay, double bx, double by, double cx, double cy) -> double {
        return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    };

    double d1 = cross(cx, cy, dx, dy, ax, ay);
    double d2 = cross(cx, cy, dx, dy, bx, by);
    double d3 = cross(ax, ay, bx, by, cx, cy);
    double d4 = cross(ax, ay, bx, by, dx, dy);

    if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
        ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) {
        return true;
    }

    // Skip collinear/touching cases — treat as non-intersecting
    // This is appropriate for visibility graphs where we want to allow
    // paths along obstacle edges
    return false;
}

double ObstacleAwareDistance::euclidean_dist(double x1, double y1, double x2, double y2) {
    double dx = x2 - x1;
    double dy = y2 - y1;
    return std::sqrt(dx * dx + dy * dy);
}

void ObstacleAwareDistance::run_dijkstra() {
    int n = static_cast<int>(nodes_.size());
    dist_to_goal_.assign(n, 1e18);
    predecessor_.assign(n, -1);
    dist_to_goal_[goal_node_idx_] = 0.0;

    // Min-heap: (distance, node_index)
    using PQEntry = std::pair<double, int>;
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> pq;
    pq.push({0.0, goal_node_idx_});

    while (!pq.empty()) {
        auto [d, u] = pq.top();
        pq.pop();

        if (d > dist_to_goal_[u]) continue;

        for (auto [v, w] : adjacency_[u]) {
            double new_dist = d + w;
            if (new_dist < dist_to_goal_[v]) {
                dist_to_goal_[v] = new_dist;
                predecessor_[v] = u;
                pq.push({new_dist, v});
            }
        }
    }
}

std::vector<std::array<double, 2>> ObstacleAwareDistance::get_shortest_path(
    double start_x, double start_y) const
{
    double goal_x = nodes_[goal_node_idx_][0];
    double goal_y = nodes_[goal_node_idx_][1];

    // If start can see goal directly, return direct path
    if (is_visible(start_x, start_y, goal_x, goal_y)) {
        return {{start_x, start_y}, {goal_x, goal_y}};
    }

    // Find the best visible VG node from start (same logic as distance_to_goal)
    int best_node = -1;
    double best_dist = 1e18;
    int n = static_cast<int>(nodes_.size());

    for (int i = 0; i < n; ++i) {
        if (dist_to_goal_[i] >= 1e18) continue;
        if (is_visible(start_x, start_y, nodes_[i][0], nodes_[i][1])) {
            double d = euclidean_dist(start_x, start_y, nodes_[i][0], nodes_[i][1]) + dist_to_goal_[i];
            if (d < best_dist) {
                best_dist = d;
                best_node = i;
            }
        }
    }

    if (best_node < 0) {
        return {};  // Unreachable
    }

    // Reconstruct path from best_node to goal using predecessor chain
    std::vector<int> path_indices;
    int current = best_node;
    while (current != -1 && current != goal_node_idx_) {
        path_indices.push_back(current);
        current = predecessor_[current];
    }
    path_indices.push_back(goal_node_idx_);

    // Build result: start + VG nodes + goal
    std::vector<std::array<double, 2>> result;
    result.push_back({start_x, start_y});
    for (int idx : path_indices) {
        result.push_back(nodes_[idx]);
    }

    return result;
}

double ObstacleAwareDistance::ray_cast_clearance(
    double px, double py, double dx, double dy,
    int exclude_polygon_id) const
{
    double best_t = 1e18;

    // Check ray against all edges of all buffered obstacles (except excluded)
    for (size_t poly_idx = 0; poly_idx < buffered_obstacles_.size(); ++poly_idx) {
        if (static_cast<int>(poly_idx) == exclude_polygon_id) continue;

        const auto& poly = buffered_obstacles_[poly_idx];
        int nv = static_cast<int>(poly.size());
        for (int i = 0; i < nv; ++i) {
            int j = (i + 1) % nv;
            // Ray: P + t*D, t >= 0
            // Segment: A + s*(B-A), s in [0,1]
            double ex = poly[j][0] - poly[i][0];
            double ey = poly[j][1] - poly[i][1];

            double denom = dx * ey - dy * ex;
            if (std::abs(denom) < 1e-12) continue;  // Parallel

            double t = ((poly[i][0] - px) * ey - (poly[i][1] - py) * ex) / denom;
            double s = ((poly[i][0] - px) * dy - (poly[i][1] - py) * dx) / denom;

            if (t > 1e-6 && s >= 0.0 && s <= 1.0) {
                if (t < best_t) best_t = t;
            }
        }
    }

    // Check ray against 4 workspace border edges
    // borders_ = [xmin, xmax, ymin, ymax]
    double xmin = borders_[0], xmax = borders_[1];
    double ymin = borders_[2], ymax = borders_[3];

    // Border edges: left (xmin), right (xmax), bottom (ymin), top (ymax)
    struct BorderEdge { double ax, ay, bx, by; };
    BorderEdge border_edges[4] = {
        {xmin, ymin, xmin, ymax},  // Left
        {xmax, ymin, xmax, ymax},  // Right
        {xmin, ymin, xmax, ymin},  // Bottom
        {xmin, ymax, xmax, ymax},  // Top
    };

    for (const auto& edge : border_edges) {
        double ex = edge.bx - edge.ax;
        double ey = edge.by - edge.ay;
        double denom = dx * ey - dy * ex;
        if (std::abs(denom) < 1e-12) continue;

        double t = ((edge.ax - px) * ey - (edge.ay - py) * ex) / denom;
        double s = ((edge.ax - px) * dy - (edge.ay - py) * dx) / denom;

        if (t > 1e-6 && s >= 0.0 && s <= 1.0) {
            if (t < best_t) best_t = t;
        }
    }

    // Convert parametric t to distance
    double ray_len = std::sqrt(dx * dx + dy * dy);
    return best_t * ray_len;
}

std::vector<std::array<double, 2>> ObstacleAwareDistance::get_clearance_shifted_path(
    double start_x, double start_y) const
{
    auto raw_path = get_shortest_path(start_x, start_y);

    if (raw_path.size() <= 2) {
        // Direct visibility or unreachable — no intermediate points to shift
        return raw_path;
    }

    std::vector<std::array<double, 2>> shifted_path;
    shifted_path.push_back(raw_path[0]);  // Start

    // Shift each intermediate VG vertex (indices 1..N-2)
    for (size_t i = 1; i < raw_path.size() - 1; ++i) {
        double vx = raw_path[i][0];
        double vy = raw_path[i][1];

        // Find which polygon this VG node belongs to
        int polygon_id = -1;
        for (size_t ni = 0; ni < nodes_.size(); ++ni) {
            if (std::abs(nodes_[ni][0] - vx) < 1e-6 && std::abs(nodes_[ni][1] - vy) < 1e-6) {
                polygon_id = node_polygon_id_[ni];
                break;
            }
        }

        if (polygon_id < 0 || polygon_id >= static_cast<int>(buffered_obstacles_.size())) {
            // Not an obstacle vertex (shouldn't happen for intermediate points)
            shifted_path.push_back(raw_path[i]);
            continue;
        }

        // Compute obstacle centroid
        const auto& poly = buffered_obstacles_[polygon_id];
        double cx = 0, cy = 0;
        for (const auto& v : poly) {
            cx += v[0];
            cy += v[1];
        }
        cx /= poly.size();
        cy /= poly.size();

        // Outward direction: from centroid toward vertex
        double out_dx = vx - cx;
        double out_dy = vy - cy;
        double out_len = std::sqrt(out_dx * out_dx + out_dy * out_dy);
        if (out_len < 1e-10) {
            shifted_path.push_back(raw_path[i]);
            continue;
        }
        out_dx /= out_len;
        out_dy /= out_len;

        // Cast ray outward to find nearest obstacle/border
        double hit_dist = ray_cast_clearance(vx, vy, out_dx, out_dy, polygon_id);

        // Shift to passage midpoint
        double shift = hit_dist / 2.0;

        // Try shifting, with fallback to smaller shifts if not visible
        const auto& prev_pt = shifted_path.back();
        const auto& next_pt = raw_path[i + 1];

        bool shifted_ok = false;
        for (int attempt = 0; attempt < 5; ++attempt) {
            double sx = vx + shift * out_dx;
            double sy = vy + shift * out_dy;

            // Verify visibility from prev and next path points
            if (is_visible(prev_pt[0], prev_pt[1], sx, sy) &&
                is_visible(sx, sy, next_pt[0], next_pt[1])) {
                shifted_path.push_back({sx, sy});
                std::cout << "  [Subgoal] VG vertex (" << vx << ", " << vy
                          << ") shifted by " << shift << " to (" << sx << ", " << sy
                          << ") [passage width=" << hit_dist << "]" << std::endl;
                shifted_ok = true;
                break;
            }
            shift /= 2.0;  // Halve the shift and retry
        }

        if (!shifted_ok) {
            // Fallback: use original VG vertex
            shifted_path.push_back(raw_path[i]);
            std::cout << "  [Subgoal] VG vertex (" << vx << ", " << vy
                      << ") kept at original position (shift failed visibility)" << std::endl;
        }
    }

    shifted_path.push_back(raw_path.back());  // Goal

    // Apply Laplacian smoothing to distribute turning effort evenly
    if (shifted_path.size() > 2) {
        smooth_path(shifted_path);
    }

    return shifted_path;
}

bool ObstacleAwareDistance::has_clearance(double x, double y) const {
    // Point-in-polygon test for each buffered obstacle using ray casting
    for (const auto& poly : buffered_obstacles_) {
        int n = static_cast<int>(poly.size());
        bool inside = false;
        for (int i = 0, j = n - 1; i < n; j = i++) {
            double yi = poly[i][1], yj = poly[j][1];
            double xi = poly[i][0], xj = poly[j][0];
            if (((yi > y) != (yj > y)) &&
                (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) {
                inside = !inside;
            }
        }
        if (inside) return false;
    }
    return true;
}

void ObstacleAwareDistance::smooth_path(std::vector<std::array<double, 2>>& path,
                                        int iterations, double alpha) const {
    if (path.size() <= 2) return;  // Nothing to smooth

    for (int iter = 0; iter < iterations; ++iter) {
        // Smooth each intermediate point (skip first=start and last=goal)
        for (size_t i = 1; i < path.size() - 1; ++i) {
            double mid_x = (path[i - 1][0] + path[i + 1][0]) / 2.0;
            double mid_y = (path[i - 1][1] + path[i + 1][1]) / 2.0;

            double new_x = (1.0 - alpha) * path[i][0] + alpha * mid_x;
            double new_y = (1.0 - alpha) * path[i][1] + alpha * mid_y;

            // Verify: clearance from obstacles + visibility from both neighbors
            if (has_clearance(new_x, new_y) &&
                is_visible(path[i - 1][0], path[i - 1][1], new_x, new_y) &&
                is_visible(new_x, new_y, path[i + 1][0], path[i + 1][1])) {
                path[i] = {new_x, new_y};
            }
            // If check fails, keep the point unchanged for this iteration
        }
    }
}
