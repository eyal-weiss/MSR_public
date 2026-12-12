#include "collision_detection.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

// Default values for cache control flags
bool DEFAULT_CHECK_CACHE_BEFORE_COLLISION_CHECK = true;
bool DEFAULT_SAVE_TO_CACHE = true;

// ============================================================================
// CollisionCache Implementation
// ============================================================================

CollisionCache::CollisionCache() : root_(std::make_unique<CollisionTrieNode>()) {}

CollisionTrieNode* CollisionCache::get_node(const std::vector<std::string>& seq) {
    auto* node = root_.get();
    for (const auto& symbol : seq) {
        auto it = node->children.find(symbol);
        if (it == node->children.end()) {
            return nullptr;
        }
        node = it->second.get();
    }
    return node;
}

std::optional<bool> CollisionCache::check_state(const std::vector<std::string>& seq) {
    auto* node = root_.get();
    for (const auto& symbol : seq) {
        auto it = node->children.find(symbol);
        if (it == node->children.end()) {
            state_misses_++;
            return std::nullopt;
        }
        node = it->second.get();
        // OPTIMIZATION FIX: Check for collision at intermediate nodes
        // This allows early detection of collision states
        // BUT we should NOT return false for collision-free prefixes
        // as the full state might still be in collision
        if (node->is_collision.has_value() && node->is_collision.value()) {
            state_hits_++;
            return true;
        }
    }
    // Only check the final node for the complete state
    if (node->is_collision.has_value()) {
        state_hits_++;
        return node->is_collision.value();
    }
    state_misses_++;
    return std::nullopt;
}

std::pair<std::vector<std::string>, std::vector<std::string>>
CollisionCache::normalize_edge(const std::vector<std::string>& seq1, const std::vector<std::string>& seq2) {
    // Avoid unnecessary copies by comparing and returning in one step
    if (seq1 <= seq2) {
        return {seq1, seq2};
    } else {
        return {seq2, seq1};
    }
}

std::optional<bool> CollisionCache::check_edge(const std::vector<std::string>& seq1,
                                                const std::vector<std::string>& seq2) {
    auto key = normalize_edge(seq1, seq2);
    auto it = edge_cache_.find(key);
    if (it != edge_cache_.end()) {
        edge_hits_++;
        return it->second;
    }
    edge_misses_++;
    return std::nullopt;
}

std::optional<bool> CollisionCache::check_cache(const std::vector<std::string>& seq1,
                                                const std::vector<std::string>& seq2) {
    auto state1 = check_state(seq1);
    if (state1.has_value() && state1.value()) {
        return true;
    }
    auto state2 = check_state(seq2);
    if (state2.has_value() && state2.value()) {
        return true;
    }
    auto edge = check_edge(seq1, seq2);
    if (edge.has_value()) {
        return edge.value();
    }
    return std::nullopt;  // FIX: Return nullopt when nothing found in cache, not false!
}

void CollisionCache::set_collision(const std::vector<std::string>& seq, bool is_collision) {
    auto* node = root_.get();
    for (const auto& symbol : seq) {
        auto it = node->children.find(symbol);
        if (it == node->children.end()) {
            // Insert new node and get pointer
            auto [iter, inserted] = node->children.emplace(symbol, std::make_unique<CollisionTrieNode>());
            node = iter->second.get();
        } else {
            node = it->second.get();
        }
    }
    // Track if this is a new entry
    if (!node->is_end_of_word) {
        state_cache_size_++;
    }
    node->is_end_of_word = true;
    node->is_collision = is_collision;
}

void CollisionCache::set_edge(const std::vector<std::string>& seq1,
                              const std::vector<std::string>& seq2,
                              bool is_collision) {
    auto key = normalize_edge(seq1, seq2);
    edge_cache_[key] = is_collision;
}

CollisionCache::CacheStats CollisionCache::get_stats() const {
    CacheStats stats;
    stats.state_hits = state_hits_;
    stats.state_misses = state_misses_;
    stats.edge_hits = edge_hits_;
    stats.edge_misses = edge_misses_;
    stats.state_cache_size = state_cache_size_;  // O(1) access
    stats.edge_cache_size = edge_cache_.size();
    return stats;
}

void CollisionCache::reset_stats() {
    state_hits_ = 0;
    state_misses_ = 0;
    edge_hits_ = 0;
    edge_misses_ = 0;
}

// ============================================================================
// Shared Utility Functions
// ============================================================================

namespace CollisionUtils {

std::vector<std::array<double, 3>> vertices_rotation_translation(
    const std::vector<std::array<double, 3>>& vertices,
    const std::array<double, 3>& translation,
    double rotation) {

    double cos_theta = std::cos(rotation);
    double sin_theta = std::sin(rotation);

    std::vector<std::array<double, 3>> result;
    result.reserve(vertices.size());  // OPTIMIZATION: Reserve capacity
    for (const auto& v : vertices) {
        double x_rot = cos_theta * v[0] - sin_theta * v[1];
        double y_rot = sin_theta * v[0] + cos_theta * v[1];

        result.push_back({
            x_rot + translation[0],
            y_rot + translation[1],
            v[2] + translation[2]
        });
    }

    return result;
}

std::vector<std::array<double, 2>> buffer_polygon(
    const std::vector<std::array<double, 2>>& polygon,
    double radius) {

    if (polygon.size() < 3 || radius <= 0.0) {
        return polygon;
    }

    // Buffering using angle bisectors: move each vertex along the angle bisector
    // direction such that the perpendicular distance from each adjacent edge is exactly radius

    // Remove duplicate closing vertex if present (common in polygon representations)
    std::vector<std::array<double, 2>> clean_polygon = polygon;
    size_t n = clean_polygon.size();

    // Check if last vertex duplicates the first (closing vertex)
    if (n > 3) {
        double dx = clean_polygon[n-1][0] - clean_polygon[0][0];
        double dy = clean_polygon[n-1][1] - clean_polygon[0][1];
        double dist = std::sqrt(dx * dx + dy * dy);

        if (dist < 1e-10) {
            clean_polygon.pop_back();
            n = clean_polygon.size();
        }
    }

    // Detect polygon orientation using signed area
    // Positive area = CCW, Negative area = CW
    double signed_area = 0.0;
    for (size_t i = 0; i < n; ++i) {
        size_t j = (i + 1) % n;
        signed_area += clean_polygon[i][0] * clean_polygon[j][1];
        signed_area -= clean_polygon[j][0] * clean_polygon[i][1];
    }
    bool is_ccw = (signed_area > 0.0);

    std::vector<std::array<double, 2>> buffered;
    buffered.reserve(n);

    for (size_t i = 0; i < n; ++i) {
        // Get the three vertices: previous, current, next
        size_t prev_idx = (i + n - 1) % n;
        size_t next_idx = (i + 1) % n;

        const auto& v_prev = clean_polygon[prev_idx];
        const auto& v_curr = clean_polygon[i];
        const auto& v_next = clean_polygon[next_idx];

        // Edge vectors (incoming and outgoing from current vertex)
        double e1_x = v_curr[0] - v_prev[0];
        double e1_y = v_curr[1] - v_prev[1];
        double e1_len = std::sqrt(e1_x * e1_x + e1_y * e1_y);

        double e2_x = v_next[0] - v_curr[0];
        double e2_y = v_next[1] - v_curr[1];
        double e2_len = std::sqrt(e2_x * e2_x + e2_y * e2_y);

        // Handle degenerate edges
        if (e1_len < 1e-10 || e2_len < 1e-10) {
            buffered.push_back(v_curr);
            continue;
        }

        // Normalize edge vectors
        e1_x /= e1_len;
        e1_y /= e1_len;
        e2_x /= e2_len;
        e2_y /= e2_len;

        // Outward normals for each edge (perpendicular, pointing outward from polygon)
        // For CCW polygon, rotate edge 90° clockwise: (x,y) -> (y,-x)
        // For CW polygon, rotate edge 90° counter-clockwise: (x,y) -> (-y,x)
        double n1_x, n1_y, n2_x, n2_y;
        if (is_ccw) {
            n1_x = e1_y;
            n1_y = -e1_x;
            n2_x = e2_y;
            n2_y = -e2_x;
        } else {
            n1_x = -e1_y;
            n1_y = e1_x;
            n2_x = -e2_y;
            n2_y = e2_x;
        }

        // Angle bisector direction (average of the two outward normals)
        double bisector_x = n1_x + n2_x;
        double bisector_y = n1_y + n2_y;
        double bisector_len = std::sqrt(bisector_x * bisector_x + bisector_y * bisector_y);

        // Handle degenerate case (opposite normals, e.g., 180° angle)
        if (bisector_len < 1e-10) {
            // Use the outward perpendicular to the edge direction
            if (is_ccw) {
                bisector_x = e1_y;
                bisector_y = -e1_x;
            } else {
                bisector_x = -e1_y;
                bisector_y = e1_x;
            }
            bisector_len = 1.0;
        }

        // Normalize bisector
        bisector_x /= bisector_len;
        bisector_y /= bisector_len;

        // Calculate the offset distance along the bisector
        // The perpendicular distance from the edge should be radius
        // offset_distance = radius / sin(half_angle)
        // where sin(half_angle) = |bisector · normal| for normalized vectors

        // Dot product of bisector with one of the normals
        double dot = bisector_x * n1_x + bisector_y * n1_y;

        // Avoid division by very small numbers
        if (std::abs(dot) < 1e-10) {
            dot = 1e-10;
        }

        double offset_distance = radius / dot;

        // Move vertex along bisector
        buffered.push_back({
            v_curr[0] + bisector_x * offset_distance,
            v_curr[1] + bisector_y * offset_distance
        });
    }

    return buffered;
}

std::vector<std::array<double, 2>> create_circle_polygon(
    const std::array<double, 2>& center,
    double radius,
    int num_segments) {

    if (num_segments < 3) {
        num_segments = 3;  // Minimum is a triangle
    }

    std::vector<std::array<double, 2>> vertices;
    vertices.reserve(num_segments);

    // Create vertices around the circle
    for (int i = 0; i < num_segments; ++i) {
        double angle = 2.0 * M_PI * i / num_segments;
        double x = center[0] + radius * std::cos(angle);
        double y = center[1] + radius * std::sin(angle);
        vertices.push_back({x, y});
    }

    return vertices;
}

/**
 * @brief Create a rectangular polygon from two poses (swept volume for edge collision)
 *
 * Creates a rectangle that represents the swept volume between two positions,
 * with width equal to 2*radius. The rectangle is oriented along the line
 * connecting the two positions.
 *
 * @param pos1 First position [x, y]
 * @param pos2 Second position [x, y]
 * @param radius Half-width of the rectangle
 * @return Rectangle vertices in CCW order
 */
std::vector<std::array<double, 2>> create_swept_rectangle(
    const std::array<double, 2>& pos1,
    const std::array<double, 2>& pos2,
    double radius) {

    // Calculate direction vector
    double dx = pos2[0] - pos1[0];
    double dy = pos2[1] - pos1[1];
    double distance = std::sqrt(dx * dx + dy * dy);

    // If points are too close, return a circle approximation at pos1
    if (distance < 1e-10) {
        return create_circle_polygon(pos1, radius, 32);
    }

    // Normalize direction
    double nx = dx / distance;
    double ny = dy / distance;

    // Perpendicular vector (rotate 90 degrees)
    double px = -ny;
    double py = nx;

    // Create rectangle vertices (CCW order)
    std::vector<std::array<double, 2>> vertices;
    vertices.reserve(4);

    // Bottom-left (from pos1 perspective)
    vertices.push_back({pos1[0] + px * radius, pos1[1] + py * radius});
    // Bottom-right
    vertices.push_back({pos2[0] + px * radius, pos2[1] + py * radius});
    // Top-right
    vertices.push_back({pos2[0] - px * radius, pos2[1] - py * radius});
    // Top-left
    vertices.push_back({pos1[0] - px * radius, pos1[1] - py * radius});

    return vertices;
}

/**
 * @brief Check if a circle intersects with a convex polygon (efficient method).
 *
 * Uses proper geometric test without creating a polygon approximation of the circle.
 * Algorithm:
 * 1. Check if circle center is inside polygon
 * 2. Check if circle intersects any edge of the polygon
 *
 * @param center Circle center [x, y]
 * @param radius Circle radius
 * @param polygon Convex polygon (precomputed with ConvexPoly)
 * @return true if circle intersects polygon, false otherwise
 */
bool circle_intersects_polygon(
    const std::array<double, 2>& center,
    double radius,
    const ConvexPoly& polygon) {

    // Quick AABB check first
    if (center[0] + radius < polygon.aabb[0] || center[0] - radius > polygon.aabb[2] ||
        center[1] + radius < polygon.aabb[1] || center[1] - radius > polygon.aabb[3]) {
        return false;
    }

    // Check if circle center is inside polygon using winding number
    // For convex polygons, we can use the simpler test: check all normals
    bool inside = true;
    for (size_t i = 0; i < polygon.verts.size(); ++i) {
        const auto& v = polygon.verts[i];
        const auto& normal = polygon.inward_normals[i];

        // Vector from vertex to circle center
        double dx = center[0] - v[0];
        double dy = center[1] - v[1];

        // Dot product with inward normal (positive means inside this edge)
        double dot = dx * normal[0] + dy * normal[1];

        if (dot < 0) {
            inside = false;
            break;
        }
    }

    if (inside) {
        return true;  // Center is inside polygon
    }

    // Check if circle intersects any edge
    size_t n = polygon.verts.size();
    for (size_t i = 0; i < n; ++i) {
        size_t j = (i + 1) % n;
        const auto& p1 = polygon.verts[i];
        const auto& p2 = polygon.verts[j];

        // Find closest point on edge to circle center
        double ex = p2[0] - p1[0];
        double ey = p2[1] - p1[1];
        double edge_length_sq = ex * ex + ey * ey;

        // Parameter t for closest point on line segment
        double t = 0.0;
        if (edge_length_sq > 1e-10) {
            double dx = center[0] - p1[0];
            double dy = center[1] - p1[1];
            t = (dx * ex + dy * ey) / edge_length_sq;
            t = std::max(0.0, std::min(1.0, t));  // Clamp to [0, 1]
        }

        // Closest point on edge
        double closest_x = p1[0] + t * ex;
        double closest_y = p1[1] + t * ey;

        // Distance from circle center to closest point
        double dist_x = center[0] - closest_x;
        double dist_y = center[1] - closest_y;
        double dist_sq = dist_x * dist_x + dist_y * dist_y;

        if (dist_sq <= radius * radius) {
            return true;  // Circle intersects this edge
        }
    }

    return false;
}

} // namespace CollisionUtils

// ============================================================================
// ConvexPoly Implementation
// ============================================================================

double ConvexPoly::signed_area(const std::vector<std::array<double, 2>>& verts) {
    double area = 0.0;
    size_t n = verts.size();
    for (size_t i = 0; i < n; ++i) {
        size_t j = (i + 1) % n;
        area += verts[i][0] * verts[j][1];
        area -= verts[j][0] * verts[i][1];
    }
    return area * 0.5;
}

std::vector<std::array<double, 2>> ConvexPoly::ensure_ccw(const std::vector<std::array<double, 2>>& verts) {
    if (signed_area(verts) < 0.0) {
        auto reversed = verts;
        std::reverse(reversed.begin(), reversed.end());
        return reversed;
    }
    return verts;
}

std::array<double, 2> ConvexPoly::normalize(const std::array<double, 2>& v) {
    double len = std::sqrt(v[0] * v[0] + v[1] * v[1]);
    if (len > 0) {
        return {v[0] / len, v[1] / len};
    }
    return {0.0, 0.0};
}

std::pair<std::vector<std::array<double, 2>>, std::vector<std::array<double, 2>>>
ConvexPoly::edges_and_inward_normals(const std::vector<std::array<double, 2>>& verts) {
    size_t n = verts.size();
    std::vector<std::array<double, 2>> edges(n);
    std::vector<std::array<double, 2>> normals(n);

    for (size_t i = 0; i < n; ++i) {
        size_t j = (i + 1) % n;
        edges[i] = {verts[j][0] - verts[i][0], verts[j][1] - verts[i][1]};
        // Inward normal for CCW edge = rotate-left: (-ey, ex)
        normals[i] = normalize({-edges[i][1], edges[i][0]});
    }

    return {edges, normals};
}

std::array<double, 4> ConvexPoly::compute_aabb(const std::vector<std::array<double, 2>>& verts) {
    double minx = std::numeric_limits<double>::max();
    double miny = std::numeric_limits<double>::max();
    double maxx = std::numeric_limits<double>::lowest();
    double maxy = std::numeric_limits<double>::lowest();

    for (const auto& v : verts) {
        minx = std::min(minx, v[0]);
        miny = std::min(miny, v[1]);
        maxx = std::max(maxx, v[0]);
        maxy = std::max(maxy, v[1]);
    }

    return {minx, miny, maxx, maxy};
}

bool ConvexPoly::aabb_overlap(const std::array<double, 4>& aabb1, const std::array<double, 4>& aabb2) {
    return (aabb1[0] <= aabb2[2] + EPS && aabb1[2] + EPS >= aabb2[0] &&
            aabb1[1] <= aabb2[3] + EPS && aabb1[3] + EPS >= aabb2[1]);
}

ConvexPoly ConvexPoly::from_vertices(const std::vector<std::array<double, 3>>& vertices) {
    // Convert 3D vertices to 2D (discard z)
    std::vector<std::array<double, 2>> verts_2d;
    verts_2d.reserve(vertices.size());  // OPTIMIZATION: Reserve capacity
    for (const auto& v : vertices) {
        verts_2d.push_back({v[0], v[1]});
    }

    // Ensure CCW order
    verts_2d = ensure_ccw(verts_2d);

    // Compute edges and normals
    auto [edges, normals] = edges_and_inward_normals(verts_2d);

    // Compute AABB
    auto aabb = compute_aabb(verts_2d);

    ConvexPoly poly;
    poly.verts = verts_2d;
    poly.edges = edges;
    poly.inward_normals = normals;
    poly.aabb = aabb;

    return poly;
}

std::pair<double, double> ConvexPoly::project_on_axis(const std::array<double, 2>& axis) const {
    double min_proj = std::numeric_limits<double>::max();
    double max_proj = std::numeric_limits<double>::lowest();

    for (const auto& v : verts) {
        double proj = v[0] * axis[0] + v[1] * axis[1];
        min_proj = std::min(min_proj, proj);
        max_proj = std::max(max_proj, proj);
    }

    return {min_proj, max_proj};
}

bool ConvexPoly::intersects_sat(const ConvexPoly& other, double eps) const {
    // Quick AABB check
    if (!aabb_overlap(aabb, other.aabb)) {
        return false;
    }

    // Check separating axes from both polygons
    for (const auto& axis : inward_normals) {
        auto [a_min, a_max] = project_on_axis(axis);
        auto [b_min, b_max] = other.project_on_axis(axis);
        if (a_max < b_min - eps || b_max < a_min - eps) {
            return false;
        }
    }

    for (const auto& axis : other.inward_normals) {
        auto [a_min, a_max] = project_on_axis(axis);
        auto [b_min, b_max] = other.project_on_axis(axis);
        if (a_max < b_min - eps || b_max < a_min - eps) {
            return false;
        }
    }

    return true;
}

// Optimized SAT check: avoids creating ConvexPoly from transformed vertices
bool ConvexPoly::intersects_sat_with_vertices(
    const std::vector<std::array<double, 3>>& transformed_verts,
    const ConvexPoly& obstacle_poly,
    double eps) {

    if (transformed_verts.size() < 3) {
        return false;
    }

    // Helper: Project 3D vertices onto a 2D axis (ignore z)
    auto project_vertices = [&](const std::vector<std::array<double, 3>>& verts,
                                const std::array<double, 2>& axis) -> std::pair<double, double> {
        double min_proj = std::numeric_limits<double>::max();
        double max_proj = std::numeric_limits<double>::lowest();

        for (const auto& v : verts) {
            double proj = v[0] * axis[0] + v[1] * axis[1];
            min_proj = std::min(min_proj, proj);
            max_proj = std::max(max_proj, proj);
        }

        return {min_proj, max_proj};
    };

    // Quick AABB check for robot vertices
    double robot_minx = std::numeric_limits<double>::max();
    double robot_miny = std::numeric_limits<double>::max();
    double robot_maxx = std::numeric_limits<double>::lowest();
    double robot_maxy = std::numeric_limits<double>::lowest();

    for (const auto& v : transformed_verts) {
        robot_minx = std::min(robot_minx, v[0]);
        robot_miny = std::min(robot_miny, v[1]);
        robot_maxx = std::max(robot_maxx, v[0]);
        robot_maxy = std::max(robot_maxy, v[1]);
    }

    // Check AABB overlap
    if (robot_maxx < obstacle_poly.aabb[0] - eps || obstacle_poly.aabb[2] < robot_minx - eps ||
        robot_maxy < obstacle_poly.aabb[1] - eps || obstacle_poly.aabb[3] < robot_miny - eps) {
        return false;
    }

    // Helper: Project obstacle vertices onto axis
    auto project_obstacle = [&](const std::array<double, 2>& axis) -> std::pair<double, double> {
        double min_proj = std::numeric_limits<double>::max();
        double max_proj = std::numeric_limits<double>::lowest();

        for (const auto& v : obstacle_poly.verts) {
            double proj = v[0] * axis[0] + v[1] * axis[1];
            min_proj = std::min(min_proj, proj);
            max_proj = std::max(max_proj, proj);
        }

        return {min_proj, max_proj};
    };

    // Test against obstacle normals (precomputed)
    for (const auto& axis : obstacle_poly.inward_normals) {
        auto [robot_min, robot_max] = project_vertices(transformed_verts, axis);
        auto [obst_min, obst_max] = project_obstacle(axis);

        if (robot_max < obst_min - eps || obst_max < robot_min - eps) {
            return false;
        }
    }

    // Compute robot normals on-the-fly and test
    size_t n = transformed_verts.size();
    for (size_t i = 0; i < n; ++i) {
        size_t j = (i + 1) % n;

        // Edge vector
        double ex = transformed_verts[j][0] - transformed_verts[i][0];
        double ey = transformed_verts[j][1] - transformed_verts[i][1];

        // Inward normal (perpendicular, rotate left for CCW)
        double nx = -ey;
        double ny = ex;

        // Normalize
        double len = std::sqrt(nx * nx + ny * ny);
        if (len > 1e-10) {
            nx /= len;
            ny /= len;

            std::array<double, 2> axis = {nx, ny};

            auto [robot_min, robot_max] = project_vertices(transformed_verts, axis);
            auto [obst_min, obst_max] = project_obstacle(axis);

            if (robot_max < obst_min - eps || obst_max < robot_min - eps) {
                return false;
            }
        }
    }

    return true;
}

// ============================================================================
// MSRCollisionDetection Implementation
// ============================================================================

