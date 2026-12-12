#pragma once

#include "obstacle_grid.hpp"
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

// ============================================================================
// Forward Declarations
// ============================================================================

class ConvexPoly;

// ============================================================================
// Shared Hash Functions
// ============================================================================

/**
 * @brief Hash function for edge cache keys (pair of vectors)
 */
struct EdgeKeyHash {
    size_t operator()(const std::pair<std::vector<std::string>, std::vector<std::string>>& p) const {
        size_t h1 = 0, h2 = 0;
        // Hash first vector
        for (const auto& s : p.first) {
            h1 ^= std::hash<std::string>{}(s) + 0x9e3779b9 + (h1 << 6) + (h1 >> 2);
        }
        // Hash second vector
        for (const auto& s : p.second) {
            h2 ^= std::hash<std::string>{}(s) + 0x9e3779b9 + (h2 << 6) + (h2 >> 2);
        }
        return h1 ^ (h2 << 1);
    }
};

// ============================================================================
// Shared Collision Cache
// ============================================================================

/**
 * @brief Trie node for collision caching.
 */
class CollisionTrieNode {
public:
    std::unordered_map<std::string, std::unique_ptr<CollisionTrieNode>> children;
    std::optional<bool> is_collision;  // None = unknown, true = collision, false = no collision
    bool is_end_of_word = false;
};

/**
 * @brief Cache for collision detection results using trie structure.
 *
 * This cache is shared between different collision detection implementations
 * to avoid code duplication and ensure consistent caching behavior.
 */
class CollisionCache {
public:
    CollisionCache();

    /**
     * @brief Check if a state is in collision.
     */
    std::optional<bool> check_state(const std::vector<std::string>& seq);

    /**
     * @brief Check if an edge is in collision.
     */
    std::optional<bool> check_edge(const std::vector<std::string>& seq1, const std::vector<std::string>& seq2);

    /**
     * @brief Check cache for both state and edge collision.
     */
    std::optional<bool> check_cache(const std::vector<std::string>& seq1, const std::vector<std::string>& seq2);

    /**
     * @brief Set collision result for a state.
     */
    void set_collision(const std::vector<std::string>& seq, bool is_collision);

    /**
     * @brief Set collision result for an edge.
     */
    void set_edge(const std::vector<std::string>& seq1, const std::vector<std::string>& seq2, bool is_collision);

    /**
     * @brief Get node at a specific sequence.
     */
    CollisionTrieNode* get_node(const std::vector<std::string>& seq);

    /**
     * @brief Get cache statistics.
     */
    struct CacheStats {
        size_t state_hits = 0;
        size_t state_misses = 0;
        size_t edge_hits = 0;
        size_t edge_misses = 0;
        size_t state_cache_size = 0;
        size_t edge_cache_size = 0;
    };

    CacheStats get_stats() const;
    void reset_stats();

private:
    std::unique_ptr<CollisionTrieNode> root_;
    std::unordered_map<std::pair<std::vector<std::string>, std::vector<std::string>>, bool, EdgeKeyHash> edge_cache_;

    // Cache statistics
    mutable size_t state_hits_ = 0;
    mutable size_t state_misses_ = 0;
    mutable size_t edge_hits_ = 0;
    mutable size_t edge_misses_ = 0;
    size_t state_cache_size_ = 0;  // Maintained counter for O(1) access

    std::pair<std::vector<std::string>, std::vector<std::string>> normalize_edge(
        const std::vector<std::string>& seq1,
        const std::vector<std::string>& seq2);
};

// ============================================================================
// Shared Utility Functions
// ============================================================================

namespace CollisionUtils {

/**
 * @brief Transform vertices with rotation and translation.
 *
 * @param vertices Original vertices
 * @param translation Translation vector [x, y, z]
 * @param rotation Rotation angle (radians) around z-axis
 * @return Transformed vertices
 */
std::vector<std::array<double, 3>> vertices_rotation_translation(
    const std::vector<std::array<double, 3>>& vertices,
    const std::array<double, 3>& translation,
    double rotation);

/**
 * @brief Buffer a 2D polygon by a given radius.
 *
 * Expands the polygon outward from its centroid by the given radius.
 *
 * @param polygon Original polygon vertices
 * @param radius Buffer distance
 * @return Buffered polygon vertices
 */
std::vector<std::array<double, 2>> buffer_polygon(
    const std::vector<std::array<double, 2>>& polygon,
    double radius);

/**
 * @brief Create a polygon approximation of a circle.
 *
 * Creates a regular polygon with the given number of sides inscribed in a circle.
 *
 * @param center Center point [x, y]
 * @param radius Circle radius
 * @param num_segments Number of polygon segments (default 32)
 * @return Polygon vertices approximating a circle
 */
std::vector<std::array<double, 2>> create_circle_polygon(
    const std::array<double, 2>& center,
    double radius,
    int num_segments = 32);

/**
 * @brief Create a rectangular polygon from two poses (swept volume for edge collision).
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
    double radius);

/**
 * @brief Check if a circle intersects with a convex polygon (efficient method).
 *
 * Uses proper geometric test without creating a polygon approximation of the circle.
 * More efficient than creating a polygon approximation of the circle.
 *
 * @param center Circle center [x, y]
 * @param radius Circle radius
 * @param polygon Convex polygon (precomputed with ConvexPoly)
 * @return true if circle intersects polygon, false otherwise
 */
bool circle_intersects_polygon(
    const std::array<double, 2>& center,
    double radius,
    const ConvexPoly& polygon);

} // namespace CollisionUtils

// ============================================================================
// Collision Detection Interface
// ============================================================================

/**
 * @brief Abstract interface for collision detection implementations.
 *
 * This interface allows different collision detection algorithms
 * (e.g., SAT-based, FCL-based) to be used interchangeably in the
 * motion planner.
 *
 * @tparam StateType The robot state type (e.g., MSR_Kinematic_Model)
 */
template<typename StateType>
class ICollisionDetection {
public:
    virtual ~ICollisionDetection() = default;

    /**
     * @brief Enable or disable quick collision detection using voxel lookup.
     *
     * When enabled, collision detection first checks if there are obstacles
     * in the query cell. If no obstacles are present, it immediately returns
     * "no collision" without SAT checks.
     *
     * @param enabled True to enable quick detection, false to use SAT only
     */
    void set_quick_collision_detection(bool enabled) { quick_collision_detection_ = enabled; }

    /**
     * @brief Check if quick collision detection is enabled.
     */
    bool is_quick_collision_detection_enabled() const { return quick_collision_detection_; }

    /**
     * @brief Check if robot state is in collision.
     *
     * @param current_state The current state to check
     * @param prev_state Optional previous state for edge collision checking
     * @return true if in collision, false otherwise
     */
    virtual bool collision_detection(StateType& current_state,
                                    StateType* prev_state = nullptr) = 0;

    /**
     * @brief Check if a single state is in collision.
     *
     * @param state The state to check
     * @return true if in collision, false otherwise
     */
    virtual bool is_state_in_collision(StateType& state) = 0;

    /**
     * @brief Check if an edge between two states is in collision.
     *
     * @param state1 First state
     * @param state2 Second state
     * @return true if edge is in collision, false otherwise
     */
    virtual bool check_edge_collision(StateType& state1, StateType& state2) = 0;

    /**
     * @brief Check cache for collision result (optional, may return nullopt).
     *
     * @param seq1 Sequence representing first state
     * @param seq2 Sequence representing second state
     * @return Optional bool - cached result if available, nullopt otherwise
     */
    virtual std::optional<bool> check_cache(const std::vector<std::string>& seq1,
                                           const std::vector<std::string>& seq2) = 0;

protected:
    bool quick_collision_detection_ = true;  // Default: enabled

    /**
     * @brief Check if a polygon is in collision with obstacles.
     * 
     * This is a shared implementation used by both MSR and Roadmap collision detection.
     * 
     * @param vertices 3D vertices of the polygon to check
     * @return true if polygon collides with any obstacle or border, false otherwise
     */
    bool is_polygon_in_collision(const std::vector<std::array<double, 3>>& vertices);

    /**
     * @brief Check if a polygon is in collision with specific obstacles by index.
     * 
     * This is a shared implementation used by both MSR and Roadmap collision detection.
     * 
     * @param vertices 3D vertices of the polygon to check
     * @param obstacle_indices Indices of obstacles to check against
     * @return true if polygon collides with any specified obstacle or border, false otherwise
     */
    bool is_polygon_in_collision_with_indices(
        const std::vector<std::array<double, 3>>& vertices,
        const std::vector<size_t>& obstacle_indices);

    /**
     * @brief Get borders of the environment.
     *
     * @return Array of 4 doubles [min_x, max_x, min_y, max_y]
     */
    std::array<double, 4> get_borders() const;

protected:
    /**
     * @brief Get obstacle grid pointer (to be implemented by derived classes).
     */
    virtual const ObstacleGrid* get_obstacle_grid() const = 0;

    /**
     * @brief Get precomputed obstacle polygons (to be implemented by derived classes).
     */
    virtual const std::vector<ConvexPoly>& get_precomputed_obstacle_polys() const = 0;
};

// ============================================================================
// SAT-based Collision Detection Implementation
// ============================================================================

// Constants
constexpr double EPS = 1e-12;
// Cache control flags - can be configured per collision detector instance
// These are no longer constexpr to allow runtime configuration
extern bool DEFAULT_CHECK_CACHE_BEFORE_COLLISION_CHECK;
extern bool DEFAULT_SAVE_TO_CACHE;
/**
 * @brief Convex polygon for collision detection using SAT.
 */
class ConvexPoly {
public:
    std::vector<std::array<double, 2>> verts;  // CCW vertices
    std::vector<std::array<double, 2>> edges;  // edges
    std::vector<std::array<double, 2>> inward_normals;  // inward normals
    std::array<double, 4> aabb;  // Axis-aligned bounding box [minx, miny, maxx, maxy]

    /**
     * @brief Create convex polygon from vertices.
     */
    static ConvexPoly from_vertices(const std::vector<std::array<double, 3>>& vertices);

    /**
     * @brief Check if this polygon intersects with another using SAT.
     */
    bool intersects_sat(const ConvexPoly& other, double eps = EPS) const;

    /**
     * @brief Optimized SAT check between raw vertices and a precomputed polygon.
     *
     * This avoids creating a ConvexPoly from the transformed vertices, which is expensive.
     * Computes robot normals on-the-fly and uses precomputed obstacle normals.
     *
     * @param verts Robot vertices (3D, z ignored)
     * @param obstacle_poly Precomputed obstacle polygon with normals and AABB
     * @param eps Epsilon for numerical tolerance
     * @return true if polygons intersect, false otherwise
     */
    static bool intersects_sat_with_vertices(
        const std::vector<std::array<double, 3>>& verts,
        const ConvexPoly& obstacle_poly,
        double eps = EPS);

private:
    /**
     * @brief Project polygon onto an axis.
     */
    std::pair<double, double> project_on_axis(const std::array<double, 2>& axis) const;

    /**
     * @brief Ensure vertices are in CCW order.
     */
    static std::vector<std::array<double, 2>> ensure_ccw(const std::vector<std::array<double, 2>>& verts);

    /**
     * @brief Calculate signed area of polygon.
     */
    static double signed_area(const std::vector<std::array<double, 2>>& verts);

    /**
     * @brief Compute edges and inward normals.
     */
    static std::pair<std::vector<std::array<double, 2>>, std::vector<std::array<double, 2>>>
    edges_and_inward_normals(const std::vector<std::array<double, 2>>& verts);

    /**
     * @brief Compute axis-aligned bounding box.
     */
    static std::array<double, 4> compute_aabb(const std::vector<std::array<double, 2>>& verts);

    /**
     * @brief Check if two AABBs overlap.
     */
    static bool aabb_overlap(const std::array<double, 4>& aabb1, const std::array<double, 4>& aabb2);

    /**
     * @brief Normalize a 2D vector.
     */
    static std::array<double, 2> normalize(const std::array<double, 2>& v);
};

// ============================================================================
// ICollisionDetection Template Implementation
// ============================================================================

template<typename StateType>
bool ICollisionDetection<StateType>::is_polygon_in_collision(
    const std::vector<std::array<double, 3>>& vertices) {

    if (vertices.empty() || vertices.size() < 3) {
        return false;
    }

    // Get borders once
    auto borders = get_borders();

    // OPTIMIZATION: Single pass to calculate centroid, check borders, and prepare for radius
    double cx = 0.0, cy = 0.0, cz = 0.0;
    for (const auto& v : vertices) {
        // Accumulate for centroid
        cx += v[0];
        cy += v[1];
        cz += v[2];

        // Early exit: Check if any vertex is outside borders
        if (v[0] < borders[0] || v[0] > borders[1] ||
            v[1] < borders[2] || v[1] > borders[3]) {
            return true;  // Collision with border
        }
    }

    // Compute centroid
    cx /= vertices.size();
    cy /= vertices.size();
    cz /= vertices.size();

    // OPTIMIZATION: Calculate max radius squared (avoid sqrt until needed)
    double max_radius_sq = 0.0;
    for (const auto& v : vertices) {
        double dx = v[0] - cx;
        double dy = v[1] - cy;
        double dz = v[2] - cz;
        double dist_sq = dx * dx + dy * dy + dz * dz;
        max_radius_sq = std::max(max_radius_sq, dist_sq);
    }
    double max_radius = std::sqrt(max_radius_sq);

    const auto& polys = get_precomputed_obstacle_polys();

    if (quick_collision_detection_) {
        // QUICK COLLISION DETECTION: Use spatial grid to quickly filter obstacles
        // First check if there are any obstacles in the cell at all
        if (!get_obstacle_grid()->has_obstacles_in_cell({cx, cy}, max_radius)) {
            return false;  // No obstacles in cell - definitely no collision
        }

        // Get specific obstacle indices and check with SAT
        auto obstacle_indices = get_obstacle_grid()->get_obstacle_indices({cx, cy}, max_radius);

        // Early exit if no nearby obstacles
        if (obstacle_indices.empty()) {
            return false;
        }

        // Use fast SAT check with filtered obstacles
        for (size_t idx : obstacle_indices) {
            if (ConvexPoly::intersects_sat_with_vertices(vertices, polys[idx])) {
                return true;
            }
        }
    } else {
        // FULL SAT: Check against all obstacles without spatial filtering
        for (size_t idx = 0; idx < polys.size(); ++idx) {
            if (ConvexPoly::intersects_sat_with_vertices(vertices, polys[idx])) {
                return true;
            }
        }
    }

    return false;
}

template<typename StateType>
bool ICollisionDetection<StateType>::is_polygon_in_collision_with_indices(
    const std::vector<std::array<double, 3>>& vertices,
    const std::vector<size_t>& obstacle_indices) {
    
    if (vertices.empty() || vertices.size() < 3) {
        return false;
    }

    // Check borders
    auto borders = get_borders();
    for (const auto& v : vertices) {
        if (v[0] < borders[0] || v[0] > borders[1] ||
            v[1] < borders[2] || v[1] > borders[3]) {
            return true;  // Collision with border
        }
    }

    // Early exit if no obstacles to check
    if (obstacle_indices.empty()) {
        return false;
    }

    // OPTIMIZATION: Use fast SAT check with raw vertices (avoids creating ConvexPoly)
    const auto& polys = get_precomputed_obstacle_polys();
    for (size_t idx : obstacle_indices) {
        if (ConvexPoly::intersects_sat_with_vertices(vertices, polys[idx])) {
            return true;
        }
    }

    return false;
}

template<typename StateType>
std::array<double, 4> ICollisionDetection<StateType>::get_borders() const {
    return get_obstacle_grid()->get_borders();
}
