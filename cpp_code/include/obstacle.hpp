#pragma once

#include <array>
#include <vector>
#include <string>
#include <memory>
#include <unordered_map>

/**
 * @brief Obstacle class representing a polygon obstacle in the environment.
 *
 * This class encapsulates obstacle geometry and provides methods for:
 * - Coordinate scaling (for internal grid operations)
 * - Buffering (applying clearance/radius expansion)
 * - Conversion to various representations (vertices, ConvexPoly, etc.)
 *
 * Obstacles can be created from either polygon vertices or circle specifications.
 *
 * Performance Optimization:
 * - Buffered vertices are cached by radius to avoid redundant computation
 * - Cache is mutable to allow caching in const methods
 * - Significant speedup when the same radius values are queried repeatedly
 *   (common during obstacle grid initialization and collision detection)
 */
class Obstacle {
public:
    /**
     * @brief Obstacle type enumeration.
     */
    enum class Type {
        POLYGON,
        CIRCLE
    };

    /**
     * @brief Constructor from polygon vertices.
     *
     * @param vertices List of 2D vertices defining the polygon
     * @param type Type of obstacle (default: POLYGON)
     */
    explicit Obstacle(const std::vector<std::array<double, 2>>& vertices,
                     Type type = Type::POLYGON);

    /**
     * @brief Factory method to create a circle obstacle.
     *
     * @param center Center point of the circle
     * @param radius Radius of the circle
     * @param num_segments Number of segments to approximate circle (default: 32)
     * @return Obstacle object representing the circle as a polygon
     */
    static Obstacle createCircle(const std::array<double, 2>& center,
                                 double radius,
                                 int num_segments = 32);

    /**
     * @brief Get the original vertices (unscaled, without clearance).
     *
     * @return Vector of 2D vertices
     */
    const std::vector<std::array<double, 2>>& getVertices() const;

    /**
     * @brief Get vertices scaled by a factor.
     *
     * @param scale_factor Scaling factor to apply
     * @return Vector of scaled 2D vertices
     */
    std::vector<std::array<double, 2>> getScaledVertices(double scale_factor) const;

    /**
     * @brief Get a buffered (expanded) version of this obstacle.
     *
     * @param radius Distance to expand the obstacle outward
     * @return New Obstacle with expanded geometry
     */
    Obstacle buffer(double radius) const;

    /**
     * @brief Get buffered vertices without creating a new Obstacle.
     * 
     * Uses internal cache to avoid recomputing buffers. Returns a const reference
     * to avoid copying large vectors.
     *
     * @param radius Distance to expand the obstacle outward
     * @return Const reference to vector of buffered 2D vertices
     */
    const std::vector<std::array<double, 2>>& getBufferedVertices(double radius) const;

    /**
     * @brief Get the axis-aligned bounding box of the obstacle.
     *
     * @return Array containing [minx, miny, maxx, maxy]
     */
    std::array<double, 4> getBounds() const;

    /**
     * @brief Get the axis-aligned bounding box of buffered obstacle.
     *
     * @param radius Buffer radius to apply before computing bounds
     * @return Array containing [minx, miny, maxx, maxy]
     */
    std::array<double, 4> getBufferedBounds(double radius) const;

    /**
     * @brief Get the centroid of the obstacle.
     *
     * @return Array containing [x, y] coordinates of centroid
     */
    std::array<double, 2> getCentroid() const;

    /**
     * @brief Get the obstacle type.
     *
     * @return Type of the obstacle (POLYGON or CIRCLE)
     */
    Type getType() const;

    /**
     * @brief Get type as string.
     *
     * @return "Polygon" or "Circle"
     */
    std::string getTypeString() const;

    /**
     * @brief Check if the obstacle is valid (has at least 3 vertices).
     *
     * @return true if valid, false otherwise
     */
    bool isValid() const;

    /**
     * @brief Get number of vertices.
     *
     * @return Number of vertices in the obstacle
     */
    size_t getVertexCount() const;

    /**
     * @brief Check if a point is inside the obstacle.
     * Uses ray casting algorithm for point-in-polygon test.
     *
     * @param point Point to check [x, y]
     * @return true if point is inside obstacle, false otherwise
     */
    bool contains(const std::array<double, 2>& point) const;

private:
    std::vector<std::array<double, 2>> vertices_;
    Type type_;

    /**
     * @brief Compute centroid from vertices.
     */
    void computeCentroid();

    std::array<double, 2> centroid_;

    /**
     * @brief Cache for buffered vertices at different radii.
     * Key: radius, Value: buffered vertices
     */
    mutable std::unordered_map<double, std::vector<std::array<double, 2>>> buffered_cache_;
};

/**
 * @brief Type alias for a collection of obstacles.
 */
using ObstacleList = std::vector<Obstacle>;
