#include "obstacle.hpp"
#include "collision_detection.hpp"
#include <cmath>
#include <limits>
#include <algorithm>
#include <iostream>

// ============================================================================
// Obstacle Implementation
// ============================================================================

Obstacle::Obstacle(const std::vector<std::array<double, 2>>& vertices, Type type)
    : vertices_(vertices), type_(type), centroid_({0.0, 0.0}) {
    computeCentroid();
}

Obstacle Obstacle::createCircle(const std::array<double, 2>& center,
                                double radius,
                                int num_segments) {
    auto vertices = CollisionUtils::create_circle_polygon(center, radius, num_segments);
    return Obstacle(vertices, Type::CIRCLE);
}

const std::vector<std::array<double, 2>>& Obstacle::getVertices() const {
    return vertices_;
}

std::vector<std::array<double, 2>> Obstacle::getScaledVertices(double scale_factor) const {
    std::vector<std::array<double, 2>> scaled;
    scaled.reserve(vertices_.size());

    for (const auto& vertex : vertices_) {
        scaled.push_back({vertex[0] * scale_factor, vertex[1] * scale_factor});
    }

    return scaled;
}

Obstacle Obstacle::buffer(double radius) const {
    auto buffered_vertices = CollisionUtils::buffer_polygon(vertices_, radius);
    return Obstacle(buffered_vertices, type_);
}

const std::vector<std::array<double, 2>>& Obstacle::getBufferedVertices(double radius) const {
    // Check cache first
    auto it = buffered_cache_.find(radius);
    if (it != buffered_cache_.end()) {
        return it->second;
    }

    // Compute and cache the result
    auto buffered = CollisionUtils::buffer_polygon(vertices_, radius);
    buffered_cache_[radius] = buffered;
    return buffered_cache_[radius];
}

std::array<double, 4> Obstacle::getBounds() const {
    if (vertices_.empty()) {
        return {0.0, 0.0, 0.0, 0.0};
    }

    double minx = std::numeric_limits<double>::max();
    double miny = std::numeric_limits<double>::max();
    double maxx = std::numeric_limits<double>::lowest();
    double maxy = std::numeric_limits<double>::lowest();

    for (const auto& vertex : vertices_) {
        minx = std::min(minx, vertex[0]);
        miny = std::min(miny, vertex[1]);
        maxx = std::max(maxx, vertex[0]);
        maxy = std::max(maxy, vertex[1]);
    }

    return {minx, miny, maxx, maxy};
}

std::array<double, 4> Obstacle::getBufferedBounds(double radius) const {
    auto buffered_vertices = getBufferedVertices(radius);

    if (buffered_vertices.empty()) {
        return {0.0, 0.0, 0.0, 0.0};
    }

    double minx = std::numeric_limits<double>::max();
    double miny = std::numeric_limits<double>::max();
    double maxx = std::numeric_limits<double>::lowest();
    double maxy = std::numeric_limits<double>::lowest();

    for (const auto& vertex : buffered_vertices) {
        minx = std::min(minx, vertex[0]);
        miny = std::min(miny, vertex[1]);
        maxx = std::max(maxx, vertex[0]);
        maxy = std::max(maxy, vertex[1]);
    }

    return {minx, miny, maxx, maxy};
}

std::array<double, 2> Obstacle::getCentroid() const {
    return centroid_;
}

Obstacle::Type Obstacle::getType() const {
    return type_;
}

std::string Obstacle::getTypeString() const {
    switch (type_) {
        case Type::CIRCLE:
            return "Circle";
        case Type::POLYGON:
            return "Polygon";
        default:
            return "Unknown";
    }
}

bool Obstacle::isValid() const {
    return vertices_.size() >= 3;
}

size_t Obstacle::getVertexCount() const {
    return vertices_.size();
}

bool Obstacle::contains(const std::array<double, 2>& point) const {
    // Ray casting algorithm for point-in-polygon test
    // Cast a ray from the point to infinity and count intersections with polygon edges
    // If odd number of intersections, point is inside; if even, point is outside

    if (vertices_.size() < 3) {
        return false;  // Invalid polygon
    }

    int num_vertices = vertices_.size();
    double x = point[0];
    double y = point[1];
    bool inside = false;

    // Check each edge of the polygon
    for (int i = 0, j = num_vertices - 1; i < num_vertices; j = i++) {
        double xi = vertices_[i][0];
        double yi = vertices_[i][1];
        double xj = vertices_[j][0];
        double yj = vertices_[j][1];

        // Check if ray from point intersects this edge
        bool intersect = ((yi > y) != (yj > y)) &&
                        (x < (xj - xi) * (y - yi) / (yj - yi) + xi);
        if (intersect) {
            inside = !inside;
        }
    }

    return inside;
}

void Obstacle::computeCentroid() {
    if (vertices_.empty()) {
        centroid_ = {0.0, 0.0};
        return;
    }

    double sum_x = 0.0;
    double sum_y = 0.0;

    for (const auto& vertex : vertices_) {
        sum_x += vertex[0];
        sum_y += vertex[1];
    }

    centroid_ = {sum_x / vertices_.size(), sum_y / vertices_.size()};
}
