#include "obstacle_grid.hpp"
#include "obstacle.hpp"
#include "collision_detection.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

// ============================================================================
// ObstacleGrid Implementation
// ============================================================================

ObstacleGrid::ObstacleGrid(double min_robot_radius, double max_robot_radius,
                           double clearance,
                           const std::array<double, 4>& borders,
                           const ObstacleList& obstacles)
    : radii_for_collision_detection_(),
      clearance_(clearance),
      borders_(borders),
      grids_(),
      original_obstacles_(obstacles),
      buffered_obstacles_() {

    // Setup radii for collision detection
    // Radii: 0.5*min, min+clearance, max+clearance, 2*max
    radii_for_collision_detection_ = {
        min_robot_radius * 0.1,
        min_robot_radius * 0.5,
        min_robot_radius + clearance,
        max_robot_radius + clearance,
        2 * max_robot_radius
    };

    // Initialize grids for each radius level
    grids_.resize(radii_for_collision_detection_.size());

    // Create buffered obstacles with clearance (uses cache)
    buffered_obstacles_.reserve(obstacles.size());
    for (const auto& obstacle : obstacles) {
        // Get clearance-buffered vertices (uses cache)
        auto clearance_buffered_vertices = obstacle.getBufferedVertices(clearance_);
        
        // Create buffered obstacle
        Obstacle buffered_obstacle(clearance_buffered_vertices);
        buffered_obstacles_.push_back(buffered_obstacle);
    }

    // Add obstacles to grid (indices are now correct)
    for (size_t i = 0; i < obstacles.size(); ++i) {
        add_obstacle_to_grid(i, buffered_obstacles_[i]);
    }
}

std::array<double, 4> ObstacleGrid::get_borders() const {
    return borders_;
}

std::pair<int, int> ObstacleGrid::xy_to_grid_cell(double x, double y, double cell_size) const {
    // Convert continuous coordinates to discrete grid cell coordinates
    // Using floor to ensure consistent mapping
    int grid_x = static_cast<int>(std::floor(x / cell_size));
    int grid_y = static_cast<int>(std::floor(y / cell_size));
    return {grid_x, grid_y};
}

std::vector<size_t> ObstacleGrid::get_obstacle_indices(const std::array<double, 2>& key, double radius) const {
    // If radius is too large, return all obstacle indices
    if (radius > radii_for_collision_detection_.back()) {
        std::vector<size_t> all_indices;
        all_indices.reserve(buffered_obstacles_.size());
        for (size_t i = 0; i < buffered_obstacles_.size(); ++i) {
            all_indices.push_back(i);
        }
        return all_indices;
    }

    // Find the appropriate radius level (round up to nearest available radius)
    for (size_t i = 0; i < radii_for_collision_detection_.size(); ++i) {
        if (radii_for_collision_detection_[i] >= radius) {
            // Get the grid cell for this point
            double cell_size = radii_for_collision_detection_[i];
            auto grid_cell = xy_to_grid_cell(key[0], key[1], cell_size);

            // Look up obstacles at this grid cell
            const auto& grid = grids_[i];
            auto it = grid.find(grid_cell);

            if (it == grid.end()) {
                // No obstacles in this cell
                return {};
            }

            // Return the obstacle indices directly
            return it->second;
        }
    }

    return {};
}

bool ObstacleGrid::has_obstacles_in_cell(const std::array<double, 2>& key, double radius) const {
    // If radius is too large, check if there are any obstacles at all
    if (radius > radii_for_collision_detection_.back()) {
        return !buffered_obstacles_.empty();
    }

    // Find the appropriate radius level (round up to nearest available radius)
    for (size_t i = 0; i < radii_for_collision_detection_.size(); ++i) {
        if (radii_for_collision_detection_[i] >= radius) {
            // Get the grid cell for this point
            double cell_size = radii_for_collision_detection_[i];
            auto grid_cell = xy_to_grid_cell(key[0], key[1], cell_size);

            // Look up obstacles at this grid cell
            const auto& grid = grids_[i];
            auto it = grid.find(grid_cell);

            // Return true if there are obstacles in this cell
            return (it != grid.end() && !it->second.empty());
        }
    }

    return false;
}

std::array<double, 4> ObstacleGrid::get_bounds(const std::vector<std::array<double, 2>>& polygon) const {
    double minx = std::numeric_limits<double>::max();
    double miny = std::numeric_limits<double>::max();
    double maxx = std::numeric_limits<double>::lowest();
    double maxy = std::numeric_limits<double>::lowest();

    for (const auto& p : polygon) {
        minx = std::min(minx, p[0]);
        miny = std::min(miny, p[1]);
        maxx = std::max(maxx, p[0]);
        maxy = std::max(maxy, p[1]);
    }

    return {minx, miny, maxx, maxy};
}

bool ObstacleGrid::circle_intersects_polygon(double cx, double cy, double radius,
                                             const std::vector<std::array<double, 2>>& polygon) const {
    // Check if circle with center (cx, cy) and given radius intersects the polygon
    
    // 1. Check if circle center is inside polygon
    bool inside = false;
    size_t n = polygon.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        double xi = polygon[i][0], yi = polygon[i][1];
        double xj = polygon[j][0], yj = polygon[j][1];
        
        if (((yi > cy) != (yj > cy)) &&
            (cx < (xj - xi) * (cy - yi) / (yj - yi) + xi)) {
            inside = !inside;
        }
    }
    if (inside) return true;
    
    // 2. Check if any polygon vertex is inside circle
    for (const auto& vertex : polygon) {
        double dx = vertex[0] - cx;
        double dy = vertex[1] - cy;
        if (dx * dx + dy * dy <= radius * radius) {
            return true;
        }
    }
    
    // 3. Check if circle intersects any polygon edge
    for (size_t i = 0; i < n; ++i) {
        size_t j = (i + 1) % n;
        const auto& p1 = polygon[i];
        const auto& p2 = polygon[j];
        
        // Find closest point on line segment to circle center
        double dx = p2[0] - p1[0];
        double dy = p2[1] - p1[1];
        double len_sq = dx * dx + dy * dy;
        
        if (len_sq == 0) continue;  // Degenerate edge
        
        // Parameter t for closest point on segment
        double t = std::max(0.0, std::min(1.0, 
            ((cx - p1[0]) * dx + (cy - p1[1]) * dy) / len_sq));
        
        // Closest point on segment
        double closest_x = p1[0] + t * dx;
        double closest_y = p1[1] + t * dy;
        
        // Distance from circle center to closest point
        double dist_x = cx - closest_x;
        double dist_y = cy - closest_y;
        
        if (dist_x * dist_x + dist_y * dist_y <= radius * radius) {
            return true;
        }
    }
    
    return false;
}

void ObstacleGrid::add_obstacle_to_grid(size_t obstacle_idx, const Obstacle& buffered_obstacle) {
    // For each radius level, check which grid cells intersect with the buffered obstacle
    for (size_t i = 0; i < radii_for_collision_detection_.size(); ++i) {
        double radius = radii_for_collision_detection_[i];
        double cell_size = radius;  // Cell size equals the radius

        // Get the clearance-buffered vertices (no additional radius buffering)
        auto buffered_vertices = buffered_obstacle.getVertices();

        // Get bounding box of the buffered obstacle
        auto bounds = get_bounds(buffered_vertices);

        // Expand bounds by radius to include all potentially intersecting cells
        double expanded_minx = bounds[0] - radius;
        double expanded_miny = bounds[1] - radius;
        double expanded_maxx = bounds[2] + radius;
        double expanded_maxy = bounds[3] + radius;

        // Determine grid cell range to check
        auto [min_cell_x, min_cell_y] = xy_to_grid_cell(expanded_minx, expanded_miny, cell_size);
        auto [max_cell_x, max_cell_y] = xy_to_grid_cell(expanded_maxx, expanded_maxy, cell_size);

        // Check each grid cell in the range
        for (int gx = min_cell_x; gx <= max_cell_x; ++gx) {
            for (int gy = min_cell_y; gy <= max_cell_y; ++gy) {
                // Calculate grid cell center
                double cell_center_x = (gx + 0.5) * cell_size;
                double cell_center_y = (gy + 0.5) * cell_size;

                // Check if circle with radius at cell center intersects obstacle
                if (circle_intersects_polygon(cell_center_x, cell_center_y, radius, buffered_vertices)) {
                    std::pair<int, int> cell = {gx, gy};
                    grids_[i][cell].push_back(obstacle_idx);
                }
            }
        }
    }
}

ObstacleList ObstacleGrid::get_original_obstacle_objects(const std::array<double, 2>& key, double radius) const {
    auto indices = get_obstacle_indices(key, radius);
    ObstacleList result;
    result.reserve(indices.size());

    for (size_t idx : indices) {
        if (idx < original_obstacles_.size()) {
            result.push_back(original_obstacles_[idx]);
        }
    }

    return result;
}

ObstacleList ObstacleGrid::get_buffered_obstacle_objects(const std::array<double, 2>& key, double radius) const {
    auto indices = get_obstacle_indices(key, radius);
    ObstacleList result;
    result.reserve(indices.size());

    for (size_t idx : indices) {
        if (idx < buffered_obstacles_.size()) {
            result.push_back(buffered_obstacles_[idx]);
        }
    }

    return result;
}

const ObstacleList& ObstacleGrid::get_all_original_obstacles() const {
    return original_obstacles_;
}

ObstacleList ObstacleGrid::get_all_buffered_obstacles(double radius) const {
    ObstacleList buffered_obstacles_custom_radius;
    for (const auto& obstacle : original_obstacles_){
        buffered_obstacles_custom_radius.push_back(obstacle.buffer(radius));
    }
    return buffered_obstacles_custom_radius;
}

const ObstacleList& ObstacleGrid::get_all_buffered_obstacles() const {
    return buffered_obstacles_;
}
