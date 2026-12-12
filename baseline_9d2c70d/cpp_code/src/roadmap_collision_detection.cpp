#include "roadmap_collision_detection.hpp"
#include "msr_kinematic_model.hpp"
#include "roadmap.hpp"
#include <cmath>
#include <type_traits>
#include <memory>

// Constructor using existing ObstacleGrid
template <typename RobotType>
RoadMapCollisionDetection<RobotType>::RoadMapCollisionDetection(
    ObstacleGrid &obstacle_grid) {
        obstacle_grid_ = std::make_unique<ObstacleGrid>(obstacle_grid);
    }

/// Constructor creating ObstacleGrid from obstacles and borders
template <typename RobotType>
RoadMapCollisionDetection<RobotType>::RoadMapCollisionDetection(
    const ObstacleList& obstacles,
    const std::array<double, 4>& borders,
    double clearance) {

    // Use precomputed link radii for obstacle grid initialization
    // These are computed once during MSR_Kinematic_Model::initialize()
    // and represent the exact max distance from centroid to vertices
    double min_robot_radius = MSR_Kinematic_Model::contracted_link_radius;
    double max_robot_radius = MSR_Kinematic_Model::extended_link_radius;

    // Create ObstacleGrid - it will handle buffering internally with caching
    obstacle_grid_ = std::make_unique<ObstacleGrid>(min_robot_radius, max_robot_radius,
                                                      clearance, borders, obstacles);

    // Get buffered obstacles from the grid and precompute polygons
    // The grid maintains both original and buffered obstacles with matching indices
    const auto& buffered_obstacles = obstacle_grid_->get_all_buffered_obstacles();

    all_obstacles_.reserve(buffered_obstacles.size());
    precomputed_obstacle_polys_.reserve(buffered_obstacles.size());

    for (const auto& buffered_obstacle : buffered_obstacles) {
        // Get vertices from buffered obstacle (already has clearance applied)
        auto vertices = buffered_obstacle.getVertices();
        all_obstacles_.push_back(vertices);

        // Precompute obstacle polygons for fast collision checking
        std::vector<std::array<double, 3>> obstacle_3d;
        obstacle_3d.reserve(vertices.size());
        for (const auto& p : vertices) {
            obstacle_3d.push_back({p[0], p[1], 0.0});
        }
        precomputed_obstacle_polys_.push_back(ConvexPoly::from_vertices(obstacle_3d));
    }
}

template <typename RobotType>
template <typename OtherRobotType>
RoadMapCollisionDetection<RobotType>::RoadMapCollisionDetection(
    const RoadMapCollisionDetection<OtherRobotType>& other)
    : obstacle_grid_(std::make_unique<ObstacleGrid>(*other.get_obstacle_grid())),
      precomputed_obstacle_polys_(other.get_precomputed_obstacle_polys()),
      all_obstacles_(other.get_all_obstacles()) {
    // No cache for roadmap collision detection
}

// Helper trait to detect shared_ptr
template<typename T>
struct is_shared_ptr : std::false_type {};

template<typename T>
struct is_shared_ptr<std::shared_ptr<T>> : std::true_type {};

// Helper to get pose from state (handles both shared_ptr and direct types)
template<typename T>
const auto& get_pose_helper(const T& state, std::true_type /* is_shared_ptr */) {
    return state->getPose();
}

template<typename T>
const auto& get_pose_helper(const T& state, std::false_type /* not_shared_ptr */) {
    return state.getPose();
}

template <typename RobotType>
bool RoadMapCollisionDetection<RobotType>::is_state_in_collision(RobotType& state) {
    // For Roadmap nodes, check if the position (as a circle with MSR radius) is in collision
    const auto& pose = get_pose_helper(state, is_shared_ptr<RobotType>{});
    std::array<double, 2> position = {pose.position[0], pose.position[1]};

    // Use MSR max radius for collision checking
    // Note: The precomputed_obstacle_polys_ already include clearance buffering,
    // so we only need the robot radius here
    double radius = MSR_Kinematic_Model::rmax;

    // Check borders first
    auto borders = this->get_borders();
    if (position[0] - radius < borders[0] || position[0] + radius > borders[1] ||
        position[1] - radius < borders[2] || position[1] + radius > borders[3]) {
        return true;  // Collision with border
    }

    // Get nearby obstacles using spatial indexing
    auto obstacle_indices = obstacle_grid_->get_obstacle_indices(position, radius);

    // Check collision with each nearby obstacle using efficient circle-polygon test
    // The precomputed polygons are already buffered with clearance
    for (size_t idx : obstacle_indices) {
        if (CollisionUtils::circle_intersects_polygon(position, radius, precomputed_obstacle_polys_[idx])) {
            return true;
        }
    }

    return false;
}

template <typename RobotType>
bool RoadMapCollisionDetection<RobotType>::check_edge_collision(RobotType& state1, RobotType& state2) {
    // Create a rectangular swept volume between the two positions
    const auto& pose1 = get_pose_helper(state1, is_shared_ptr<RobotType>{});
    const auto& pose2 = get_pose_helper(state2, is_shared_ptr<RobotType>{});

    std::array<double, 2> pos1 = {pose1.position[0], pose1.position[1]};
    std::array<double, 2> pos2 = {pose2.position[0], pose2.position[1]};

    // Use MSR max radius for collision checking
    // Note: The precomputed_obstacle_polys_ already include clearance buffering
    double radius = MSR_Kinematic_Model::rmax;

    // Create swept rectangle (or circle if positions are too close)
    auto rect_2d = CollisionUtils::create_swept_rectangle(pos1, pos2, radius);

    // Convert to 3D for collision checking
    std::vector<std::array<double, 3>> rect_3d;
    rect_3d.reserve(rect_2d.size());
    for (const auto& p : rect_2d) {
        rect_3d.push_back({p[0], p[1], 0.0});
    }

    // Use the inherited is_polygon_in_collision method which checks buffered obstacles
    return this->is_polygon_in_collision(rect_3d);
}

template <typename RobotType>
bool RoadMapCollisionDetection<RobotType>::collision_detection(RobotType& current_state,
                                               RobotType* prev_state) {
    // Check current state (ensure_updated is called inside is_state_in_collision)
    if (is_state_in_collision(current_state)) {
        return true;
    }

    // If no previous state, we're done
    if (prev_state == nullptr) {
        return false;
    }

    // Check previous state (ensure_updated is called inside is_state_in_collision)
    if (is_state_in_collision(*prev_state)) {
        return true;
    }

    // Check edge
    return check_edge_collision(*prev_state, current_state);
}

// Explicit template instantiations
template class RoadMapCollisionDetection<Roadmap::Roadmap_node>;
template class RoadMapCollisionDetection<std::shared_ptr<Roadmap::Roadmap_node>>;
