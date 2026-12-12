#pragma once

#include "collision_detection.hpp"
#include "roadmap.hpp"

/**
 * @brief Main collision detection class for Roadmap.
 * 
 * @tparam RobotType The Roadmap robot type
 */
template<typename RobotType = Roadmap::Roadmap_node>
class RoadMapCollisionDetection : public ICollisionDetection<RobotType> {
public:
    /**
     * @brief Constructor.
     */
    RoadMapCollisionDetection(
        ObstacleGrid &obstacle_grid);

    RoadMapCollisionDetection(
        const ObstacleList& obstacles,
        const std::array<double, 4>& borders,
        double clearance = 5.0);

    /**
     * @brief Constructor from existing collision detector.
     * 
     * Shares the obstacle grid data from another collision detector.
     * 
     * @tparam OtherRobotType The robot type of the source collision detector
     * @param other Existing collision detector to copy data from
     */
    template<typename OtherRobotType>
    RoadMapCollisionDetection(const RoadMapCollisionDetection<OtherRobotType>& other);

    /**
     * @brief Check if robot state is in collision.
     */
    bool collision_detection(RobotType& current_state,
                            RobotType* prev_state = nullptr) override;

    /**
     * @brief Check if a single state is in collision.
     */
    bool is_state_in_collision(RobotType& state) override;

    /**
     * @brief Check if an edge between two states is in collision.
     */
    bool check_edge_collision(RobotType& state1, RobotType& state2) override;

    std::optional<bool> check_cache(const std::vector<std::string>& seq1,
                                           const std::vector<std::string>& seq2) override {
        return std::nullopt;  // Roadmap doesn't use cache
    }

protected:
    /**
     * @brief Get obstacle grid.
     */
    const ObstacleGrid* get_obstacle_grid() const override { return obstacle_grid_.get(); }

    /**
     * @brief Get precomputed obstacle polygons.
     */
    const std::vector<ConvexPoly>& get_precomputed_obstacle_polys() const override { return precomputed_obstacle_polys_; }

    /**
     * @brief Get all obstacles (for sharing with other collision detectors).
     */
    const std::vector<std::vector<std::array<double, 2>>>& get_all_obstacles() const { return all_obstacles_; }

private:
    // Allow other template instantiations to access private members
    template<typename> friend class RoadMapCollisionDetection;

    std::unique_ptr<ObstacleGrid> obstacle_grid_;

    // Precomputed obstacle polygons for fast collision checking
    std::vector<ConvexPoly> precomputed_obstacle_polys_;
    std::vector<std::vector<std::array<double, 2>>> all_obstacles_;  // Store original 2D obstacles
};
