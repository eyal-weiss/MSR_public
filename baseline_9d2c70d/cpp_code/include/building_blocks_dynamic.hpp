#pragma once

#include "building_blocks.hpp"
#include "msr_dynamic_model.hpp"
#include <memory>

/**
 * @brief Building blocks for MSR Dynamic Model
 * 
 * Extends BuildingBlocksBase for dynamic model with specific dynamics query support
 */
class BuildingBlocks_Dynamic : public BuildingBlocksBase<MSR_Dynamic_Model, CompactState_MSR, Actions_MSR> {
public:
    using RobotType = MSR_Dynamic_Model;
    using StateType = CompactState_MSR;
    using ActionType = Actions_MSR;

    // Physical parameters (inherited conceptually from BuildingBlocks)
    double length_of_extension;
    double bend_angle;
    double move_cost;
    double relative_move_actuator_cost;  // Relative cost multiplier for MF, MB, O actions
    double inv_length_of_extension;
    double inv_bend_angle;

    /**
     * @brief Constructor
     */
    BuildingBlocks_Dynamic(
        const LinkPose& goal,
        double goal_tolerance_radius,
        double goal_orientation_tolerance_angle,
        double move_cost_val,
        double relative_move_actuator_cost_val = 1.0);

    /**
     * @brief Heuristic function using Euclidean distance.
     */
    double heuristic(const Node<CompactState_MSR, Actions_MSR>& node) const override;

    /**
     * @brief Successors function using dynamic model
     */
    std::vector<std::tuple<Actions_MSR, CompactState_MSR, double>>
    successors(const Node<CompactState_MSR, Actions_MSR>& node) const override;

    /**
     * @brief Check if node represents goal state.
     */
    bool is_goal(const Node<CompactState_MSR, Actions_MSR>& node) const override;

    /**
     * @brief Set the dynamics query callback for the dynamic model
     */
    void setDynamicsQuery(MSR_Dynamic_Model::DynamicsQueryFn callback);

    /**
     * @brief Set the dynamics query object for the dynamic model
     */
    void setDynamicsQueryObject(std::shared_ptr<msr_dynamics_query> query_obj);

    /**
     * @brief Get the dynamics query object
     */
    std::shared_ptr<msr_dynamics_query> getDynamicsQueryObject() const;

protected:
    /**
     * @brief Filter actions based on previous action.
     */
    std::vector<Actions_MSR> filter_actions(
        const std::vector<Actions_MSR>& actions,
        const Actions_MSR* last_action) const;

private:
    MSR_Dynamic_Model::DynamicsQueryFn dynamics_query_;
    std::shared_ptr<msr_dynamics_query> query_obj_;
};
