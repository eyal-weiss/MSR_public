#pragma once

#include "motion_planner.hpp"
#include "utilities.hpp"
#include <vector>
#include <thread>
#include <atomic>
#include <mutex>
#include <memory>
#include <functional>
#include <algorithm>
#include <iostream>
#include <chrono>
#include <string>
#include <limits>

/**
 * @brief Structure to hold separate thread initialization data
 *
 * Contains the actions needed to reach a starting state and the initial state itself
 */
template<typename StateType, typename ActionType>
struct ThreadInitData {
    std::vector<ActionType> actions_to_state;  // Actions from given initial state to thread start state
    StateType start_state;                       // The starting state for this thread
    double cost_to_state;                        // Cost to reach this state from the original initial state
};

/**
 * @brief Parallel motion planner that runs multiple planners concurrently
 *
 * Inherits from MotionPlanner and extends it with parallel execution capabilities.
 * Spawns N threads with different initial states (e.g., different actuator positions)
 * and terminates all threads when the first solution is found.
 *
 * @tparam RobotType The robot class (MSR_Kinematic_Model, MSR_Dynamic_Model, etc.)
 * @tparam BuildingBlocksType The building blocks class
 */
template<typename RobotType, typename BuildingBlocksType>
class ParallelMotionPlanner : public MotionPlanner<RobotType, BuildingBlocksType> {
private:
    using StateType = typename RobotType::StateType;
    using ActionType = typename RobotType::ActionType;

    unsigned int num_threads_;
    std::atomic<bool> solution_found_;
    std::atomic<int> first_solution_node_count_;  // Node count when first solution found
    std::mutex result_mutex_;

    // Result data - now stores all solutions to select best one
    std::vector<std::pair<int, std::shared_ptr<FinalPath<StateType, ActionType>>>> all_solutions_;  // (thread_id, solution) pairs
    std::shared_ptr<FinalPath<StateType, ActionType>> best_result_;
    int winning_thread_id_;

public:
    /**
     * @brief Constructor from JSON filename
     */
    explicit ParallelMotionPlanner(const std::string& json_filename);

    /**
     * @brief Constructor from config struct
     */
    explicit ParallelMotionPlanner(const MotionPlannerConfig& config);

    /**
     * @brief Solve using parallel execution
     *
     * Creates N threads with different initial states, runs them in parallel,
     * and returns the first solution found. Automatically terminates other threads
     * when a solution is found.
     *
     * @return Combined path from original initial state to goal, including
     *         initialization actions and states from winning thread
     */
    std::shared_ptr<FinalPath<StateType, ActionType>> solve();

    /**
     * @brief Get the number of threads being used
     */
    unsigned int getNumThreads() const { return num_threads_; }

    /**
     * @brief Get the ID of the thread that found the solution
     */
    int getWinningThreadId() const { return winning_thread_id_; }

private:
    /**
     * @brief Calculate optimal number of threads
     *
     * Takes minimum of requested threads and hardware concurrency
     */
    unsigned int calculateOptimalThreads(int requested_threads);

    /**
     * @brief Generate thread initialization data for MSR robots
     *
     * Creates different initial states with actuator spread across links.
     * For MSR robots, generates states with actuator at different positions
     * (first link, last link, and evenly distributed intermediate positions).
     *
     * @param initial_state The original initial state
     * @param num_states Number of different initial states to generate
     * @return Vector of thread initialization data
     */
    std::vector<ThreadInitData<StateType, ActionType>> generateThreadInitData(
        const StateType& initial_state, unsigned int num_states);

    /**
     * @brief Worker function for a single thread
     *
     * Runs motion planning starting from a given state and monitors the
     * atomic flag to terminate early if another thread finds a solution.
     *
     * @param thread_id Unique identifier for this thread
     * @param init_data Initialization data (actions and start state)
     */
    void workerThread(int thread_id, const ThreadInitData<StateType, ActionType>& init_data);

    /**
     * @brief Calculate cost of an action sequence for MSR robots
     *
     * @param actions Vector of actions
     * @return Total cost of executing all actions
     */
    double calculateActionSequenceCost(const std::vector<ActionType>& actions);

    /**
     * @brief Apply a sequence of actions to get from one state to another
     *
     * @param robot The robot to apply actions to
     * @param actions Vector of actions to apply
     * @return Vector of intermediate states (including final state)
     */
    std::vector<StateType> applyActionSequence(
        RobotType& robot, const std::vector<ActionType>& actions);
};

// Type aliases for convenience
using ParallelMotionPlannerMSR = ParallelMotionPlanner<MSR_Kinematic_Model, BuildingBlocks>;
using ParallelMotionPlannerDynamic = ParallelMotionPlanner<MSR_Dynamic_Model, BuildingBlocks_Dynamic>;

// Include implementation
#include "../src/parallel_motion_planner.cpp"
