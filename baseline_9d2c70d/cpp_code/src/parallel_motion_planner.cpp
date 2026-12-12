// This file is included by parallel_motion_planner.hpp as template implementation
// Do not include this file directly - include parallel_motion_planner.hpp instead

#ifndef PARALLEL_MOTION_PLANNER_IMPL_HPP
#define PARALLEL_MOTION_PLANNER_IMPL_HPP

template<typename RobotType, typename BuildingBlocksType>
ParallelMotionPlanner<RobotType, BuildingBlocksType>::ParallelMotionPlanner(const std::string& json_filename)
    : MotionPlanner<RobotType, BuildingBlocksType>(json_filename),
      num_threads_(calculateOptimalThreads(this->getConfig().execution_threads)),
      solution_found_(false),
      first_solution_node_count_(0),
      winning_thread_id_(-1) {

    std::cout << "Parallel Motion Planner initialized:" << std::endl;
    std::cout << "  Requested threads: " << this->getConfig().execution_threads << std::endl;
    std::cout << "  Hardware threads: " << std::thread::hardware_concurrency() << std::endl;
    std::cout << "  Using threads: " << num_threads_ << std::endl;
}

template<typename RobotType, typename BuildingBlocksType>
ParallelMotionPlanner<RobotType, BuildingBlocksType>::ParallelMotionPlanner(const MotionPlannerConfig& config)
    : MotionPlanner<RobotType, BuildingBlocksType>(config),
      num_threads_(calculateOptimalThreads(config.execution_threads)),
      solution_found_(false),
      first_solution_node_count_(0),
      winning_thread_id_(-1) {

    std::cout << "Parallel Motion Planner initialized:" << std::endl;
    std::cout << "  Requested threads: " << config.execution_threads << std::endl;
    std::cout << "  Hardware threads: " << std::thread::hardware_concurrency() << std::endl;
    std::cout << "  Using threads: " << num_threads_ << std::endl;
}

template<typename RobotType, typename BuildingBlocksType>
unsigned int ParallelMotionPlanner<RobotType, BuildingBlocksType>::calculateOptimalThreads(int requested_threads) {
    unsigned int hardware_threads = std::thread::hardware_concurrency();

    if (hardware_threads == 0) {
        hardware_threads = 4;  // Reasonable default fallback
    }

    if (requested_threads <= 0) {
        return hardware_threads;
    }

    return std::min(static_cast<unsigned int>(requested_threads), hardware_threads);
}

template<typename RobotType, typename BuildingBlocksType>
std::vector<ThreadInitData<typename RobotType::StateType, typename RobotType::ActionType>>
ParallelMotionPlanner<RobotType, BuildingBlocksType>::generateThreadInitData(
    const StateType& initial_state, unsigned int num_states) {

    std::vector<ThreadInitData<StateType, ActionType>> init_data_vec;

    // For MSR robots, generate states with different actuator positions
    if constexpr (std::is_same_v<RobotType, MSR_Kinematic_Model> ||
                  std::is_same_v<RobotType, MSR_Dynamic_Model>) {

        // Reconstruct robot from initial state
        RobotType robot = RobotType::fromCompactState(initial_state);
        int num_links = robot.links.size();
        int initial_actuator_pos = initial_state.actuator_link;

        // Calculate positions to spread actuator across links
        // Include first link (0), last link (num_links-1), and evenly distributed intermediate positions
        std::vector<int> target_positions;

        if (num_states == 1) {
            // Single thread - use initial position
            target_positions.push_back(initial_actuator_pos);
        } else if (num_states == 2) {
            // Two threads - first and last link
            target_positions.push_back(0);
            target_positions.push_back(num_links - 1);
        } else {
            // Multiple threads - spread evenly including first and last
            for (unsigned int i = 0; i < num_states; ++i) {
                int pos = (i * (num_links - 1)) / (num_states - 1);
                target_positions.push_back(pos);
            }
        }

        // Generate init data for each target position
        for (int target_pos : target_positions) {
            ThreadInitData<StateType, ActionType> init_data;

            // Calculate actions needed to move actuator from initial position to target position
            int current_pos = initial_actuator_pos;
            RobotType temp_robot = RobotType::fromCompactState(initial_state);

            while (current_pos != target_pos) {
                ActionType action;
                if (current_pos < target_pos) {
                    action = ActionType::MF;  // Move Forward
                    current_pos++;
                } else {
                    action = ActionType::MB;  // Move Backward
                    current_pos--;
                }

                init_data.actions_to_state.push_back(action);
                temp_robot.actuator.do_action(action, &temp_robot);
            }

            // Get the final state after moving actuator
            init_data.start_state = temp_robot.toCompactState();

            // Calculate cost of action sequence using building blocks cost function
            init_data.cost_to_state = calculateActionSequenceCost(init_data.actions_to_state);

            init_data_vec.push_back(init_data);
        }
    } else {
        // For non-MSR robots, just use the initial state for all threads
        // (Can be extended for other robot types in the future)
        for (unsigned int i = 0; i < num_states; ++i) {
            ThreadInitData<StateType, ActionType> init_data;
            init_data.start_state = initial_state;
            init_data.cost_to_state = 0.0;
            init_data_vec.push_back(init_data);
        }
    }

    return init_data_vec;
}

template<typename RobotType, typename BuildingBlocksType>
double ParallelMotionPlanner<RobotType, BuildingBlocksType>::calculateActionSequenceCost(
    const std::vector<ActionType>& actions) {

    double total_cost = 0.0;

    // Get the building blocks instance to use its cost function
    auto* building_blocks = this->getBuildingBlocks();
    if (!building_blocks) {
        // Fallback: each action costs 1.0
        return static_cast<double>(actions.size());
    }

    // Start from initial state
    StateType current_state = this->getInitialRobot().toCompactState();

    // Apply each action and accumulate costs
    RobotType temp_robot = this->getInitialRobot();
    for (const auto& action : actions) {
        StateType prev_state = current_state;

        // Apply action
        temp_robot.actuator.do_action(action, &temp_robot);
        current_state = temp_robot.toCompactState();

        // Get cost from building blocks
        double action_cost = building_blocks->cost(current_state, prev_state, action);
        total_cost += action_cost;
    }

    return total_cost;
}

template<typename RobotType, typename BuildingBlocksType>
std::vector<typename RobotType::StateType>
ParallelMotionPlanner<RobotType, BuildingBlocksType>::applyActionSequence(
    RobotType& robot, const std::vector<ActionType>& actions) {

    std::vector<StateType> states;
    states.push_back(robot.toCompactState());  // Add initial state

    for (const auto& action : actions) {
        robot.actuator.do_action(action, &robot);
        states.push_back(robot.toCompactState());
    }

    return states;
}

template<typename RobotType, typename BuildingBlocksType>
void ParallelMotionPlanner<RobotType, BuildingBlocksType>::workerThread(
    int thread_id, const ThreadInitData<StateType, ActionType>& init_data) {

    std::cout << "[Thread " << thread_id << "] Starting search from actuator position "
              << init_data.start_state.actuator_link << std::endl;
    std::cout << "[Thread " << thread_id << "] Initialization cost: "
              << init_data.cost_to_state << std::endl;

    try {
        // Create a modified config for this thread
        // NOTE: We do NOT divide memory limit among threads because getCurrentMemoryUsageMB()
        // measures total process memory (VmRSS), not per-thread memory. All threads should
        // check against the same total limit to avoid false positives.
        MotionPlannerConfig thread_config = this->getConfig();

        if (thread_config.max_memory_mb < std::numeric_limits<double>::max()) {
            std::cout << "[Thread " << thread_id << "] Memory limit: "
                      << thread_config.max_memory_mb << " MB (shared process-wide limit)" << std::endl;
        }

        // Create a new planner instance for this thread with modified config
        MotionPlanner<RobotType, BuildingBlocksType> thread_planner(thread_config);

        // Set the initial robot state for this thread
        RobotType thread_robot = RobotType::fromCompactState(init_data.start_state);
        thread_planner.setInitialRobot(thread_robot);

        // Set a log prefix for this thread
        thread_planner.setLogPrefix("[Thread " + std::to_string(thread_id) + "] ");

        // Set the termination flag and node count tracker for 1000-node boundary feature
        thread_planner.setTerminationFlag(&solution_found_);
        thread_planner.setFirstSolutionNodeCount(&first_solution_node_count_);

        auto result = thread_planner.solve();

        if (result) {
            // Mark that a solution has been found and record node count
            bool expected = false;
            bool is_first_solution = solution_found_.compare_exchange_strong(expected, true);
            if (is_first_solution) {
                // First solution found - set the node count boundary
                first_solution_node_count_.store(result->node_expansions);
                std::cout << "[Thread " << thread_id << "] FIRST solution found at " 
                          << result->node_expansions << " nodes! Cost: "
                          << result->cost << " (+ init cost: " << init_data.cost_to_state
                          << " = total: " << (result->cost + init_data.cost_to_state) << ")"
                          << " - allowing other threads to reach next 1000-node boundary" << std::endl;
            } else {
                std::cout << "[Thread " << thread_id << "] Found solution! Cost: "
                          << result->cost << " (+ init cost: " << init_data.cost_to_state
                          << " = total: " << (result->cost + init_data.cost_to_state) << ")" << std::endl;
            }

            // Store this solution (all solutions are kept for comparison)
            std::lock_guard<std::mutex> lock(result_mutex_);

            // Combine initialization actions/states with solution
            std::shared_ptr<FinalPath<StateType, ActionType>> combined_result =
                std::make_shared<FinalPath<StateType, ActionType>>();

            // Add initialization actions and states
            combined_result->actions.insert(
                combined_result->actions.end(),
                init_data.actions_to_state.begin(),
                init_data.actions_to_state.end()
            );

            // Generate intermediate states for initialization actions
            RobotType temp_robot = this->getInitialRobot();
            std::vector<StateType> init_states = applyActionSequence(temp_robot, init_data.actions_to_state);

            // Add all init states except the last one (which is the start state of the thread planner)
            combined_result->states.insert(
                combined_result->states.end(),
                init_states.begin(),
                init_states.end() - 1
            );

            // Add solution actions and states
            combined_result->actions.insert(
                combined_result->actions.end(),
                result->actions.begin(),
                result->actions.end()
            );
            combined_result->states.insert(
                combined_result->states.end(),
                result->states.begin(),
                result->states.end()
            );

            // Compress actions to remove redundant MF/MB pairs
            size_t original_action_count = combined_result->actions.size();
            combined_result->actions = MSR_Utils::compress_actions(combined_result->actions);
            size_t compressed_action_count = combined_result->actions.size();
            
            if (compressed_action_count < original_action_count) {
                std::cout << "[Thread " << thread_id << "] Compressed actions: "
                          << original_action_count << " -> " << compressed_action_count
                          << " (removed " << (original_action_count - compressed_action_count) << " redundant actions)" << std::endl;
            }

            // Update cost and node expansions
            combined_result->cost = result->cost + init_data.cost_to_state;
            combined_result->node_expansions = result->node_expansions;

            // Store this solution for comparison
            all_solutions_.push_back({thread_id, combined_result});
            
            std::cout << "[Thread " << thread_id << "] Solution stored (total solutions: " 
                      << all_solutions_.size() << ")" << std::endl;
        } else {
            std::cout << "[Thread " << thread_id << "] No solution found." << std::endl;
        }

    } catch (const std::exception& e) {
        std::cerr << "[Thread " << thread_id << "] Error: " << e.what() << std::endl;
    }
}

template<typename RobotType, typename BuildingBlocksType>
std::shared_ptr<FinalPath<typename RobotType::StateType, typename RobotType::ActionType>>
ParallelMotionPlanner<RobotType, BuildingBlocksType>::solve() {

    std::cout << "\n=== Starting Parallel Motion Planning ===" << std::endl;
    std::cout << "Number of threads: " << num_threads_ << std::endl;

    auto start_time = std::chrono::high_resolution_clock::now();

    // Get initial state
    StateType initial_state = this->getInitialRobot().toCompactState();

    // Generate thread initialization data
    auto init_data_vec = generateThreadInitData(initial_state, num_threads_);

    std::cout << "\nThread initialization data generated:" << std::endl;
    for (size_t i = 0; i < init_data_vec.size(); ++i) {
        std::cout << "  Thread " << i << ": actuator at link "
                  << init_data_vec[i].start_state.actuator_link
                  << ", init actions: " << init_data_vec[i].actions_to_state.size()
                  << ", init cost: " << init_data_vec[i].cost_to_state << std::endl;
    }

    // Reset state
    solution_found_.store(false);
    first_solution_node_count_.store(0);
    all_solutions_.clear();
    best_result_ = nullptr;
    winning_thread_id_ = -1;

    // Launch worker threads
    std::vector<std::thread> threads;
    threads.reserve(num_threads_);

    std::cout << "\nLaunching " << num_threads_ << " worker threads..." << std::endl;

    for (unsigned int i = 0; i < num_threads_; ++i) {
        threads.emplace_back(&ParallelMotionPlanner::workerThread, this, i, init_data_vec[i]);
    }

    // Wait for all threads to complete
    std::cout << "Waiting for threads to complete..." << std::endl;
    std::cout.flush();
    
    for (size_t i = 0; i < threads.size(); ++i) {
        if (threads[i].joinable()) {
            std::cout << "  Joining thread " << i << "..." << std::endl;
            std::cout.flush();
            threads[i].join();
            std::cout << "  Thread " << i << " joined." << std::endl;
            std::cout.flush();
        }
    }
    std::cout << "All threads joined." << std::endl;
    std::cout.flush();

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

    std::cout << "\n=== Parallel Motion Planning Complete ===" << std::endl;
    std::cout << "Total time: " << duration.count() / 1000.0 << " seconds" << std::endl;

    // Select the best solution from all collected solutions
    if (!all_solutions_.empty()) {
        std::cout << "\nCollected " << all_solutions_.size() << " solution(s):" << std::endl;
        
        // Find the solution with lowest cost
        auto best_it = all_solutions_.begin();
        for (auto it = all_solutions_.begin(); it != all_solutions_.end(); ++it) {
            std::cout << "  Thread " << it->first << ": cost = " << it->second->cost 
                      << ", nodes = " << it->second->node_expansions << std::endl;
            
            if (it->second->cost < best_it->second->cost) {
                best_it = it;
            }
        }
        
        best_result_ = best_it->second;
        winning_thread_id_ = best_it->first;
        
        std::cout << "\nBest solution selected: Thread " << winning_thread_id_ << std::endl;
        std::cout << "Total cost: " << best_result_->cost << std::endl;
        std::cout << "Total actions: " << best_result_->actions.size() << std::endl;
        std::cout << "Node expansions: " << best_result_->node_expansions << std::endl;
    } else {
        std::cout << "No solution found by any thread." << std::endl;
    }

    return best_result_;
}

#endif // PARALLEL_MOTION_PLANNER_IMPL_HPP
