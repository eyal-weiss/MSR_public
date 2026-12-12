#pragma once

#include "astar_planner.hpp"  // Includes both A* and MHA*
#include "beam_planner.hpp"   // Beam Search planner
#include "building_blocks.hpp"
#include "obstacle_aware_distance.hpp"
#include "building_blocks_dynamic.hpp"
#include "msr_kinematic_model.hpp"
#include "msr_dynamic_model.hpp"
#include "obstacle.hpp"
#include "roadmap.hpp"  // Must be after obstacle.hpp to get BuildingBlocks_Roadmap
#include "json_config_parser.hpp"  // JSON configuration parser
#include "msr_collision_detection.hpp"
#include "msr_abstracted_collision_detection.hpp"
#include "msr_actuator_only_collision_detection.hpp"
#include <string>
#include <memory>
#include <type_traits>

/**
 * @brief High-level motion planner that integrates A* or MHA*, building blocks, and MSR kinematics
 *
 * Now simplified - StateType and ActionType are automatically derived from RobotType and BuildingBlocksType.
 * Just specify RobotType and BuildingBlocksType as template parameters.
 *
 * @tparam RobotType The robot class (MSR_Kinematic_Model, MSRPoint, etc.)
 * @tparam BuildingBlocksType The building blocks class (BuildingBlocks, BuildingBlocks_MSR, etc.)
 */
template<typename RobotType, typename BuildingBlocksType>
class MotionPlanner {
private:
    // Extract StateType and ActionType from RobotType
    using StateType = typename RobotType::StateType;
    using ActionType = typename RobotType::ActionType;

    MotionPlannerConfig config_;
    RobotType initial_robot_;
    std::unique_ptr<BuildingBlocksType> building_blocks_;
    std::unique_ptr<Agent<StateType, ActionType>> planner_;  // Base pointer for A*, MHA*, and Beam Search
    bool using_mhastar_ = false;      // Track if using MHA* planner
    bool using_beam_search_ = false;  // Track if using Beam Search planner

public:
    /**
     * @brief Constructor that initializes from JSON file
     *
     * @param json_filename Path to JSON configuration file
     */
    explicit MotionPlanner(const std::string& json_filename);

    /**
     * @brief Constructor that initializes from config struct
     *
     * @param config Configuration struct
     */
    explicit MotionPlanner(const MotionPlannerConfig& config);

    /**
     * @brief Solve the motion planning problem
     *
     * @return Final path if solution found, nullptr otherwise
     */
    std::shared_ptr<FinalPath<StateType, ActionType>> solve();

    /**
     * @brief Convert action to string representation
     */
    std::string actionToString(ActionType action) const;

    /**
     * @brief Get the initial robot state
     */
    const RobotType& getInitialRobot() const { return initial_robot_; }

    /**
     * @brief Get the configuration
     */
    const MotionPlannerConfig& getConfig() const { return config_; }

    /**
     * @brief Get number of nodes expanded in last search
     */
    int getExpandedNodes() const;

    /**
     * @brief Set the initial robot state (overrides default from config)
     */
    void setInitialRobot(const RobotType& robot) {
        initial_robot_ = robot;
    }

    /**
     * @brief Set an expansion callback for A* search
     *
     * The callback is invoked for each node expansion with: (node, f_value, g_value, h_value)
     * Only works with standard A* planner, not MHA*.
     */
    void setExpansionCallback(std::function<void(const Node<StateType, ActionType>&, double, double, double)> callback);

    /**
     * @brief Set a prefix for all log messages (e.g., "Waypoint 3/5: ")
     */
    void setLogPrefix(const std::string& prefix);

    /**
     * @brief Set termination flag for early stopping
     */
    void setTerminationFlag(std::atomic<bool>* flag);

    /**
     * @brief Set first solution node count for 1000-node boundary feature
     */
    void setFirstSolutionNodeCount(std::atomic<int>* node_count);

    /**
     * @brief Get the building blocks instance
     */
    BuildingBlocksType* getBuildingBlocks() {
        return building_blocks_.get();
    }

private:
    /**
     * @brief Initialize the motion planner components
     */
    void initialize();
    
    /**
     * @brief Common initialization logic for collision detection
     */
    void initializeCollisionDetection();
    
    /**
     * @brief Print initialization summary
     */
    void printInitializationSummary(const std::string& robot_type_name);
};

// Forward declarations for MSR_Actuator_Only (avoid circular include)
class MSR_Actuator_Only;
class BuildingBlocks_ActuatorOnly;

// Type aliases for convenience (now simpler with only 2 template params!)
using MotionPlannerMSR = MotionPlanner<MSR_Kinematic_Model, BuildingBlocks>;
using MotionPlannerDynamic = MotionPlanner<MSR_Dynamic_Model, BuildingBlocks_Dynamic>;
using MotionPlannerRoadmap = MotionPlanner<RoadmapRobot, BuildingBlocks_Roadmap>;
using MotionPlannerActuatorOnly = MotionPlanner<MSR_Actuator_Only, BuildingBlocks_ActuatorOnly>;

// ============================================================================
// Template Implementation
// ============================================================================

#include "msr_collision_detection.hpp"
// #include "collision_detection_fcl.hpp"  // FCL integration not yet implemented

// Helper classes for type-specific action string conversion
template<typename StateType, typename ActionType>
class TypedAstarAgent : public AstarAgent<StateType, ActionType> {
public:
    using AstarAgent<StateType, ActionType>::AstarAgent;
    std::string getActionString(const ActionType& action) const override;
};

template<typename StateType, typename ActionType>
class TypedMHAstarAgent : public MHAstarAgent<StateType, ActionType> {
public:
    using MHAstarAgent<StateType, ActionType>::MHAstarAgent;
    std::string getActionString(const ActionType& action) const override;
};

template<typename StateType, typename ActionType>
class TypedBeamAgent : public BeamAgent<StateType, ActionType> {
public:
    using BeamAgent<StateType, ActionType>::BeamAgent;
    std::string getActionString(const ActionType& action) const override;
};

// Generic implementations that work for all action types
template<typename StateType, typename ActionType>
std::string TypedAstarAgent<StateType, ActionType>::getActionString(const ActionType& action) const {
    return toString(action);   // Call free function for enum class (ADL)
}

template<typename StateType, typename ActionType>
std::string TypedMHAstarAgent<StateType, ActionType>::getActionString(const ActionType& action) const {
    return toString(action);   // Call free function for enum class (ADL)
}

template<typename StateType, typename ActionType>
std::string TypedBeamAgent<StateType, ActionType>::getActionString(const ActionType& action) const {
    return toString(action);   // Call free function for enum class (ADL)
}

// Template implementations
template<typename RobotType, typename BuildingBlocksType>
MotionPlanner<RobotType, BuildingBlocksType>::MotionPlanner(const std::string& json_filename)
    : config_(MotionPlannerConfig::fromJsonFile(json_filename)),
      initial_robot_() {
    initialize();
}

template<typename RobotType, typename BuildingBlocksType>
MotionPlanner<RobotType, BuildingBlocksType>::MotionPlanner(const MotionPlannerConfig& config)
    : config_(config),
      initial_robot_() {
    initialize();
}

// Common collision detection initialization
template<typename RobotType, typename BuildingBlocksType>
void MotionPlanner<RobotType, BuildingBlocksType>::initializeCollisionDetection() {
    if (config_.obstacles.empty()) {
        return;
    }

    // Roadmap uses its own collision detection through obstacle_grid
    if constexpr (std::is_same_v<BuildingBlocksType, BuildingBlocks_Roadmap>) {
        // Roadmap collision detection is handled internally
        std::cout << "  - Roadmap collision detection enabled with " << config_.obstacles.size() << " obstacles" << std::endl;
    } else if constexpr (std::is_same_v<BuildingBlocksType, BuildingBlocks_ActuatorOnly>) {
        // Use specialized collision detection for actuator-only robot
        auto collision_detector = std::make_shared<MSRActuatorOnlyCollisionDetection>(
            config_.obstacles,
            config_.borders,
            config_.clearance,
            config_.collision_cache_flag
        );
        collision_detector->set_quick_collision_detection(config_.quick_collision_detection);
        building_blocks_->set_collision_detector(collision_detector);
        std::cout << "  - Actuator-Only collision detection enabled with " << config_.obstacles.size() << " obstacles" << std::endl;
        if (config_.collision_cache_flag) {
            std::cout << "  - Collision caching enabled" << std::endl;
        }
        std::cout << "  - Quick collision detection: " << (config_.quick_collision_detection ? "enabled" : "disabled") << std::endl;
    } else {
        // Check if partial abstraction robot type is requested
        bool use_partial_abstraction = (config_.robot_type == "MSR_Partial_Abstraction");
        
        if (use_partial_abstraction) {
            // Use abstracted collision detection with partial abstraction parameters
            auto collision_detector = std::make_shared<MSRAbstractedCollisionDetection<RobotType>>(
                config_.obstacles,
                config_.borders,
                config_.clearance,
                config_.partial_abstraction_num_links,
                config_.partial_abstraction_check_end_effector,
                config_.partial_abstraction_randomly_select_link,
                false,  // disable_link_selection_cache (use cache for performance)
                config_.partial_abstraction_collision_cache_enabled,
                config_.partial_abstraction_reselect_links_every_call,
                config_.random_seed  // Use random seed from configuration
            );
            // When using partial abstraction as the MAIN robot, we can cache non-collisions
            // because we're treating the selected links as the definitive collision check
            collision_detector->set_is_abstracted(false);
            collision_detector->set_quick_collision_detection(config_.quick_collision_detection);
            building_blocks_->set_collision_detector(collision_detector);
            std::cout << "  - Partial Abstraction collision detection enabled with " << config_.obstacles.size() << " obstacles" << std::endl;
            std::cout << "  - Checking " << config_.partial_abstraction_num_links << " links per collision check" << std::endl;
            if (config_.partial_abstraction_check_end_effector) {
                std::cout << "  - End effector always checked" << std::endl;
            }
            if (config_.partial_abstraction_randomly_select_link) {
                if (config_.partial_abstraction_reselect_links_every_call) {
                    std::cout << "  - Links randomly selected on EVERY collision check (non-deterministic)" << std::endl;
                } else {
                    std::cout << "  - Links randomly selected (deterministic based on state hash)" << std::endl;
                }
            }
            if (config_.partial_abstraction_collision_cache_enabled) {
                std::cout << "  - Collision caching enabled" << std::endl;
            }
            std::cout << "  - Quick collision detection: " << (config_.quick_collision_detection ? "enabled" : "disabled") << std::endl;
        } else {
            // Use SAT collision detection for MSR robots
            auto collision_detector = std::make_shared<MSRCollisionDetection<RobotType>>(
                config_.obstacles,
                config_.borders,
                config_.clearance,
                config_.collision_cache_flag
            );
            collision_detector->set_quick_collision_detection(config_.quick_collision_detection);
            building_blocks_->set_collision_detector(collision_detector);
            std::cout << "  - SAT collision detection enabled with " << config_.obstacles.size() << " obstacles" << std::endl;
            if (config_.collision_cache_flag) {
                std::cout << "  - Collision caching enabled" << std::endl;
            }
            std::cout << "  - Quick collision detection: " << (config_.quick_collision_detection ? "enabled" : "disabled") << std::endl;
        }
    }
}

// Common initialization summary printing
template<typename RobotType, typename BuildingBlocksType>
void MotionPlanner<RobotType, BuildingBlocksType>::printInitializationSummary(const std::string& robot_type_name) {
    std::cout << "  - Robot type: " << robot_type_name << std::endl;
    std::cout << "  - Robot: " << config_.number_of_links << " links" << std::endl;
    std::cout << "  - Goal: [" << config_.goal_position[0] << ", "
              << config_.goal_position[1] << ", " << config_.goal_position[2] << "]" << std::endl;
    std::cout << "  - A* Weight: " << config_.astar_weight << std::endl;
    std::cout << "  - Max nodes: " << config_.max_nodes << std::endl;
    if (config_.max_memory_mb > 0) {
        std::cout << "  - Max memory: " << config_.max_memory_mb << " MB" << std::endl;
    }
    if (config_.max_runtime_seconds > 0) {
        std::cout << "  - Max runtime: " << config_.max_runtime_seconds << " seconds" << std::endl;
    }
    std::cout.flush();
}

// Helper to determine robot type name at compile time
template<typename RobotType>
constexpr const char* getRobotTypeName() {
    if constexpr (std::is_same_v<RobotType, MSR_Kinematic_Model>) {
        return "MSR_Kinematic_Model";
    } else if constexpr (std::is_same_v<RobotType, MSR_Dynamic_Model>) {
        return "MSR_Dynamic_Model";
    } else if constexpr (std::is_same_v<RobotType, MSR_Actuator_Only>) {
        return "MSR_Actuator_Only";
    } else {
        return "Unknown Robot Type";
    }
}

// Helper trait to detect if BuildingBlocksType has get_mhastar_heuristics() method
template<typename T, typename = void>
struct has_mhastar_support : std::false_type {};

template<typename T>
struct has_mhastar_support<T, std::void_t<decltype(std::declval<T>().get_mhastar_heuristics())>> : std::true_type {};

// Unified initialization for all robot types
template<typename RobotType, typename BuildingBlocksType>
inline void MotionPlanner<RobotType, BuildingBlocksType>::initialize() {
    // Create initial robot state
    initial_robot_ = RobotType(config_);

    // Create goal LinkPose (link_id = -1 means end effector)
    LinkPose goal_pose(config_.goal_position, config_.goal_orientation, -1);

    // Create building blocks
    building_blocks_ = std::make_unique<BuildingBlocksType>(
        goal_pose,
        config_.tolerance_radius,           // goal_tolerance_radius
        config_.orientation_tolerance_rad,  // goal_orientation_tolerance_angle
        1.0,                                // move_cost
        config_.relative_move_actuator_cost // relative_move_actuator_cost
    );

    // Set up dynamics query for BuildingBlocks_Dynamic
    if constexpr (std::is_same_v<BuildingBlocksType, BuildingBlocks_Dynamic>) {
        auto query_obj = std::make_shared<msr_dynamics_query>();
        building_blocks_->setDynamicsQueryObject(query_obj);
    }

    // Common collision detection initialization
    initializeCollisionDetection();

    // Set FK cache mode
    if constexpr (std::is_same_v<BuildingBlocksType, BuildingBlocks>) {
        if (config_.fk_cache_mode > 0) {
            building_blocks_->set_fk_cache_mode(config_.fk_cache_mode);
            std::cout << "  - FK cache mode: " << config_.fk_cache_mode << std::endl;
        }
    }

    // Set min_actuator_link for progressive actuator range restriction
    if constexpr (std::is_same_v<BuildingBlocksType, BuildingBlocks>) {
        if (config_.min_actuator_link > 0) {
            building_blocks_->set_min_actuator_link(config_.min_actuator_link);
            std::cout << "  - min_actuator_link: " << config_.min_actuator_link << std::endl;
        }
    }

    // Initialize partial abstraction heuristic ONLY if explicitly requested via heuristic type
    // AND NOT if the robot itself is using partial abstraction (in that case, use Euclidean heuristic)
    if constexpr (std::is_same_v<BuildingBlocksType, BuildingBlocks>) {
        bool use_partial_abstraction_robot = (config_.robot_type == "MSR_Partial_Abstraction");
        bool use_partial_abstraction_heuristic = (config_.astar_heuristic == "PartialAbstraction");
        
        if (!use_partial_abstraction_robot && use_partial_abstraction_heuristic &&
            (config_.partial_abstraction_num_links > 0 ||
             config_.partial_abstraction_check_end_effector ||
             config_.partial_abstraction_randomly_select_link)) {
            building_blocks_->initialize_partial_abstraction_heuristic(
                config_.partial_abstraction_num_links,
                config_.partial_abstraction_check_end_effector,
                config_.partial_abstraction_randomly_select_link,
                true,  // Log for main solver
                config_.partial_abstraction_astar_weight,
                config_.partial_abstraction_max_nodes,
                config_.partial_abstraction_collision_cache_enabled,
                config_.random_seed  // Use random seed from configuration
            );
        }

        // Initialize obstacle-aware distance if ObstacleAware heuristic is selected
        if (config_.astar_heuristic == "ObstacleAware" && !config_.obstacles.empty()) {
            building_blocks_->initialize_obstacle_aware_distance(
                config_.obstacles, config_.borders, config_.clearance,
                RobotType::rmax);
        }
    }

    // Create function wrappers for planner
    std::function<bool(const Node<StateType, ActionType>&)> goal_test_fn =
        [this](const Node<StateType, ActionType>& node) {
            return building_blocks_->is_goal(node);
        };

    // Generate macro actions if enabled (only for BuildingBlocks, not Dynamic or Roadmap)
    std::vector<MacroActionMSR> macro_actions_list;
    if constexpr (std::is_same_v<BuildingBlocksType, BuildingBlocks>) {
        if (config_.use_macro_actions) {
            // Max repetitions = number of links (allows traversing the entire robot)
            int max_reps = config_.number_of_links;
            auto all_macros = MacroActionHelper::generateAllMacroActions(max_reps);

            // Filter out Contract (C) actions (final_action == 3)
            for (const auto& macro : all_macros) {
                if (macro.final_action != 3) {  // Keep only B (1) and E (2), exclude C (3)
                    macro_actions_list.push_back(macro);
                }
            }

            std::cout << "  - Using macro actions with max_repetitions=" << max_reps
                      << " (generated: " << all_macros.size()
                      << ", after filtering C actions: " << macro_actions_list.size() << ")" << std::endl;
        }
    }

    std::function<std::vector<std::tuple<ActionType, StateType, double>>(const Node<StateType, ActionType>&)> successors_fn;

    // Choose successor function based on macro actions setting (only for BuildingBlocks)
    if constexpr (std::is_same_v<BuildingBlocksType, BuildingBlocks>) {
        if (config_.use_macro_actions) {
            // Use macro actions to generate successors but return the final primitive action
            // The lambda captures macro_actions_list and generates states from macro actions
            successors_fn = [this, macro_actions_list](const Node<StateType, ActionType>& node) -> std::vector<std::tuple<ActionType, StateType, double>> {
                // Reconstruct robot from compact state
                MSR_Kinematic_Model robot = MSR_Kinematic_Model::fromCompactState(node.state);

                // Get current actuator position for filtering
                int current_actuator_pos = robot.actuator.current_link;
                int total_links = config_.number_of_links;
                int max_mf = total_links - current_actuator_pos;  // Max forward moves
                int max_mb = current_actuator_pos - building_blocks_->get_min_actuator_link();  // Max backward moves (clamped by min_actuator_link)

                std::vector<std::tuple<ActionType, StateType, double>> result;
                result.reserve(macro_actions_list.size());

                // Track failed actions for debugging
                std::vector<size_t> failed_indices;
                std::vector<size_t> filtered_indices;

                // Try each macro action
                for (size_t idx = 0; idx < macro_actions_list.size(); ++idx) {
                    const MacroActionMSR& macro_action = macro_actions_list[idx];

                    // Filter based on motion type and repetitions
                    bool should_skip = false;
                    if (macro_action.motion_type == 5) {  // MF
                        if (macro_action.repetitions > max_mf) {
                            should_skip = true;
                            filtered_indices.push_back(idx);
                        }
                    } else if (macro_action.motion_type == 6) {  // MB
                        if (macro_action.repetitions > max_mb) {
                            should_skip = true;
                            filtered_indices.push_back(idx);
                        }
                    }

                    if (should_skip) {
                        continue;
                    }

                    MSR_Kinematic_Model new_robot = robot;

                    // Apply the macro action (expands to primitives internally)
                    if (new_robot.do_action(macro_action)) {
                        // Get the final primitive action from the macro action
                        // Use the last primitive action in the sequence as the "action"
                        auto primitives = macro_action.expand();
                        ActionType final_action = primitives.empty() ? ActionType::MF : primitives.back();

                        // Convert to compact state
                        CompactState_MSR new_state = new_robot.toCompactState();

                        // Cost is the total cost of all primitive actions
                        double cost = macro_action.getCost();

                        result.emplace_back(final_action, new_state, cost);
                    }
                }

                return result;
            };
        } else{
            // Use primitive actions successors
            successors_fn = [this](const Node<StateType, ActionType>& node) {
                return building_blocks_->successors(node);
            };
        }
    } else {
        // Dynamic model and Roadmap always use primitive actions
        successors_fn = [this](const Node<StateType, ActionType>& node) {
            return building_blocks_->successors(node);
        };
    }

    std::function<bool(const Node<StateType, ActionType>&, const Node<StateType, ActionType>&)> edge_eval_fn =
        [this](const Node<StateType, ActionType>& node,
               const Node<StateType, ActionType>& prev_node) {
            return building_blocks_->edge_evaluation(node, prev_node);
        };

    double max_memory = (config_.max_memory_mb > 0) ? config_.max_memory_mb : std::numeric_limits<double>::max();
    double max_runtime = (config_.max_runtime_seconds > 0) ? config_.max_runtime_seconds : std::numeric_limits<double>::max();

    // Check if Beam Search planner is requested
    if (config_.planner == "BeamSearch") {
        using_mhastar_ = false;
        using_beam_search_ = true;

        std::function<double(const Node<StateType, ActionType>&)> heuristic_fn;

        // Select heuristic function based on config
        if constexpr (std::is_same_v<BuildingBlocksType, BuildingBlocks>) {
            if (config_.astar_heuristic == "Euclidean_Global") {
                int lookahead = config_.euclidean_global_heuristic_lookahead;
                heuristic_fn = [this, lookahead](const Node<StateType, ActionType>& node) {
                    return building_blocks_->euclidean_global_heuristic(node, lookahead);
                };
            } else if (config_.astar_heuristic == "ObstacleAware") {
                heuristic_fn = [this](const Node<StateType, ActionType>& node) {
                    return building_blocks_->obstacle_aware_heuristic(node);
                };
            } else {
                heuristic_fn = [this](const Node<StateType, ActionType>& node) {
                    return building_blocks_->heuristic(node);
                };
            }
        } else {
            heuristic_fn = [this](const Node<StateType, ActionType>& node) {
                return building_blocks_->heuristic(node);
            };
        }

        planner_ = std::make_unique<TypedBeamAgent<StateType, ActionType>>(
            config_.beam_search_open_list_size,  // beam width
            config_.astar_weight,
            config_.max_nodes,
            nullptr,  // popFromOpenListFunction
            heuristic_fn,
            goal_test_fn,
            successors_fn,
            edge_eval_fn,
            config_.anytime_max_cost,  // maxCost (anytime search pruning bound)
            nullptr,  // expansion callback
            max_memory,
            max_runtime
        );

        // Set lazy collision detection if enabled
        if (config_.lazy_collision_detection) {
            auto beam = dynamic_cast<BeamAgent<StateType, ActionType>*>(planner_.get());
            if (beam) beam->setLazyCollisionDetection(true);
        }

        std::cout << "Motion planner initialized with Beam Search:" << std::endl;
        std::cout << "  - Beam Width: " << config_.beam_search_open_list_size << std::endl;
        std::cout << "  - Heuristic: " << config_.astar_heuristic << std::endl;
        if (config_.astar_heuristic == "Euclidean_Global") {
            std::cout << "  - Euclidean Global Lookahead: " << config_.euclidean_global_heuristic_lookahead << std::endl;
        }
        if (config_.lazy_collision_detection) {
            std::cout << "  - Lazy collision detection: enabled" << std::endl;
        }
    }
    // Check if MHA* planner is requested (only supported for some robot types)
    else if (config_.planner == "MHAstar") {
        // Check if building blocks support MHA* at compile time
        if constexpr (has_mhastar_support<BuildingBlocksType>::value) {
            using_mhastar_ = true;

            // Determine if we should use partial abstraction heuristic
            bool use_partial_abstraction = (config_.partial_abstraction_num_links > 0 ||
                                           config_.partial_abstraction_check_end_effector ||
                                           config_.partial_abstraction_randomly_select_link);

            auto heuristic_functions = building_blocks_->get_mhastar_heuristics(use_partial_abstraction);

            planner_ = std::make_unique<TypedMHAstarAgent<StateType, ActionType>>(
                config_.astar_weight,
                config_.max_nodes,
                nullptr,
                heuristic_functions,
                goal_test_fn,
                successors_fn,
                edge_eval_fn,
                config_.anytime_max_cost,  // maxCost (anytime search pruning bound)
                nullptr,  // expansion callback
                max_memory,
                max_runtime
            );

            // Set lazy collision detection if enabled
            if (config_.lazy_collision_detection) {
                auto mha = dynamic_cast<MHAstarAgent<StateType, ActionType>*>(planner_.get());
                if (mha) mha->setLazyCollisionDetection(true);
            }

            std::cout << "Motion planner initialized with MHA*:" << std::endl;
            std::cout << "  - Number of heuristics: " << heuristic_functions.size() << std::endl;
            if (config_.lazy_collision_detection) {
                std::cout << "  - Lazy collision detection: enabled" << std::endl;
            }
        } else {
            std::cerr << "Warning: MHA* not supported for this robot type, falling back to A*" << std::endl;
            using_mhastar_ = false;
            
            std::function<double(const Node<StateType, ActionType>&)> heuristic_fn =
                [this](const Node<StateType, ActionType>& node) {
                    return building_blocks_->heuristic(node);
                };

            planner_ = std::make_unique<TypedAstarAgent<StateType, ActionType>>(
                config_.astar_weight,
                config_.max_nodes,
                nullptr,
                heuristic_fn,
                goal_test_fn,
                successors_fn,
                edge_eval_fn,
                config_.anytime_max_cost,  // maxCost (anytime search pruning bound)
                nullptr,  // expansion callback
                max_memory,
                max_runtime
            );

            // Set lazy collision detection if enabled
            if (config_.lazy_collision_detection) {
                auto astar = dynamic_cast<AstarAgent<StateType, ActionType>*>(planner_.get());
                if (astar) astar->setLazyCollisionDetection(true);
            }

            std::cout << "Motion planner initialized with A*:" << std::endl;
            std::cout << "  - Heuristic: " << config_.astar_heuristic << std::endl;
            if (config_.lazy_collision_detection) {
                std::cout << "  - Lazy collision detection: enabled" << std::endl;
            }
        }
    } else {
        using_mhastar_ = false;
        std::function<double(const Node<StateType, ActionType>&)> heuristic_fn;

        // Select heuristic function based on config
        if constexpr (std::is_same_v<BuildingBlocksType, BuildingBlocks>) {
            if (config_.astar_heuristic == "Euclidean_Global") {
                int lookahead = config_.euclidean_global_heuristic_lookahead;
                heuristic_fn = [this, lookahead](const Node<StateType, ActionType>& node) {
                    return building_blocks_->euclidean_global_heuristic(node, lookahead);
                };
            } else if (config_.astar_heuristic == "ObstacleAware") {
                heuristic_fn = [this](const Node<StateType, ActionType>& node) {
                    return building_blocks_->obstacle_aware_heuristic(node);
                };
            } else {
                // Default: use the standard heuristic (Euclidean or PartialAbstraction if initialized)
                heuristic_fn = [this](const Node<StateType, ActionType>& node) {
                    return building_blocks_->heuristic(node);
                };
            }
        } else {
            // Non-BuildingBlocks types use default heuristic
            heuristic_fn = [this](const Node<StateType, ActionType>& node) {
                return building_blocks_->heuristic(node);
            };
        }

        planner_ = std::make_unique<TypedAstarAgent<StateType, ActionType>>(
            config_.astar_weight,
            config_.max_nodes,
            nullptr,
            heuristic_fn,
            goal_test_fn,
            successors_fn,
            edge_eval_fn,
            config_.anytime_max_cost,  // maxCost (anytime search pruning bound)
            nullptr,  // expansion callback
            max_memory,
            max_runtime
        );

        // Set lazy collision detection if enabled
        if (config_.lazy_collision_detection) {
            auto astar = dynamic_cast<AstarAgent<StateType, ActionType>*>(planner_.get());
            if (astar) astar->setLazyCollisionDetection(true);
        }

        std::cout << "Motion planner initialized with A*:" << std::endl;
        std::cout << "  - Heuristic: " << config_.astar_heuristic << std::endl;
        if (config_.astar_heuristic == "Euclidean_Global") {
            std::cout << "  - Euclidean Global Lookahead: " << config_.euclidean_global_heuristic_lookahead << std::endl;
        }
        if (config_.lazy_collision_detection) {
            std::cout << "  - Lazy collision detection: enabled" << std::endl;
        }
    }

    // Print common summary
    printInitializationSummary(getRobotTypeName<RobotType>());
}

// Specialized initialization for RoadmapRobot
template<>
inline void MotionPlanner<RoadmapRobot, BuildingBlocks_Roadmap>::initialize() {
    // Create initial robot state (constructs the roadmap)
    initial_robot_ = RoadmapRobot(config_);

    // Create goal LinkPose
    LinkPose goal_pose(config_.goal_position, config_.goal_orientation, -1);

    // Create building blocks with roadmap and obstacle_grid references
    building_blocks_ = std::make_unique<BuildingBlocks_Roadmap>(
        initial_robot_.getRoadmap(),
        initial_robot_.getObstacleGrid(),
        goal_pose,
        config_.tolerance_radius,
        config_.orientation_tolerance_rad
    );

    // Note: Collision detection already handled during roadmap construction
    // No need to call initializeCollisionDetection()

    // Create function wrappers for planner
    std::function<bool(const Node<StateType, ActionType>&)> goal_test_fn =
        [this](const Node<StateType, ActionType>& node) {
            return building_blocks_->is_goal(node);
        };

    std::function<std::vector<std::tuple<ActionType, StateType, double>>(const Node<StateType, ActionType>&)> successors_fn =
        [this](const Node<StateType, ActionType>& node) {
            return building_blocks_->successors(node);
        };

    std::function<bool(const Node<StateType, ActionType>&, const Node<StateType, ActionType>&)> edge_eval_fn =
        [this](const Node<StateType, ActionType>& node,
               const Node<StateType, ActionType>& prev_node) {
            return building_blocks_->edge_evaluation(node, prev_node);
        };

    double max_memory = (config_.max_memory_mb > 0) ? config_.max_memory_mb : std::numeric_limits<double>::max();
    double max_runtime = (config_.max_runtime_seconds > 0) ? config_.max_runtime_seconds : std::numeric_limits<double>::max();

    using_mhastar_ = false;
    std::function<double(const Node<StateType, ActionType>&)> heuristic_fn =
        [this](const Node<StateType, ActionType>& node) {
            return building_blocks_->heuristic(node);
        };

    planner_ = std::make_unique<TypedAstarAgent<StateType, ActionType>>(
        config_.astar_weight,
        config_.max_nodes,
        nullptr,
        heuristic_fn,
        goal_test_fn,
        successors_fn,
        edge_eval_fn,
        std::numeric_limits<double>::max(),  // maxCost (unused)
        nullptr,  // expansion callback
        max_memory,
        max_runtime
    );

    std::cout << "Motion planner initialized with A* (Roadmap):" << std::endl;
    std::cout << "  - Robot type: Roadmap" << std::endl;
    std::cout << "  - Roadmap nodes: " << initial_robot_.getRoadmap()->size() << std::endl;
    std::cout << "  - Goal: [" << config_.goal_position[0] << ", "
              << config_.goal_position[1] << ", " << config_.goal_position[2] << "]" << std::endl;
    std::cout << "  - A* Weight: " << config_.astar_weight << std::endl;
    std::cout << "  - Max nodes: " << config_.max_nodes << std::endl;
    if (config_.max_memory_mb > 0) {
        std::cout << "  - Max memory: " << config_.max_memory_mb << " MB" << std::endl;
    }
    if (config_.max_runtime_seconds > 0) {
        std::cout << "  - Max runtime: " << config_.max_runtime_seconds << " seconds" << std::endl;
    }
    std::cout.flush();
}

template<typename RobotType, typename BuildingBlocksType>
std::shared_ptr<FinalPath<typename RobotType::StateType, typename RobotType::ActionType>>
MotionPlanner<RobotType, BuildingBlocksType>::solve() {
    if (using_mhastar_) {
        std::cout << "\nStarting MHA* search..." << std::endl;
    } else if (using_beam_search_) {
        std::cout << "\nStarting Beam Search..." << std::endl;
    } else {
        std::cout << "\nStarting A* search..." << std::endl;
    }
    
    // If using partial abstraction robot type, initialize link selection before search
    // Only do this for MSR robot types (not Roadmap or ActuatorOnly)
    if constexpr (!std::is_same_v<BuildingBlocksType, BuildingBlocks_Roadmap> &&
                  !std::is_same_v<BuildingBlocksType, BuildingBlocks_ActuatorOnly>) {
        if (config_.robot_type == "MSR_Partial_Abstraction") {
            std::cout << "Initializing partial abstraction for main planner..." << std::endl;
            // Get collision detector and cast to abstracted type
            auto collision_detector = building_blocks_->get_collision_detector();
            auto abstracted_detector = std::dynamic_pointer_cast<MSRAbstractedCollisionDetection<RobotType>>(collision_detector);
            if (abstracted_detector) {
                abstracted_detector->initialize_links_for_query(initial_robot_);
            } else {
                std::cout << "Warning: Could not cast to MSRAbstractedCollisionDetection" << std::endl;
            }
        }
    }
    
    std::cout.flush();

    // Convert initial robot to compact state
    StateType initial_state = initial_robot_.toCompactState();

    auto result = planner_->search(initial_state);

    if (result) {
        std::cout << "✓ Solution found!" << std::endl;
        std::cout << "  - Actions: " << result->actions.size() << std::endl;
        std::cout << "  - Cost: " << result->cost << std::endl;
        std::cout << "  - Nodes expanded: " << result->node_expansions << std::endl;
        std::cout.flush();
    } else {
        std::cout << "✗ No solution found" << std::endl;
        std::cout << "  - Nodes expanded: " << getExpandedNodes() << std::endl;
        std::cout.flush();
    }

    return result;
}

template<typename RobotType, typename BuildingBlocksType>
int MotionPlanner<RobotType, BuildingBlocksType>::getExpandedNodes() const {
    return planner_ ? planner_->getExpandedNodes() : 0;
}

// Generic actionToString implementation that works for all action types
template<typename RobotType, typename BuildingBlocksType>
std::string MotionPlanner<RobotType, BuildingBlocksType>::actionToString(ActionType action) const {
    // For Actions_MSR: calls free function toString(action)
    return toString(action);   // Call free function for enum class (ADL)
}

template<typename RobotType, typename BuildingBlocksType>
void MotionPlanner<RobotType, BuildingBlocksType>::setExpansionCallback(
    std::function<void(const Node<StateType, ActionType>&, double, double, double)> callback) {

    if (using_mhastar_) {
        std::cerr << "Warning: setExpansionCallback is not supported for MHA* planner" << std::endl;
        return;
    }

    if (using_beam_search_) {
        auto beam_planner = dynamic_cast<TypedBeamAgent<StateType, ActionType>*>(planner_.get());
        if (beam_planner) {
            beam_planner->setExpansionCallback(callback);
        } else {
            std::cerr << "Error: Failed to cast planner to BeamAgent" << std::endl;
        }
    } else {
        auto astar_planner = dynamic_cast<TypedAstarAgent<StateType, ActionType>*>(planner_.get());
        if (astar_planner) {
            astar_planner->setExpansionCallback(callback);
        } else {
            std::cerr << "Error: Failed to cast planner to AstarAgent" << std::endl;
        }
    }
}

template<typename RobotType, typename BuildingBlocksType>
void MotionPlanner<RobotType, BuildingBlocksType>::setLogPrefix(const std::string& prefix) {
    if (using_mhastar_) {
        auto mhastar_planner = dynamic_cast<MHAstarAgent<StateType, ActionType>*>(planner_.get());
        if (mhastar_planner) {
            mhastar_planner->setLogPrefix(prefix);
        }
    } else if (using_beam_search_) {
        auto beam_planner = dynamic_cast<TypedBeamAgent<StateType, ActionType>*>(planner_.get());
        if (beam_planner) {
            beam_planner->setLogPrefix(prefix);
        }
    } else {
        auto astar_planner = dynamic_cast<TypedAstarAgent<StateType, ActionType>*>(planner_.get());
        if (astar_planner) {
            astar_planner->setLogPrefix(prefix);
        }
    }
}

template<typename RobotType, typename BuildingBlocksType>
void MotionPlanner<RobotType, BuildingBlocksType>::setTerminationFlag(std::atomic<bool>* flag) {
    if (using_mhastar_) {
        auto mhastar_planner = dynamic_cast<MHAstarAgent<StateType, ActionType>*>(planner_.get());
        if (mhastar_planner) {
            mhastar_planner->setTerminationFlag(flag);
        }
    } else if (using_beam_search_) {
        auto beam_planner = dynamic_cast<TypedBeamAgent<StateType, ActionType>*>(planner_.get());
        if (beam_planner) {
            beam_planner->setTerminationFlag(flag);
        }
    } else {
        auto astar_planner = dynamic_cast<TypedAstarAgent<StateType, ActionType>*>(planner_.get());
        if (astar_planner) {
            astar_planner->setTerminationFlag(flag);
        }
    }
}

template<typename RobotType, typename BuildingBlocksType>
void MotionPlanner<RobotType, BuildingBlocksType>::setFirstSolutionNodeCount(std::atomic<int>* node_count) {
    if (using_mhastar_) {
        auto mhastar_planner = dynamic_cast<MHAstarAgent<StateType, ActionType>*>(planner_.get());
        if (mhastar_planner) {
            mhastar_planner->setFirstSolutionNodeCount(node_count);
        }
    } else if (using_beam_search_) {
        auto beam_planner = dynamic_cast<TypedBeamAgent<StateType, ActionType>*>(planner_.get());
        if (beam_planner) {
            beam_planner->setFirstSolutionNodeCount(node_count);
        }
    } else {
        auto astar_planner = dynamic_cast<TypedAstarAgent<StateType, ActionType>*>(planner_.get());
        if (astar_planner) {
            astar_planner->setFirstSolutionNodeCount(node_count);
        }
    }
}