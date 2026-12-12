#pragma once

#include "data_structures.hpp"
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <functional>
#include <memory>
#include <limits>
#include <cmath>
#include <iostream>
#include <sstream>
#include <type_traits>
#include <iomanip>
#include <fstream>
#include <string>
#include <atomic>
#include <chrono>

template<typename State, typename Action>
/**
 * @brief Represents the final path solution from an A* search algorithm.
 *
 * This class encapsulates the complete solution of a pathfinding operation,
 * containing the sequence of actions and states that form the optimal path,
 * along with associated metadata such as the total cost and number of node
 * expansions performed during the search.
 *
 * The FinalPath serves as a comprehensive result object that can be returned
 * from pathfinding algorithms to provide both the solution path and performance
 * metrics about the search process.
 */
class FinalPath {
    
public:
    std::vector<Action> actions;
    std::vector<State> states;
    double cost;
    int node_expansions;
    
    FinalPath() : cost(0.0), node_expansions(0) {}
    FinalPath(const std::vector<Action>& a, const std::vector<State>& s, double c, int expansions)
        : actions(a), states(s), cost(c), node_expansions(expansions) {}
        // Getters
        const std::vector<Action>& getActions() const { return actions; }
        const std::vector<State>& getStates() const { return states; }
        double getCost() const { return cost; }
        int getNodeExpansions() const { return node_expansions; }
};

/**
 * @brief Get current process memory usage in megabytes
 * @return Memory usage in MB, or -1 if unable to determine
 */
inline double getCurrentMemoryUsageMB() {
#ifdef __linux__
    std::ifstream status_file("/proc/self/status");
    std::string line;
    while (std::getline(status_file, line)) {
        if (line.substr(0, 6) == "VmRSS:") {
            // Extract the memory value in kB
            std::istringstream iss(line.substr(6));
            double memory_kb;
            iss >> memory_kb;
            return memory_kb / 1024.0;  // Convert to MB
        }
    }
#endif
    return -1.0;  // Unable to determine memory usage
}

template<typename State, typename Action>
class Agent {
public:
    Agent() = default;
    virtual ~Agent() = default;
    virtual std::shared_ptr<FinalPath<State, Action>> search(const State& startState) = 0;
    int getExpandedNodes() const { return expandedNodes_; }

    /**
     * @brief Set external termination flag for parallel planning
     *
     * When multiple planners run in parallel, this flag can be shared
     * to terminate all planners when one finds a solution.
     *
     * @param flag Pointer to atomic bool flag
     */
    void setTerminationFlag(std::atomic<bool>* flag) {
        termination_flag_ = flag;
    }

    /**
     * @brief Set the first solution node count tracker for 1000-node boundary feature
     */
    void setFirstSolutionNodeCount(std::atomic<int>* node_count) {
        first_solution_node_count_ = node_count;
    }

protected:
    int expandedNodes_ = 0;
    std::atomic<bool>* termination_flag_ = nullptr;
    std::atomic<int>* first_solution_node_count_ = nullptr;  // Tracks when first solution was found

    /**
     * @brief Check if search should terminate early
     * 
     * When used in parallel planning with the 1000-node boundary feature:
     * - If no solution found yet, continue normally
     * - If a solution was found, allow current thread to reach next 1000-node boundary
     *   This allows all threads to find solutions for comparison
     * 
     * @return true if should terminate, false if should continue
     */
    bool shouldTerminate() const {
        if (termination_flag_ && termination_flag_->load()) {
            // A solution was found by some thread
            if (first_solution_node_count_ != nullptr) {
                int first_sol_nodes = first_solution_node_count_->load();
                if (first_sol_nodes > 0) {
                    // Calculate the next 1000-node boundary from when first solution was found
                    int boundary = ((first_sol_nodes / 1000) + 1) * 1000;
                    
                    // Continue if we haven't reached the boundary yet
                    if (this->expandedNodes_ < boundary) {
                        return false;  // Keep searching until boundary
                    }
                }
            }
            // Either no boundary tracking or we've passed it - terminate
            return true;
        }
        return false;
    }

    std::tuple<std::vector<Action>, std::vector<State>, double> reconstructPath(std::shared_ptr<Node<State, Action>> node) {
        std::vector<Action> actions;
        std::vector<State> states;
        double cost = 0.0;

        while (node->parent) {
            actions.push_back(node->action);
            states.push_back(node->state);
            cost += node->cost;
            node = node->parent;
        }
        
        // Add the start state (which has no parent)
        states.push_back(node->state);

        std::reverse(actions.begin(), actions.end());
        std::reverse(states.begin(), states.end());

        return std::make_tuple(actions, states, cost);
    }

    std::shared_ptr<FinalPath<State, Action>> noSolution() {
        return nullptr;
    }
};

/**
 * @brief Base class for A*-based planners with shared functionality
 *
 * This class consolidates common functionality between AstarAgent and MHAstarAgent:
 * - OpenListEntry structure and tie-breaking logic
 * - Memory usage tracking and limits
 * - Node expansion limits
 * - Progress logging
 * - Expansion callbacks
 * - Common functions (expandNode, getActionString)
 */
template<typename State, typename Action>
class BaseAstarAgent : public Agent<State, Action> {
protected:
    // Shared OpenListEntry structure for priority queue
    struct OpenListEntry {
        double f_value;
        int action_value;  // For tiebreaking: lower action enum value = higher priority
        std::shared_ptr<Node<State, Action>> node;
        double cumulative_cost;  // Stored but not used in comparison
        size_t insertion_order;  // Final tie-breaker: FIFO ordering

        bool operator>(const OpenListEntry& other) const {
            // Level 1: Compare f_value (lower is better)
            if (f_value != other.f_value) {
                return f_value > other.f_value;
            }
            // Level 2: Compare action_value (lower enum value is better)
            if (action_value != other.action_value) {
                return action_value > other.action_value;
            }
            // Level 3: Compare insertion_order (earlier insertion is better, FIFO)
            return insertion_order > other.insertion_order;
        }
    };

    // Shared parameters
    double w_ = 1.0;
    int maxNodes_ = std::numeric_limits<int>::max();
    double maxCost_ = std::numeric_limits<double>::max();
    double maxMemoryMB_ = std::numeric_limits<double>::max();
    double maxRuntimeSeconds_ = std::numeric_limits<double>::max();
    std::chrono::steady_clock::time_point start_time_;
    int memoryCheckInterval_ = 1000;  // Check memory every N expansions
    size_t insertion_counter_ = 0;  // Tracks insertion order for deterministic tie-breaking
    bool logging_enabled_ = true;  // Enable/disable progress logging
    std::string log_prefix_ = "";  // Prefix for all log messages (e.g., "Waypoint 3/5: ")
    bool lazy_collision_ = false;  // Defer collision checks from generation to pop time

    // Shared closed list
    std::unordered_map<State, double> closedList_;

    // Shared functions
    std::function<bool(const Node<State, Action>&)> goalTestFunction_;
    std::function<std::vector<std::tuple<Action, State, double>>(const Node<State, Action>&)> successorsFunction_;
    std::function<bool(const Node<State, Action>&, const Node<State, Action>&)> edgeEvaluationFunction_;
    std::function<void(const Node<State, Action>&, double, double, double)> expansionCallback_;

public:
    BaseAstarAgent() = default;
    virtual ~BaseAstarAgent() = default;

    /**
     * @brief Get action string representation (virtual to allow specialization)
     */
    virtual std::string getActionString(const Action& action) const {
        std::ostringstream oss;
        if constexpr (std::is_enum_v<Action>) {
            oss << static_cast<std::underlying_type_t<Action>>(action);
        } else {
            oss << action;
        }
        return oss.str();
    }

    /**
     * @brief Set the expansion callback function
     */
    void setExpansionCallback(std::function<void(const Node<State, Action>&, double, double, double)> callback) {
        expansionCallback_ = callback;
    }

    /**
     * @brief Enable or disable lazy collision detection
     *
     * When enabled, collision checks are deferred from successor generation
     * to pop time, saving checks for nodes that are never expanded.
     */
    void setLazyCollisionDetection(bool enabled) {
        lazy_collision_ = enabled;
    }

    /**
     * @brief Enable or disable progress logging
     */
    void setLoggingEnabled(bool enabled) {
        logging_enabled_ = enabled;
    }

    /**
     * @brief Set a prefix for all log messages (e.g., "Waypoint 3/5: ")
     */
    void setLogPrefix(const std::string& prefix) {
        log_prefix_ = prefix;
    }

    /**
     * @brief Expands a node to get its successors
     */
    std::vector<std::tuple<Action, State, double>> expandNode(const Node<State, Action>& node) {
        if (successorsFunction_) {
            return successorsFunction_(node);
        }
        return {};
    }

    /**
     * @brief Check memory/runtime usage and print progress
     * @param plannerName Name of the planner for logging (e.g., "A*", "MHA*")
     * @return true if should continue, false if memory or runtime limit exceeded
     */
    bool checkMemoryAndProgress(const std::string& plannerName = "") {
        if (this->expandedNodes_ % memoryCheckInterval_ == 0) {
            // Calculate elapsed time
            auto now = std::chrono::steady_clock::now();
            double elapsed_seconds = std::chrono::duration<double>(now - start_time_).count();

            if (logging_enabled_) {
                // Print log prefix first (e.g., "Waypoint 3/5: ")
                if (!log_prefix_.empty()) {
                    std::cout << log_prefix_;
                }
                if (!plannerName.empty()) {
                    std::cout << plannerName << " ";
                }
                std::cout << "Expanded " << this->expandedNodes_ << " nodes";
            }

            // Check memory usage if limit is set
            if (maxMemoryMB_ < std::numeric_limits<double>::max()) {
                double current_memory = getCurrentMemoryUsageMB();
                if (current_memory > 0) {
                    if (logging_enabled_) {
                        std::cout << " | Memory: " << std::fixed << std::setprecision(1)
                                  << current_memory << " MB / " << maxMemoryMB_ << " MB";
                    }

                    if (current_memory > maxMemoryMB_) {
                        if (logging_enabled_) {
                            std::cout << std::endl;
                            if (!log_prefix_.empty()) {
                                std::cout << log_prefix_;
                            }
                            if (!plannerName.empty()) {
                                std::cout << "✗ " << plannerName << " ";
                            }
                            std::cout << "terminated: Memory limit exceeded ("
                                      << current_memory << " MB > " << maxMemoryMB_ << " MB)" << std::endl;
                            std::cout.flush();
                        }
                        return false;  // Memory limit exceeded
                    }
                }
            }

            // Check runtime if limit is set
            if (maxRuntimeSeconds_ < std::numeric_limits<double>::max()) {
                if (logging_enabled_) {
                    std::cout << " | Time: " << std::fixed << std::setprecision(1)
                              << elapsed_seconds << "s / " << maxRuntimeSeconds_ << "s";
                }

                if (elapsed_seconds > maxRuntimeSeconds_) {
                    if (logging_enabled_) {
                        std::cout << std::endl;
                        if (!log_prefix_.empty()) {
                            std::cout << log_prefix_;
                        }
                        if (!plannerName.empty()) {
                            std::cout << "✗ " << plannerName << " ";
                        }
                        std::cout << "terminated: Runtime limit exceeded ("
                                  << std::fixed << std::setprecision(1) << elapsed_seconds
                                  << "s > " << maxRuntimeSeconds_ << "s)" << std::endl;
                        std::cout.flush();
                    }
                    return false;  // Runtime limit exceeded
                }
            }

            if (logging_enabled_) {
                std::cout << std::endl;
                std::cout.flush();
            }
        }
        return true;  // Continue search
    }

    /**
     * @brief Get action enum value for tiebreaking
     */
    int getActionValue(const Action& action) const {
        int action_value = 0;
        if constexpr (std::is_enum_v<Action>) {
            action_value = static_cast<int>(action);
        }
        return action_value;
    }
};

template<typename State, typename Action>
class AstarAgent : public BaseAstarAgent<State, Action> {
private:
    // Use OpenListEntry from base class
    using OpenListEntry = typename BaseAstarAgent<State, Action>::OpenListEntry;

    std::function<std::pair<std::shared_ptr<Node<State, Action>>, std::pair<double, double>>(std::priority_queue<OpenListEntry, std::vector<OpenListEntry>, std::greater<OpenListEntry>>&)> popFromOpenListFunction_;
    std::function<double(const Node<State, Action>&)> heuristicFunction_;

protected:
    std::priority_queue<OpenListEntry, std::vector<OpenListEntry>, std::greater<OpenListEntry>> openList_;

    /**
     * @brief Virtual hook called after updating open list (for derived classes like BeamAgent)
     *
     * This allows derived classes to post-process the open list (e.g., pruning for beam search)
     * without duplicating the entire search algorithm.
     */
    virtual void postProcessOpenList() {
        // Default: no post-processing
    }

public:
    AstarAgent(double w = 1.0,
               int maxNodes = std::numeric_limits<int>::max(),
               std::function<std::pair<std::shared_ptr<Node<State, Action>>, std::pair<double, double>>(std::priority_queue<OpenListEntry, std::vector<OpenListEntry>, std::greater<OpenListEntry>>&)> popFromOpenListFunction = nullptr,
               std::function<double(const Node<State, Action>&)> heuristicFunction = nullptr,
               std::function<bool(const Node<State, Action>&)> goalTestFunction = nullptr,
               std::function<std::vector<std::tuple<Action, State, double>>(const Node<State, Action>&)> successorsFunction = nullptr,
               std::function<bool(const Node<State, Action>&, const Node<State, Action>&)> edgeEvaluationFunction = nullptr,
               double maxCost = std::numeric_limits<double>::max(),
               std::function<void(const Node<State, Action>&, double, double, double)> expansionCallback = nullptr,
               double maxMemoryMB = std::numeric_limits<double>::max(),
               double maxRuntimeSeconds = std::numeric_limits<double>::max())
        : popFromOpenListFunction_(popFromOpenListFunction),
          heuristicFunction_(heuristicFunction) {
        // Initialize base class members
        this->w_ = w;
        this->maxNodes_ = maxNodes;
        this->maxCost_ = maxCost;
        this->maxMemoryMB_ = maxMemoryMB;
        this->maxRuntimeSeconds_ = maxRuntimeSeconds;
        this->goalTestFunction_ = goalTestFunction;
        this->successorsFunction_ = successorsFunction;
        this->edgeEvaluationFunction_ = edgeEvaluationFunction;
        this->expansionCallback_ = expansionCallback;

        // Use more frequent checks when memory or runtime limit is set
        if (maxMemoryMB < std::numeric_limits<double>::max() ||
            maxRuntimeSeconds < std::numeric_limits<double>::max()) {
            this->memoryCheckInterval_ = 100;  // Check every 100 nodes instead of 1000
        }
    }

    virtual ~AstarAgent() = default;

    std::shared_ptr<Node<State, Action>> addStartNodeToOpenList(const State& startState) {
        auto startNode = std::make_shared<Node<State, Action>>(startState, nullptr, Action(), 0.0);
        double h = (this->w_ != 0.0 && heuristicFunction_) ? heuristicFunction_(*startNode) : 0.0;
        double f = startNode->cost + this->w_ * h;
        int action_value = 0;  // Start node has no action
        openList_.push({f, action_value, startNode, 0.0, this->insertion_counter_++});
        return startNode;
    }

    void updateOpenAndClosedLists(
        const std::vector<std::tuple<Action, State, double>>& successors,
        std::shared_ptr<Node<State, Action>> currentNode,
        double cumulativeCost) {

        for (const auto& [action, newState, cost] : successors) {
            if (std::isinf(cost)) {
                continue;
            }

            auto newNode = std::make_shared<Node<State, Action>>(newState, currentNode, action, cost);

            // Check edge evaluation BEFORE computing heuristic (avoid expensive heuristic for invalid edges)
            // In lazy mode, skip this check — it will be done at pop time instead
            if (!this->lazy_collision_ && this->edgeEvaluationFunction_ && !this->edgeEvaluationFunction_(*newNode, *currentNode)) {
                continue;
            }

            double newCumulativeCost = cumulativeCost + cost;

            // Prune if cumulative cost already exceeds the incumbent bound (anytime search)
            if (newCumulativeCost >= this->maxCost_) {
                continue;
            }

            // Compute heuristic only after edge is valid (or unconditionally in lazy mode)
            double h = (this->w_ != 0.0 && heuristicFunction_) ? heuristicFunction_(*newNode) : 0.0;
            double newF = newCumulativeCost + this->w_ * h;

            // Get action enum value for tiebreaking (lower value = higher priority)
            int action_value = this->getActionValue(action);

            // Check closed list - if better path found, reopen
            bool inClosed = false;
            auto closedIt = this->closedList_.find(newState);
            if (closedIt != this->closedList_.end()) {
                inClosed = true;
                if (closedIt->second > newCumulativeCost) {
                    this->closedList_.erase(closedIt);
                }
            }

            // Add to open list if not in closed or better than closed
            // Note: We allow duplicates in priority_queue and filter during pop
            if (!inClosed || closedIt->second > newCumulativeCost) {
                openList_.push({newF, action_value, newNode, newCumulativeCost, this->insertion_counter_++});
            }
        }


    }

    bool isOpenListEmpty() const {
        return openList_.empty();
    }

    std::shared_ptr<FinalPath<State, Action>> search(const State& startState) override {
        this->start_time_ = std::chrono::steady_clock::now();  // Initialize start time
        auto startNode = addStartNodeToOpenList(startState);
        this->expandedNodes_ = 0;

        while (this->expandedNodes_ < this->maxNodes_) {
            // Check for early termination (parallel planning)
            if (this->shouldTerminate()) {
                return this->noSolution();
            }

            if (isOpenListEmpty()) {
                return this->noSolution();
            }

            // Pop the node with the lowest f value
            OpenListEntry current = openList_.top();
            openList_.pop();
            auto currentNode = current.node;
            double fVal = current.f_value;
            double cumulativeCost = current.cumulative_cost;

            // Skip if already in closed list with better or equal cost (duplicate)
            auto closedIt = this->closedList_.find(currentNode->state);
            if (closedIt != this->closedList_.end() && closedIt->second <= cumulativeCost) {
                continue;
            }

            // Lazy collision check: validate edge when node is popped (not at generation time)
            if (this->lazy_collision_ && currentNode->parent && this->edgeEvaluationFunction_) {
                if (!this->edgeEvaluationFunction_(*currentNode, *currentNode->parent)) {
                    continue;  // Collision detected — skip this node
                }
            }

            // Goal test
            if (this->goalTestFunction_ && this->goalTestFunction_(*currentNode)) {
                auto [actions, states, cost] = this->reconstructPath(currentNode);
                return std::make_shared<FinalPath<State, Action>>(
                    actions, states, cost, this->expandedNodes_
                );
            }

            // Add to closed list
            this->closedList_[currentNode->state] = cumulativeCost;

            // Expand the current node
            this->expandedNodes_++;

            // Call expansion callback if provided (for testing/debugging)
            if (this->expansionCallback_) {
                double h = fVal - cumulativeCost;
                this->expansionCallback_(*currentNode, fVal, cumulativeCost, h);
            }

            // Check termination before expensive successor generation
            if (this->shouldTerminate()) {
                return this->noSolution();
            }

            // Get successors and update lists
            auto successors = this->expandNode(*currentNode);
            updateOpenAndClosedLists(successors, currentNode, cumulativeCost);

            // Post-process open list (e.g., pruning for beam search)
            postProcessOpenList();

            // Check memory and print progress
            // NOTE: Check AFTER updating open list to catch memory spikes
            if (!this->checkMemoryAndProgress("A*")) {
                return this->noSolution();
            }
        }

        return this->noSolution();
    }

};

// ============================================================================
// MHA* (Multi-Heuristic A*) Implementation
// ============================================================================

/**
 * @brief Multi-Heuristic A* (MHA*) Agent implementation
 *
 * MHA* uses multiple heuristics and maintains separate open lists for each.
 * It rotates between the open lists when selecting nodes to expand, allowing
 * different heuristics to guide the search in different ways.
 *
 * This implementation maximizes code reuse from BaseAstarAgent by sharing:
 * - OpenListEntry structure (including insertion_order for determinism)
 * - Memory checking logic
 * - Path reconstruction
 * - Progress printing
 *
 * Key differences from A*:
 * - Multiple open lists (one per heuristic)
 * - Round-robin selection between open lists
 * - Each successor is added to ALL open lists with different f-values
 */
template<typename State, typename Action>
class MHAstarAgent : public BaseAstarAgent<State, Action> {
private:
    // Use OpenListEntry from base class
    using OpenListEntry = typename BaseAstarAgent<State, Action>::OpenListEntry;

    // MHA*-specific: Multiple heuristic functions
    std::vector<std::function<double(const Node<State, Action>&)>> heuristicFunctions_;

    // MHA*-specific: Multiple open lists - one for each heuristic
    std::vector<std::priority_queue<OpenListEntry, std::vector<OpenListEntry>, std::greater<OpenListEntry>>> openLists_;

    // MHA*-specific: Current heuristic index for round-robin selection
    size_t currentHeuristicIndex_ = 0;

public:
    MHAstarAgent() = default;

    /**
     * @brief Constructs an MHA* agent with multiple heuristics
     */
    MHAstarAgent(double w = 1.0,
                 int maxNodes = std::numeric_limits<int>::max(),
                 std::function<std::pair<std::shared_ptr<Node<State, Action>>, std::pair<double, double>>(
                     std::priority_queue<OpenListEntry, std::vector<OpenListEntry>, std::greater<OpenListEntry>>&)> popFromOpenListFunction = nullptr,
                 std::vector<std::function<double(const Node<State, Action>&)>> heuristicFunctions = {},
                 std::function<bool(const Node<State, Action>&)> goalTestFunction = nullptr,
                 std::function<std::vector<std::tuple<Action, State, double>>(const Node<State, Action>&)> successorsFunction = nullptr,
                 std::function<bool(const Node<State, Action>&, const Node<State, Action>&)> edgeEvaluationFunction = nullptr,
                 double maxCost = std::numeric_limits<double>::max(),
                 std::function<void(const Node<State, Action>&, double, double, double)> expansionCallback = nullptr,
                 double maxMemoryMB = std::numeric_limits<double>::max(),
                 double maxRuntimeSeconds = std::numeric_limits<double>::max())
        : heuristicFunctions_(heuristicFunctions) {
        // Initialize base class members
        this->w_ = w;
        this->maxNodes_ = maxNodes;
        this->maxCost_ = maxCost;
        this->maxMemoryMB_ = maxMemoryMB;
        this->maxRuntimeSeconds_ = maxRuntimeSeconds;
        this->goalTestFunction_ = goalTestFunction;
        this->successorsFunction_ = successorsFunction;
        this->edgeEvaluationFunction_ = edgeEvaluationFunction;
        this->expansionCallback_ = expansionCallback;

        // Use more frequent checks when memory or runtime limit is set
        // MHA* needs even more frequent checks due to multi-list insertion
        if (maxMemoryMB < std::numeric_limits<double>::max() ||
            maxRuntimeSeconds < std::numeric_limits<double>::max()) {
            this->memoryCheckInterval_ = 50;  // Check every 50 nodes for MHA* (vs 100 for A*)
        }

        // Initialize one open list for each heuristic
        openLists_.resize(heuristicFunctions_.size());
    }

    virtual ~MHAstarAgent() = default;

    /**
     * @brief Adds the start node to all open lists
     */
    std::shared_ptr<Node<State, Action>> addStartNodeToOpenList(const State& startState) {
        auto startNode = std::make_shared<Node<State, Action>>(startState, nullptr, Action(), 0.0);

        // Add to all open lists with f-value computed using each heuristic
        for (size_t i = 0; i < heuristicFunctions_.size(); ++i) {
            double h = (this->w_ != 0.0 && heuristicFunctions_[i]) ? heuristicFunctions_[i](*startNode) : 0.0;
            double f = startNode->cost + this->w_ * h;
            int action_value = 0;  // Start node has no action
            openLists_[i].push({f, action_value, startNode, 0.0, this->insertion_counter_++});
        }

        return startNode;
    }

    /**
     * @brief Checks if all open lists are empty
     */
    bool allOpenListsEmpty() const {
        for (const auto& openList : openLists_) {
            if (!openList.empty()) {
                return false;
            }
        }
        return true;
    }

    /**
     * @brief Finds the next non-empty open list (round-robin)
     */
    bool findNextNonEmptyList() {
        for (size_t i = 0; i < openLists_.size(); ++i) {
            if (!openLists_[currentHeuristicIndex_].empty()) {
                return true;
            }
            currentHeuristicIndex_ = (currentHeuristicIndex_ + 1) % openLists_.size();
        }
        return false;
    }

    /**
     * @brief Updates all open lists and the closed list with successors
     *
     * KEY MHA* DIFFERENCE: Each successor is added to ALL open lists,
     * with f-values computed using different heuristics.
     */
    void updateOpenAndClosedLists(
        const std::vector<std::tuple<Action, State, double>>& successors,
        std::shared_ptr<Node<State, Action>> currentNode,
        double cumulativeCost) {

        for (const auto& [action, newState, cost] : successors) {
            // Shared logic: Skip infinite costs
            if (std::isinf(cost)) {
                continue;
            }

            auto newNode = std::make_shared<Node<State, Action>>(newState, currentNode, action, cost);

            // Shared logic: Edge evaluation (check BEFORE computing heuristics)
            // In lazy mode, skip this check — it will be done at pop time instead
            if (!this->lazy_collision_ && this->edgeEvaluationFunction_ && !this->edgeEvaluationFunction_(*newNode, *currentNode)) {
                continue;
            }

            double newCumulativeCost = cumulativeCost + cost;

            // Prune if cumulative cost already exceeds the incumbent bound (anytime search)
            if (newCumulativeCost >= this->maxCost_) {
                continue;
            }

            // Shared logic: Get action enum value for tiebreaking
            int action_value = this->getActionValue(action);

            // Shared logic: Check closed list
            bool inClosed = false;
            auto closedIt = this->closedList_.find(newState);
            if (closedIt != this->closedList_.end()) {
                inClosed = true;
                if (closedIt->second > newCumulativeCost) {
                    this->closedList_.erase(closedIt);
                }
            }

            // MHA*-specific: Add to ALL open lists with different f-values (compute heuristics after edge validation)
            if (!inClosed || closedIt->second > newCumulativeCost) {
                for (size_t i = 0; i < heuristicFunctions_.size(); ++i) {
                    double h = (this->w_ != 0.0 && heuristicFunctions_[i]) ? heuristicFunctions_[i](*newNode) : 0.0;
                    double newF = newCumulativeCost + this->w_ * h;
                    openLists_[i].push({newF, action_value, newNode, newCumulativeCost, this->insertion_counter_++});
                }
            }
        }
    }

    /**
     * @brief Main MHA* search algorithm
     *
     * Shares structure with A* but uses multiple open lists with round-robin selection.
     */
    std::shared_ptr<FinalPath<State, Action>> search(const State& startState) override {
        this->start_time_ = std::chrono::steady_clock::now();  // Initialize start time
        auto startNode = addStartNodeToOpenList(startState);
        this->expandedNodes_ = 0;

        while (this->expandedNodes_ < this->maxNodes_) {
            // Check for early termination (parallel planning)
            if (this->shouldTerminate()) {
                return this->noSolution();
            }

            // MHA*-specific: Check if all open lists are empty
            if (allOpenListsEmpty()) {
                return this->noSolution();
            }

            // MHA*-specific: Find next non-empty open list (round-robin)
            if (!findNextNonEmptyList()) {
                return this->noSolution();
            }

            // MHA*-specific: Pop from current open list
            auto& currentList = openLists_[currentHeuristicIndex_];
            OpenListEntry current = currentList.top();
            currentList.pop();
            auto currentNode = current.node;
            double fVal = current.f_value;
            double cumulativeCost = current.cumulative_cost;

            // MHA*-specific: Rotate to next heuristic
            currentHeuristicIndex_ = (currentHeuristicIndex_ + 1) % heuristicFunctions_.size();

            // Shared: Skip duplicates in closed list
            auto closedIt = this->closedList_.find(currentNode->state);
            if (closedIt != this->closedList_.end() && closedIt->second <= cumulativeCost) {
                continue;
            }

            // Lazy collision check: validate edge when node is popped (not at generation time)
            if (this->lazy_collision_ && currentNode->parent && this->edgeEvaluationFunction_) {
                if (!this->edgeEvaluationFunction_(*currentNode, *currentNode->parent)) {
                    continue;  // Collision detected — skip this node
                }
            }

            // Shared: Goal test
            if (this->goalTestFunction_ && this->goalTestFunction_(*currentNode)) {
                auto [actions, states, cost] = this->reconstructPath(currentNode);
                return std::make_shared<FinalPath<State, Action>>(
                    actions, states, cost, this->expandedNodes_
                );
            }

            // Shared: Add to closed list
            this->closedList_[currentNode->state] = cumulativeCost;

            // Shared: Increment expansion counter
            this->expandedNodes_++;

            // Shared: Expansion callback (for testing/debugging)
            if (this->expansionCallback_) {
                double h = fVal - cumulativeCost;
                this->expansionCallback_(*currentNode, fVal, cumulativeCost, h);
            }

            // Check termination before expensive successor generation
            if (this->shouldTerminate()) {
                return this->noSolution();
            }

            // Shared: Get successors and update lists
            auto successors = this->expandNode(*currentNode);
            updateOpenAndClosedLists(successors, currentNode, cumulativeCost);

            // Shared: Check memory and print progress
            // NOTE: Check AFTER updating open lists to catch memory spikes from MHA*'s
            // multi-list insertion (each successor goes to ALL heuristic lists)
            if (!this->checkMemoryAndProgress("MHA*")) {
                return this->noSolution();
            }
        }

        return this->noSolution();
    }
};


