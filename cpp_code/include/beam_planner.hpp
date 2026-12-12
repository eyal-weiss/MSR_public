#pragma once

#include "astar_planner.hpp"
#include <queue>
#include <vector>
#include <algorithm>

/**
 * @brief Beam Search planner that inherits from A* with limited open list size
 *
 * This planner is identical to A* except it maintains a maximum open list size.
 * When the open list exceeds the beam width N, only the best N nodes are kept.
 * This provides a bounded memory search at the cost of completeness.
 *
 * The beam width N controls the trade-off between:
 * - Memory usage (smaller N = less memory)
 * - Solution quality and completeness (larger N = better solutions)
 */
template<typename State, typename Action>
class BeamAgent : public AstarAgent<State, Action> {
private:
    // Use OpenListEntry from base class
    using OpenListEntry = typename BaseAstarAgent<State, Action>::OpenListEntry;

    size_t beamWidth_;  // Maximum number of nodes in open list

protected:
    /**
     * @brief Override to prune the open list to maintain beam width
     *
     * When the open list exceeds beamWidth_, this function extracts all entries,
     * keeps only the best beamWidth_ entries, and repopulates the queue.
     *
     * This is called automatically by the parent's search() after adding successors.
     */
    void postProcessOpenList() override {
        if (this->openList_.size() <= beamWidth_) {
            return;  // No pruning needed
        }

        // Extract all entries from the priority queue
        std::vector<OpenListEntry> allEntries;
        allEntries.reserve(this->openList_.size());

        while (!this->openList_.empty()) {
            allEntries.push_back(this->openList_.top());
            this->openList_.pop();
        }

        // Sort to keep the best entries (lowest f-values)
        // The OpenListEntry already has operator> for min-heap behavior
        std::sort(allEntries.begin(), allEntries.end(), std::greater<OpenListEntry>());

        // Keep only the best beamWidth_ entries
        size_t keepCount = std::min(beamWidth_, allEntries.size());
        for (size_t i = 0; i < keepCount; ++i) {
            this->openList_.push(allEntries[i]);
        }
    }

public:
    /**
     * @brief Constructs a Beam Search agent
     *
     * @param beamWidth Maximum number of nodes to keep in the open list
     * @param w Weight for weighted A* (default 1.0)
     * @param maxNodes Maximum node expansions (default unlimited)
     * @param popFromOpenListFunction Custom pop function (optional)
     * @param heuristicFunction Heuristic function for search
     * @param goalTestFunction Goal test predicate
     * @param successorsFunction Successor generation function
     * @param edgeEvaluationFunction Edge validation function (optional)
     * @param maxCost Maximum cost threshold (default unlimited)
     * @param expansionCallback Callback on node expansion (optional)
     * @param maxMemoryMB Maximum memory usage in MB (default unlimited)
     * @param maxRuntimeSeconds Maximum runtime in seconds (default unlimited)
     */
    BeamAgent(size_t beamWidth,
              double w = 1.0,
              int maxNodes = std::numeric_limits<int>::max(),
              std::function<std::pair<std::shared_ptr<Node<State, Action>>, std::pair<double, double>>(
                  std::priority_queue<OpenListEntry, std::vector<OpenListEntry>, std::greater<OpenListEntry>>&)> popFromOpenListFunction = nullptr,
              std::function<double(const Node<State, Action>&)> heuristicFunction = nullptr,
              std::function<bool(const Node<State, Action>&)> goalTestFunction = nullptr,
              std::function<std::vector<std::tuple<Action, State, double>>(const Node<State, Action>&)> successorsFunction = nullptr,
              std::function<bool(const Node<State, Action>&, const Node<State, Action>&)> edgeEvaluationFunction = nullptr,
              double maxCost = std::numeric_limits<double>::max(),
              std::function<void(const Node<State, Action>&, double, double, double)> expansionCallback = nullptr,
              double maxMemoryMB = std::numeric_limits<double>::max(),
              double maxRuntimeSeconds = std::numeric_limits<double>::max())
        : AstarAgent<State, Action>(w, maxNodes, popFromOpenListFunction, heuristicFunction,
                                     goalTestFunction, successorsFunction, edgeEvaluationFunction,
                                     maxCost, expansionCallback, maxMemoryMB, maxRuntimeSeconds),
          beamWidth_(beamWidth) {

        if (beamWidth_ == 0) {
            throw std::invalid_argument("Beam width must be greater than 0");
        }
    }

    virtual ~BeamAgent() = default;

    /**
     * @brief Get the beam width
     */
    size_t getBeamWidth() const {
        return beamWidth_;
    }

    /**
     * @brief Set the beam width (can be adjusted during search)
     */
    void setBeamWidth(size_t width) {
        if (width == 0) {
            throw std::invalid_argument("Beam width must be greater than 0");
        }
        beamWidth_ = width;
    }
};
