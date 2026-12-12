#pragma once

#include <memory>
#include <functional>

/**
 * @brief Represents a node in the search tree.
 *
 * @tparam State The state type (e.g., robot configuration)
 * @tparam Action The action type (e.g., robot actions)
 */
template<typename State, typename Action>
struct Node {
    State state;
    std::shared_ptr<Node> parent;
    Action action;
    double cost;

    Node() : cost(0.0) {}
    Node(const State& s, std::shared_ptr<Node> p, const Action& a, double c)
        : state(s), parent(p), action(a), cost(c) {}

    bool operator==(const Node& other) const {
        return state == other.state;
    }
};

/**
 * @brief Hash function for Node to enable use in unordered containers.
 */
template<typename State, typename Action>
struct NodeHash {
    std::size_t operator()(const Node<State, Action>& node) const {
        return std::hash<State>{}(node.state);
    }
};