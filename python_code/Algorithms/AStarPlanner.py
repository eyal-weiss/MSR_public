import heapdict
import queue
from ..Algorithms.DataStructures import Node
import numpy as np
import copy
from ..msr_logger import msr_logger
class Final_Path:
    def __init__(self,actions,states,cost,node_expansions):
        self.actions = actions
        self.states = states
        self.cost = cost
        self.node_expansions = node_expansions
# Base Agent class for search algorithms
class Agent:
    def reconstruct_path(self, node, is_goal=False):
        """
        Reconstructs the path from the start node to the given node.
        Returns actions, states, cost, and nodes along the path.
        """
        actions = []
        states = []
        nodes = []
        cost = 0
        while node.parent:
            actions.append(node.action)
            states.append(node.state)
            nodes.append(node)
            cost += node.cost
            node = node.parent

        actions.reverse()
        states.reverse()
        return actions, states, cost, nodes

    def no_solution(self):
        """
        Handles the case when no solution is found.
        Returns None indicating no solution found.
        """
        msr_logger.fail("no solution found")
        return None


# Standard A* Agent implementation

class AstarAgent(Agent):
    def __init__(self,
                  w=1,
                 max_nodes=np.inf,
                 pop_From_open_list_function = None,
                 heuristic_function = None,
                 goal_test_function = None,
                 successors_function = None,
                 edge_evaluation_function = None,
                 max_cost=np.inf,
                 expansion_callback=None):
        """
        Initializes the A* agent.
        w: heuristic weight
        max_nodes: maximum number of nodes to expand
        pop_From_open_list_function: function to pop from open list
        heuristic_function: heuristic function
        goal_test_function: goal test function
        successors_function: successors function
        edge_evaluation_function: edge evaluation function
        max_cost: maximum allowed cost
        expansion_callback: optional callback(node, f_val, g_val, h_val) called on each expansion
        """

        self.number_of_expanded_nodes = 0
        self.w = w
        self.use_heuristic = (w != 0)  # Cache for hot loop optimization
        self.max_nodes = max_nodes
        self.closed_list = {}
        self.max_cost = max_cost
        self.open_lists = heapdict.heapdict()
        self.insertion_counter = 0  # Explicit counter for FIFO tie-breaking
        self.pop_item_from_openlist_function = pop_From_open_list_function
        self.is_goal = goal_test_function
        self.get_successors = successors_function
        self.edge_evaluation = edge_evaluation_function
        self.heuristic = heuristic_function
        self.expansion_callback = expansion_callback  # Optional tracking callback
    def pop_item_from_openlist(self,openlists = None):
         return self.pop_item_from_openlist_function(
                self.open_lists
            )
    def is_open_list_empty(self, open_list=None):
        """
        Checks if the open list is empty.
        """
        return len(self.open_lists) == 0




    def search(self, start_state):
        """
        Main A* search loop.
        Returns actions, states, cost, and statistics.
        """
        start_node = self.add_start_node_to_open_list(start_state)
        self.number_of_expanded_nodes = 0

        while True and self.number_of_expanded_nodes < self.max_nodes:
            if self.is_open_list_empty(self.open_lists):
                return self.no_solution()
            # Pop the node with the lowest f value
            current_node, priority_tuple = self.pop_item_from_openlist(
                self.open_lists
            )
            # Unpack priority tuple: (f, action_value, insertion_order)
            if len(priority_tuple) == 3:
                f_val, action_val, insertion_order = priority_tuple
            elif len(priority_tuple) == 2:
                # Backwards compatibility
                f_val, action_val = priority_tuple
            else:
                # Old format
                f_val, cumulative_cost = priority_tuple

            # Calculate cumulative cost from f and h
            if self.use_heuristic:
                # For weighted A*, extract g-value: g = f - w*h
                cumulative_cost = f_val - self.w * self.heuristic(current_node) if self.heuristic else f_val
            else:
                cumulative_cost = f_val

            if self.is_goal(current_node):
                actions, states, cost, nodes = self.reconstruct_path(
                    current_node, is_goal=True
                )
                return Final_Path(actions, states, cost, self.number_of_expanded_nodes)

            self.closed_list[current_node] = cumulative_cost

            # Expand the current node
            self.number_of_expanded_nodes += 1

            # Call expansion callback if provided (for testing/debugging)
            if self.expansion_callback is not None:
                h_val = f_val - cumulative_cost
                self.expansion_callback(current_node, f_val, cumulative_cost, h_val)

            if self.number_of_expanded_nodes % 1000 == 0:
                msr_logger.progress(
                    f"Number of expanded nodes: {self.number_of_expanded_nodes}"
                )

            successors = self.get_successors(current_node)
            self.update_open_and_closed_lists(successors, current_node, cumulative_cost)

        return self.no_solution()

    def add_start_node_to_open_list(self, start_state):
        """
        Adds the start node to the open list.
        """
        start_node = Node(start_state, None, None, 0)
        f_start_node = start_node.cost + (
            self.w * self.heuristic(start_node) if self.use_heuristic else 0
        )
        # Store (f, action_value, insertion_order) for deterministic tie-breaking
        action_value = 0  # Start node has no action
        self.open_lists[start_node] = (f_start_node, action_value, self.insertion_counter)
        self.insertion_counter += 1
        return start_node

    def update_open_and_closed_lists(self, successors, current_node, cumulative_cost):
        """
        Updates the open and closed lists with the successors of the current node.
        """
        for action, new_state, cost in successors:
            if cost is np.inf:
                continue
            new_node = Node(new_state, current_node, action, cost)

            if not self.edge_evaluation(new_node, current_node):
                continue

            new_cumulative_cost = cumulative_cost + cost
            new_f = new_cumulative_cost + (
                self.w * self.heuristic(new_node) if self.use_heuristic else 0
            )

            # 3-level priority: (f_value, action_value, insertion_order)
            action_value = new_node.action.value if new_node.action is not None else 0

            if new_node in self.closed_list:
                if self.closed_list[new_node] > new_cumulative_cost:
                    self.closed_list.pop(new_node)
                    # Keep original insertion order when reopening from closed list
                    self.open_lists[new_node] = (new_f, action_value, self.insertion_counter)
                    self.insertion_counter += 1
            elif new_node in self.open_lists:
                old_priority = self.open_lists[new_node]
                # Compare: if new path is better (lower f), or same f but came from better action
                if old_priority[0] > new_f or (old_priority[0] == new_f and old_priority[1] > action_value):
                    # Preserve original insertion order (old_priority[2]) when updating
                    old_insertion_order = old_priority[2]
                    self.open_lists.pop(new_node)
                    self.open_lists[new_node] = (new_f, action_value, old_insertion_order)
            else:
                self.open_lists[new_node] = (new_f, action_value, self.insertion_counter)
                self.insertion_counter += 1


# Multi-Heuristic A* Agent implementation
class MHAstarAgent(AstarAgent):
    def __init__(self,
                  w=1,
                    max_nodes=np.inf, 
                 pop_From_open_list_function=None,
                 heuristic_functions=None,
                 goal_test_function=None,
                 successors_function=None,
                 edge_evaluation_function=None,
                 max_cost=np.inf):
        """
        Initializes the MHA* agent.
        Uses multiple heuristics and maintains an open list for each.
        """
        super().__init__(w, max_nodes, pop_From_open_list_function, 
                        None, goal_test_function, successors_function, 
                        edge_evaluation_function, max_cost)
        self.heuristics = heuristic_functions if heuristic_functions else []
        self.open_lists = [
            heapdict.heapdict() for _ in range(len(self.heuristics))
        ]  # One open list for each heuristic
        self.current_heuristic_index = 0
    def add_start_node_to_open_list(self, start_state):
        """
        Adds the start node to all open lists (one per heuristic).
        """
        start_node = Node(start_state, None, None, 0)
        for i, heuristic in enumerate(self.heuristics):
            f_start_node = start_node.cost + (
                self.w * heuristic(start_node) if self.use_heuristic else 0
            )
            self.open_lists[i][start_node] = (f_start_node, 0)
        return start_node

    def is_open_list_empty(self, open_list):
        """
        Checks if the current open list is empty.
        """
        return len(self.open_lists[self.current_heuristic_index]) == 0

    def pop_item_from_openlist(self, open_list=None):
        """
        Pops the node with the lowest f-value from the current open list.
        Rotates to the next heuristic for the next iteration.
        """
        current_list = self.open_lists[self.current_heuristic_index]
        item = self.pop_item_from_openlist_function(current_list)
        self.current_heuristic_index = (
            self.current_heuristic_index + 1
        ) % len(self.heuristics)
        return item

    def update_open_and_closed_lists(self, successors, current_node, cumulative_cost):
        """
        Updates all open lists and the closed list with the successors.
        """
        for action, new_state, cost in successors:
            if cost is np.inf:
                continue
            new_node = Node(new_state, current_node, action, cost)

            if not self.edge_evaluation(new_node, current_node):
                continue

            new_cumulative_cost = cumulative_cost + cost

            for i, heuristic in enumerate(self.heuristics):
                new_f = new_cumulative_cost + (
                    self.w * heuristic(new_node) if self.use_heuristic else 0
                )

                if new_node in self.closed_list:
                    if self.closed_list[new_node] > new_cumulative_cost:
                        self.closed_list.pop(new_node)
                        self.open_lists[i][new_node] = (new_f, new_cumulative_cost)

                if new_node in self.open_lists[i]:
                    if self.open_lists[i][new_node][1] > new_cumulative_cost:
                        self.open_lists[i].pop(new_node)
                        self.open_lists[i][new_node] = (new_f, new_cumulative_cost)

                else:
                    self.open_lists[i][new_node] = (
                        new_f,
                        cumulative_cost + new_node.cost,
                    )

