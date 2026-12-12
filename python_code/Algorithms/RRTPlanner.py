"""
Discrete RRT planner for MSR (Multi-Stable Robot).

Adapts the RRT (Rapidly-exploring Random Tree) algorithm for the MSR's
discrete action space. Instead of continuous steering, uses greedy
action-space extension: at each iteration, samples a workspace target,
finds the nearest tree node by tip distance, and extends from it by
greedily choosing valid actions that reduce tip-to-target distance.

This serves as a sampling-based baseline for comparison with the
A*-based planning pipeline.
"""

import numpy as np
import random
import time
from ..Algorithms.DataStructures import Node
from ..Algorithms.AStarPlanner import Final_Path, Agent
from ..msr_logger import msr_logger


class RRTAgent(Agent):
    """
    RRT planner for MSR discrete configuration space.

    Uses action-space extension (kinodynamic RRT style): from the nearest
    tree node, greedily applies valid actions that move the tip toward
    the sampled target point.

    Parameters:
        max_iterations: Maximum number of RRT iterations (sample-extend cycles).
        extend_steps: Maximum number of greedy actions per extension.
        goal_bias: Probability of sampling the goal as the target [0, 1].
        goal_test_function: Function(node) -> bool, checks if a node is at goal.
        successors_function: Function(node) -> [(action, new_state, cost), ...].
        edge_evaluation_function: Function(node, prev_node) -> bool, collision check.
        goal_position: np.array, workspace goal position (3,1) or (3,).
        workspace_bounds: [xmin, xmax, ymin, ymax] for random sampling.
        random_action_prob: Probability of taking a random action when greedy
            extension is stuck (no action improves distance).
        seed: Random seed for reproducibility (None = non-deterministic).
    """

    def __init__(self,
                 max_iterations=100000,
                 extend_steps=10,
                 goal_bias=0.15,
                 goal_test_function=None,
                 successors_function=None,
                 edge_evaluation_function=None,
                 goal_position=None,
                 goal_orientation=None,
                 workspace_bounds=None,
                 random_action_prob=0.2,
                 seed=None):
        self.max_iterations = max_iterations
        self.extend_steps = extend_steps
        self.goal_bias = goal_bias
        self.is_goal = goal_test_function
        self.get_successors = successors_function
        self.edge_evaluation = edge_evaluation_function
        self.goal_position = np.array(goal_position).flatten()[:2]  # 2D workspace
        self.goal_orientation = np.array(goal_orientation).flatten() if goal_orientation is not None else None
        self.workspace_bounds = workspace_bounds  # [xmin, xmax, ymin, ymax]
        self.random_action_prob = random_action_prob
        self.number_of_expanded_nodes = 0

        if seed is not None:
            random.seed(seed)
            np.random.seed(seed)

        # Tree storage: list of nodes + tip positions for nearest-neighbor
        self._tree_nodes = []
        self._tree_tips = []  # parallel array of 2D tip positions

    def _get_tip_2d(self, state):
        """Extract 2D tip position from a robot state."""
        pos, _ = state.get_end_effector_position_orientation()
        return np.array(pos).flatten()[:2]

    def _sample_target(self):
        """Sample a 2D workspace target point."""
        if random.random() < self.goal_bias:
            return self.goal_position.copy()
        # Uniform random in workspace bounds
        xmin, xmax, ymin, ymax = self.workspace_bounds
        x = random.uniform(xmin, xmax)
        y = random.uniform(ymin, ymax)
        return np.array([x, y])

    def _nearest_node_index(self, target_2d):
        """Find tree node whose tip is closest to target_2d. Returns index."""
        tips = np.array(self._tree_tips)  # (N, 2)
        dists = np.sum((tips - target_2d) ** 2, axis=1)
        return int(np.argmin(dists))

    def _extend(self, node, target_2d):
        """
        Greedy extension: from node, take up to extend_steps actions that
        reduce tip distance to target_2d. Returns list of new nodes added
        to the tree (may be empty if stuck immediately).
        """
        current_node = node
        new_nodes = []

        for _ in range(self.extend_steps):
            successors = self.get_successors(current_node)
            if not successors:
                break

            current_tip = self._get_tip_2d(current_node.state)
            current_dist = np.sum((current_tip - target_2d) ** 2)

            # Evaluate all successors for distance improvement
            candidates = []
            for action, new_state, cost in successors:
                child_node = Node(new_state, current_node, action, cost)
                if not self.edge_evaluation(child_node, current_node):
                    continue
                child_tip = self._get_tip_2d(new_state)
                child_dist = np.sum((child_tip - target_2d) ** 2)
                candidates.append((child_node, child_tip, child_dist))

            if not candidates:
                break

            # Sort by distance to target
            candidates.sort(key=lambda c: c[2])
            best_node, best_tip, best_dist = candidates[0]

            # If best doesn't improve, try random action with some probability
            if best_dist >= current_dist:
                if random.random() < self.random_action_prob and len(candidates) > 0:
                    # Pick a random collision-free successor
                    chosen = random.choice(candidates)
                    best_node, best_tip, best_dist = chosen
                else:
                    break  # Stuck, stop extending

            # Add to tree
            self._tree_nodes.append(best_node)
            self._tree_tips.append(best_tip)
            new_nodes.append(best_node)
            self.number_of_expanded_nodes += 1

            # Check goal
            if self.is_goal(best_node):
                return new_nodes

            current_node = best_node

        return new_nodes

    def search(self, start_state):
        """
        Main RRT search loop.

        Args:
            start_state: Initial MSR_Kinematic_Model state.

        Returns:
            Final_Path on success, None on failure.
        """
        # Initialize tree with start node
        start_node = Node(start_state, None, None, 0)
        self._tree_nodes = [start_node]
        self._tree_tips = [self._get_tip_2d(start_state)]
        self.number_of_expanded_nodes = 0

        # Check if start is already at goal
        if self.is_goal(start_node):
            actions, states, cost, _ = self.reconstruct_path(start_node, is_goal=True)
            return Final_Path(actions, states, cost, 0)

        start_time = time.time()

        for iteration in range(1, self.max_iterations + 1):
            # Sample target
            target = self._sample_target()

            # Find nearest node
            nearest_idx = self._nearest_node_index(target)
            nearest_node = self._tree_nodes[nearest_idx]

            # Extend toward target
            new_nodes = self._extend(nearest_node, target)

            # Check if any new node reached the goal
            for nd in new_nodes:
                if self.is_goal(nd):
                    actions, states, cost, _ = self.reconstruct_path(nd, is_goal=True)
                    msr_logger.success(
                        f"RRT found solution after {iteration} iterations, "
                        f"{self.number_of_expanded_nodes} node expansions, "
                        f"{time.time() - start_time:.2f}s"
                    )
                    return Final_Path(actions, states, cost, self.number_of_expanded_nodes)

            # Progress logging
            if iteration % 5000 == 0:
                msr_logger.progress(
                    f"RRT iteration {iteration}/{self.max_iterations}, "
                    f"tree size: {len(self._tree_nodes)}, "
                    f"expansions: {self.number_of_expanded_nodes}"
                )

        msr_logger.fail(
            f"RRT failed after {self.max_iterations} iterations, "
            f"{self.number_of_expanded_nodes} expansions, "
            f"tree size: {len(self._tree_nodes)}"
        )
        return self.no_solution()
