import copy
import numpy as np
from collections import defaultdict
from shapely.geometry import Point, Polygon
import logging
class Node:
    """
    Represents a node in a search tree or graph.
    Each node contains:
    - state: The state represented by this node.
    - parent: A reference to its parent node in the search tree.
    - action: The action that led to this state.
    - cost: The cost associated with reaching this state.
    """
    def __init__(self, state, parent, action, cost) -> None:
        self.state = state  # The state represented by this node
        self.parent = parent  # The parent node in the search tree
        self.action = action  # The action that led to this state
        self.cost = cost  # The cost to reach this state
        
    # Make Node class instances usable as keys in a dictionary
    def __hash__(self) -> int:
        return self.state.__hash__()

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, Node):
            return False
        return self.state.__eq__(other.state)


