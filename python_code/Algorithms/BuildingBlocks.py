''' Building Blocks for the A* Algorithm '''
import numpy as np
import copy
from ..Environment.Environment import Environment as Env
from ..msr_logger import msr_logger
from ..Algorithms.Robots import MSR_Parameters,Actions_MSR
from shapely.geometry import Point
from ..Algorithms.AStarPlanner import Final_Path# Constant cost for each move
MOVE_COST = 1





class BuildingBlocks_Base():
    """
    Base class for A* algorithm building blocks.

    Provides common functionality for all MSR planning variants including:
    - Heuristics (euclidean, arc, potential, MSR_point)
    - Goal checking
    - Successor generation (common parts)
    - Cost calculation
    - Edge evaluation
    - OpenList management

    Subclasses must implement:
    - filter_actions(actions, lastaction, state): Robot-specific action filtering
    - _sort_actions(actions): Robot-specific action sorting
    """

    def __init__(self, input_file,collision_detector=None):
        # Initialize the BuildingBlocks object with input parameters and environment
        self.input_file = input_file
        run_params = input_file.get('run_parameters', {})
        self.heuristic_value_cache = {}
        self.potential_cache = {}
        self.arc_center = None
        self.arc_radius = None
        self.heuristic_nodes_created = 0
        self.heuristic_nodes_expanded = 0
        self.bend_cost = MOVE_COST
        self.extend_cost = MOVE_COST
        self.orient_cost = MOVE_COST
        self.collision_detector = collision_detector
        # self.collision_detection_cache = {}
        self.initial_position = np.array(input_file["robot"]["base_position"]).reshape(3, 1)

        self.initial_orientation = np.array(input_file["robot"]["base_orientation"])
        # Set heuristic function based on input parameters
        heuristic_type = input_file["run_parameters"]["Astar_heuristic"]

        if heuristic_type == 'MSRPoint':
            self.heuristic = self.MSR_point_heuristic
            # Lazy import to avoid circular dependency
            from ..Algorithms import MotionPlanningManager as Sol
            self.solver_for_MSR_point_heuristic = Sol.MSRPointHeuristicManager(Input=copy.deepcopy(input_file))
        elif heuristic_type == 'Euclidean':
            self.heuristic = self.euclidean_heuristic   # Adding a small random factor to avoid ties
        elif heuristic_type == 'Arc':
            self.heuristic = self.arc_heuristic
        elif heuristic_type == 'Potential':
            self.heuristic = self.potential_heuristic
        else:
            self.heuristic = self.no_heuristic
        
        # Set step sizes and tolerances
        self.length_of_extention =MSR_Parameters.extended_link_length - MSR_Parameters.contracted_link_length
        self.bend_angle = MSR_Parameters.bent_link_angle
        self.length_of_bent_link = MSR_Parameters.bent_link_length -  MSR_Parameters.contracted_link_length
        # Precompute inverse values for efficiency (multiplication instead of division)
        self.inv_length_of_extention = 1.0 / self.length_of_extention if self.length_of_extention != 0 else 1.0 / 100
        self.inv_bend_angle = 1.0 / self.bend_angle if self.bend_angle != 0 else 1.0 / (np.pi / 2)
        self.goal_tolerance_radius = input_file["goal"]["tolerance_radius"]
        self.goal_orientation_tolerance_angle = input_file["goal"]["orientation_tolerance_rad"]
        self.goal_position = np.array(input_file["goal"]["position"]).reshape(3, 1)
        self.goal_orientation =np.array(input_file["goal"]["orientation"]).reshape(3, 1)
        # Deep copy the environment for collision checking
        # Set whether to run until the open list is empty
        self.run_until_empty_openlist = run_params.get('run_until_empty_open_set', False)
        self.minimal_distance_from_goal = np.inf
        self.maximal_distance_from_start = 0
        self.number_of_created_nodes = 0
        self.closest_node = None
    def no_heuristic(self,node):
        return 0
    def arc_heuristic(self,node):

        
        state = node.state
        if self.arc_center is None:
            self.arc_center,self.arc_radius = equidistant_perp_center(self.goal_position.flatten(),MSR_Parameters.initial_base_position,self.goal_orientation.flatten(),return_signed=False)
        # Get end effector position
        end_effector_pos, _ = state.get_end_effector_position_orientation()

        if self.arc_center is not None and self.arc_radius is not None:

            # Calculate distance from end effector to arc center
            dist_to_center = np.linalg.norm(end_effector_pos[:2] - self.arc_center)

            # Distance from end effector to the arc (shortest distance)
            dist_to_arc = abs(dist_to_center - abs(self.arc_radius))

            # Distance from goal to arc center
            # Calculate arc length from current position to goal position
            # First, find the closest point on the arc to the current end effector position
            vec_to_effector = end_effector_pos[:2] - self.arc_center
            if np.linalg.norm(vec_to_effector) > 1e-10:  # Avoid division by zero
                closest_point_on_arc = self.arc_center + abs(self.arc_radius) * (vec_to_effector / np.linalg.norm(vec_to_effector))
            else:
                closest_point_on_arc = self.arc_center + np.array([abs(self.arc_radius), 0])
            
            # Calculate angles for arc length computation
            vec_closest_to_center = closest_point_on_arc - self.arc_center
            vec_goal_to_center = self.goal_position[:2].flatten() - self.arc_center
            
            # Calculate the angle between closest point and goal position on the arc
            # taking into account the direction of the tangent vector
            
            # Get the tangent direction at the current position
            # Tangent is perpendicular to the radius vector
            vec_to_effector_normalized = vec_to_effector / np.linalg.norm(vec_to_effector)
            tangent_at_current = np.array([-vec_to_effector_normalized[1], vec_to_effector_normalized[0]])
            
            # Vector from current position to goal
            vec_current_to_goal = self.goal_position[:2].flatten() - end_effector_pos[:2]
            
            # Project the goal direction onto the tangent to determine arc direction
            tangent_projection = np.dot(vec_current_to_goal, tangent_at_current)
            arc_direction = 1 if tangent_projection >= 0 else -1
            if np.linalg.norm(vec_closest_to_center) > 1e-10 and np.linalg.norm(vec_goal_to_center) > 1e-10:
                cos_angle = np.dot(vec_closest_to_center, vec_goal_to_center) / (
                np.linalg.norm(vec_closest_to_center) * np.linalg.norm(vec_goal_to_center))
                cos_angle = np.clip(cos_angle, -1.0, 1.0)  # Ensure valid range for arccos
                angle_between = np.arccos(cos_angle)
                
                # Check if we need to go the long way around the arc
                # Use cross product to determine if we need the reflex angle
                cross_product = vec_closest_to_center[0] * vec_goal_to_center[1] - vec_closest_to_center[1] * vec_goal_to_center[0]
                if (arc_direction > 0 and cross_product < 0) or (arc_direction < 0 and cross_product > 0):
                    angle_between = 2 * np.pi - angle_between
                
                arc_length_to_goal = abs(self.arc_radius) * angle_between
            else:
                arc_length_to_goal = 0
        else:
            arc_length_to_goal = np.linalg.norm(self.goal_position- end_effector_pos)    
            dist_to_arc = 0
        # Remaining distance from arc to goal
        # Create a shapely point at the goal position for visualization
        # goal_point = Point(self.goal_position[0], self.goal_position[1]).buffer(arc_radius)
        # msr_logger.visualize_polygon(goal_point)
        # Plot the circle with center arc_center and radius arc_radius

        # The remaining distance from arc to goal is zero since we're already calculating arc_length_to_goal
        # Total heuristic estimate
        return (dist_to_arc + arc_length_to_goal)/self.length_of_extention
    # Heuristic function that always returns 0 (no heuristic)

                



    def get_MHAstar_heuristics(self):
        # return [self.no_heuristic,self.euclidean_heuristic,self.arc_heuristic]

        return [self.no_heuristic,self.euclidean_distance_heuristic,self.angular_distance_heuristic,self.arc_heuristic]
    def MSR_point_heuristic(self,node , prev_heuristic_value=None):
        start_state = node.state
        if start_state.__hash__() in self.heuristic_value_cache:
            msr_logger.info(f"Cache hit, value:{self.heuristic_value_cache[start_state.__hash__()]}")
            return self.heuristic_value_cache[start_state.__hash__()]
        # Lazy import to avoid circular dependency
        from ..Algorithms import MotionPlanningManager as Sol
        self.solver_for_MSR_point_heuristic = Sol.MSRPointHeuristicManager(Input=self.input_file,robot=start_state)
        
        self.solver_for_MSR_point_heuristic.preprocess_environment( self.collision_detector)   
        prevlevel = msr_logger.level
        msr_logger.setLevel("CRITICAL")
        result = self.solver_for_MSR_point_heuristic.solve()
        msr_logger.setLevel(prevlevel)
        
        # Handle both Final_Path objects and tuple returns
        if isinstance(result, Final_Path):
            actions = result.actions
            states = result.states
            cost = result.cost
            number_of_expanded_nodes = result.node_expansions
            number_of_created_nodes = 0  # Not available in Final_Path
        elif result is None:
            actions, states, cost, number_of_expanded_nodes, number_of_created_nodes = None, None, float('inf'), 0, 0
        else:
            # Handle tuple format for backward compatibility
            actions, states, cost, number_of_expanded_nodes, number_of_created_nodes = result
        
        self.heuristic_nodes_created += number_of_created_nodes
        self.heuristic_nodes_expanded += number_of_expanded_nodes
        
        if states is not None and len(states)>1 and self.is_goal_state(states[-1]):
            msr_logger.progress("MSR Point Found Path")
            cummulative_cost = 0
            prev_state = None

            for index, (state, action) in enumerate(reversed(list(zip(states, actions)))):
                if index == 0:
                    prev_state = state
                    self.heuristic_value_cache[state.__hash__()] =  0 

                    prev_action = action
                    continue
                elif state == None:
                    continue
                cummulative_cost += self.cost(state=prev_state, prev_state=state, action=prev_action)
                self.heuristic_value_cache[state.__hash__()] =  cummulative_cost 
                prev_state = state
                prev_action = action

        else:
            msr_logger.warning("MSR Point Returning Approximate Heuristic")
            cost = cost + self.euclidean_heuristic(node=None,state=states[-1])

        self.heuristic_value_cache[start_state.__hash__()] = cost
        return cost
    def potential_heuristic(self, node):
        original_state = node.state.copy()
        original_config = original_state.get_link_states()
        current_actuator_pos = original_state.current_link()
        actuator_oriented_right = original_state.actuator.is_oriented_right
        
        # Check if this state's potential is already cached
        state_hash = original_state.__hash__()
        if state_hash in self.potential_cache:
            return self.potential_cache[state_hash]
        
        # Start with current euclidean heuristic as baseline
        min_potential = self.euclidean_heuristic(node=None, state=original_state)
        
        # Iterate through all links to find contracted ones
        for link_idx in range(len(original_config)):
            # Get state from tuple (original_config now contains tuples)
            link_state, delta_len, delta_orient = original_config[link_idx]
            
            # Only consider contracted links (unchanged links)
            if link_state == "C":
                # Try different state changes for this contracted link
                potential_states = []
                
                # Always can extend (no orientation change needed)
                potential_states.append(("E", 0))  # (state, orientation_penalty)
                
                # Can bend right - check if orientation change is needed
                if actuator_oriented_right:
                    potential_states.append(("BR", 0))  # No orientation change needed
                else:
                    potential_states.append(("BR", 1))  # Orientation change needed
                
                # Can bend left - check if orientation change is needed
                if not actuator_oriented_right:
                    potential_states.append(("BL", 0))  # No orientation change needed
                else:
                    potential_states.append(("BL", 1))  # Orientation change needed
                
                # For each potential state change
                for new_state, orientation_penalty in potential_states:
                    # Create a modified configuration (preserve delta values)
                    modified_config = original_config.copy()
                    modified_config[link_idx] = (new_state, delta_len, delta_orient)
                    
                    # Check collision cache first
                    if self.collision_detector and self.collision_detector.check_cache(original_config, modified_config):
                        continue  # Skip this configuration if it's in collision
                    
                    # Create a temporary state with the modified configuration
                    temp_state = original_state.copy()
                    temp_state.set_link_states(modified_config)
                    
                    # Calculate euclidean heuristic for this modified state
                    euclidean_value = self.euclidean_heuristic(node=None, state=temp_state)
                    
                    # Add distance between changed link and current actuator position
                    actuator_distance = abs(link_idx - current_actuator_pos)
                    
                    # Total potential for this change (including orientation penalty)
                    total_potential = euclidean_value + actuator_distance + orientation_penalty
                    
                    # Keep track of minimum potential
                    min_potential = min(min_potential, total_potential)
        
        # If no contracted links found or all were in collision, return 0
        if min_potential == float('inf'):
            min_potential = 0
        
        # Cache the result
        self.potential_cache[state_hash] = min_potential
        
        return min_potential

    # Heuristic function to calculate the estimated cost to the goal using Euclidean distance and angular distance
    def euclidean_heuristic(self,node,state=None):
        if state is None:
            state = node.state
        # end_effector_pos, end_effector_orient = state.get_end_effector_position_orientation()
        # euclidean_dist_from_goal = self.calc_dist(end_effector_pos, self.goal_position)
        # angular_dist_from_goal = self.calc_angular_dist(end_effector_orient, self.goal_orientation)

        # min_num_bends = np.abs(angular_dist_from_goal) / self.bend_angle
        # # max_dist_after_bends = np.linalg.norm(end_effector_pos)*np.sin(angular_dist_from_goal)
        # min_extentions = np.abs((euclidean_dist_from_goal )) / self.length_of_extention
        end_effector_pos, end_effector_orient = state.get_end_effector_position_orientation()
        euclidean_dist_from_goal = self.calc_dist(end_effector_pos, self.goal_position)
        angular_dist_from_goal = self.calc_angular_dist(end_effector_orient, self.goal_orientation)

        min_num_bends = round(np.abs(angular_dist_from_goal) * self.inv_bend_angle, 1)
        min_extentions = round(euclidean_dist_from_goal * self.inv_length_of_extention, 1)
        # Normalize distances by step sizes and combine them
        # return 0

        return 2*(min_num_bends + min_extentions)
    def euclidean_distance_heuristic(self, node):
        state = node.state
        end_effector_pos, _ = state.get_end_effector_position_orientation()
        euclidean_dist_from_goal = self.calc_dist(end_effector_pos, self.goal_position)
        min_extentions = np.abs((euclidean_dist_from_goal )) / self.length_of_extention

        return int(min_extentions*2)
    def angular_distance_heuristic(self, node):
        state = node.state
        end_effector_pos, end_effector_orient = state.get_end_effector_position_orientation()
        euclidean_dist_from_goal = self.calc_dist(end_effector_pos, self.goal_position)
        angular_dist_from_goal = self.calc_angular_dist(end_effector_orient, self.goal_orientation)
        min_num_bends = np.abs(angular_dist_from_goal) / self.bend_angle

        return int(min_num_bends*2)
    # Abstract methods that must be implemented by subclasses
    def filter_actions(self, actions, lastaction, state=None):
        """
        Filter actions based on robot-specific constraints.

        Args:
            actions: List of valid actions from robot
            lastaction: Previous action (may be None)
            state: Current state (optional)

        Returns:
            Filtered list of actions
        """
        raise NotImplementedError("Subclasses must implement filter_actions()")

    def _sort_actions(self, actions):
        """
        Sort actions for consistent ordering (robot-specific).

        Args:
            actions: List of actions to sort

        Returns:
            Sorted list of actions
        """
        raise NotImplementedError("Subclasses must implement _sort_actions()")

    def successors(self, node):
        """
        Generate successor states from the current node.

        Args:
            node: Current node in the search tree

        Returns:
            List of (action, new_state, cost) tuples
        """
        state = node.state
        # Generate successor states from the current state
        actions = state.get_valid_actions()  # Get valid actions for the current state
        actions = self.filter_actions(actions, node.action)

        # Sort actions using robot-specific sorting
        actions = self._sort_actions(actions)

        successors = []

        for action in actions:
            # Create a new state by applying the action
            if self.collision_detector.check_cache(state.get_link_states(),state.get_link_states_after_action(action)):
                continue
            new_state = state.copy()

            if not new_state.do_action(action):
                continue

            # if CollisionDetectionCache.is_in_collision_cache(new_state.links):
            #     continue

            # Add the new state to the list of successors
            cost = self.cost(state=new_state, prev_state=state, action=action)
            self.number_of_created_nodes += 1

            successors.append((action, new_state.copy(), cost))
            # Check if the new state is in the cache
        return successors
        
    def edge_evaluation(self,node,prev_node):

        if node is None:
            return False
        if self.collision_detector is None:
            return True
        elif prev_node is None and node is not None:
            return not self.collision_detector(node.state)
        elif node is not None and prev_node is not None:
            return not self.collision_detector(node.state,prev_node.state)
        return False
    def is_goal_state(self,state):
        end_effector_pos, end_effector_orient = state.get_end_effector_position_orientation()
        euclidean_dist_from_goal = self.calc_dist(end_effector_pos, self.goal_position)
        angular_dist_from_goal = self.calc_angular_dist(end_effector_orient, self.goal_orientation)
        return euclidean_dist_from_goal < self.goal_tolerance_radius and angular_dist_from_goal < self.goal_orientation_tolerance_angle

    def is_goal(self, node = None,state = None):
        if state is None:
            state = node.state
        # Check if the current state is the goal state
        if self.run_until_empty_openlist:
            return False
        
    # Calculate distances to the goal
        end_effector_pos, end_effector_orient = state.get_end_effector_position_orientation()
        euclidean_dist_from_goal = self.calc_dist(end_effector_pos, self.goal_position)
        angular_dist_from_goal = self.calc_angular_dist(end_effector_orient, self.goal_orientation)

        if euclidean_dist_from_goal > self.maximal_distance_from_start:
            self.maximal_distance_from_start = euclidean_dist_from_goal
            # msr_logger.info(msg =f"New Maximal Distance from Start: {self.maximal_distance_from_start.item():.2f}")
            msr_logger.visualize_custom(state)
        if euclidean_dist_from_goal + angular_dist_from_goal < self.minimal_distance_from_goal:
            msr_logger.progress(msg =f"Angular Distance (deg): {np.degrees(angular_dist_from_goal):.2f}, Euclidean Distance: {euclidean_dist_from_goal:.2f}")
            msr_logger.visualize_closest_state(state)

            self.minimal_distance_from_goal = euclidean_dist_from_goal + angular_dist_from_goal
            self.closest_node = node
            
        return euclidean_dist_from_goal < self.goal_tolerance_radius and angular_dist_from_goal < self.goal_orientation_tolerance_angle

    def cost(self,state = None, prev_state = None, action = None):
        # if action.name == 'O' or action.name == 'MB'or action.name == 'MF':
        #     return MOVE_COST * 0.5
        ''' Calculate the cost of moving from prev_state to state using action '''
    

        return MOVE_COST
        


    def calc_dist(self, other_position, position):
        ''' Calculate the Euclidean distance between two points '''
        sum_squares = (other_position[0] - position[0])**2 + (other_position[1] - position[1])**2 + (other_position[2] - position[2])**2
        return float(np.sqrt(sum_squares))

    def calc_angular_dist(self, unitvec1, unitvec2):
        ''' Calculate the angular distance between two unit vectors '''
        prod = np.dot(unitvec1, unitvec2) / (np.linalg.norm(unitvec1) * np.linalg.norm(unitvec2))
        # Clamp prod to valid range [-1, 1] to avoid domain errors in arccos
        prod = np.clip(prod, -1.0, 1.0)
        angle = np.arccos(prod)
        return float(angle)
    def pop_item_from_openlist(self,openlist):
        # Get the item with the lowest f-value from the open list

        return openlist.popitem() if openlist else None

    def log_plot_state(self, state, ax=None):
        ''' Log the current state for plotting '''
        # Visualize the robot's frustas (link volumes) for debugging
        import matplotlib.pyplot as plt


        if ax is None:
            msr_logger.visualizer
        else:
            msr_logger.info("State does not support 2D link visualization.")

def equidistant_perp_center(A, B, V, *, return_signed=False, atol=1e-12):
    """
    Given A, B, V (2D or 3D with z ignored), find C and R such that:
      1) |C - A| = |C - B| = R
      2) (A - C) ⟂ V

    Returns
    -------
    C : np.ndarray shape (2,)
        The center point C.
    R : float
        The radius (unsigned by default; signed if return_signed=True).

    Raises
    ------
    ValueError on degeneracies (A==B with V nonzero -> infinite solutions;
    V==0; or (A-B) parallel to V -> no solution).
    """
    A = np.asarray(A, dtype=float).ravel()
    B = np.asarray(B, dtype=float).ravel()
    V = np.asarray(V, dtype=float).ravel()

    if A.size == 3: A = A[:2]
    if B.size == 3: B = B[:2]
    if V.size == 3: V = V[:2]
    if A.size != 2 or B.size != 2 or V.size != 2:
        raise ValueError("A, B, V must be 2D or 3D (z ignored).")

    if np.linalg.norm(V) <= atol:
        raise ValueError("V must be nonzero.")

    d = A - B
    d2 = float(np.dot(d, d))
    if d2 <= atol:
        raise ValueError("A and B coincide: infinitely many solutions along the line through A ⟂ V.")

    t = V / np.linalg.norm(V)
    n = np.array([-t[1], t[0]])  # +90° rotation of t

    # 2D scalar cross product (A-B) × t
    cross = d[0]*t[1] - d[1]*t[0]
    if abs(cross) <= atol:
        return None, None  # A-B parallel to V: no solution

    # Parameter along n
    s = d2 / (2.0 * cross)      # NOTE: sign matters; radius is |s|
    C = A + s * n
    R = s if return_signed else abs(s)
    return C, R


class BuildingBlocks_MSR(BuildingBlocks_Base):
    """
    Building blocks for MSR with actuator-based control.

    Handles enum-based actions (B, E, C, O, MF, MB) with actuator-specific
    filtering logic.
    """

    def filter_actions(self, actions, lastaction, state=None):
        """
        Filter enum-based actions for MSR_Kinematic_Model.

        Removes certain actions based on previous action to improve search:
        - Always removes C (Contract) and MB (Move Backward)
        - Prevents consecutive E (Extend) actions
        - Prevents consecutive O (Orient) actions
        - Prevents MF after MB and vice versa
        """
        # Always filter C and MB
        actions = [Action for Action in actions if Action.name != 'C']
        # actions = [Action for Action in actions if Action.name != 'MB']

        # Additional filtering based on previous action
        if lastaction is not None:
            if lastaction.name == 'E':
                actions = [Action for Action in actions if Action.name != 'E']
            if lastaction.name == 'O':
                actions = [Action for Action in actions if Action.name != 'O']
            if lastaction.name == 'MF':
                actions = [Action for Action in actions if Action.name != 'MB']
            if lastaction.name == 'MB':
                actions = [Action for Action in actions if Action.name != 'MF']

        return actions

    def _sort_actions(self, actions):
        """
        Sort enum actions by their enum value for consistent ordering.
        """
        return sorted(actions, key=lambda a: a.value)


# Legacy alias for backward compatibility
class BuildingBlocks(BuildingBlocks_MSR):
    """
    Legacy BuildingBlocks class - defaults to MSR variant.

    For backward compatibility, this class defaults to the MSR_Kinematic_Model
    behavior. New code should explicitly use BuildingBlocks_MSR.
    """
    pass


# Export all classes
__all__ = [
    'BuildingBlocks_Base',
    'BuildingBlocks_MSR',
    'BuildingBlocks',  # Legacy
    'MOVE_COST',
]
