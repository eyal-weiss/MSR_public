"""
Multi-Stable Robot (MSR) Implementation

This module contains the core robot classes for MSR motion planning:
- MSR_Kinematic_Model: Full kinematic model for complex motion planning
- PointRobot: Simplified point representation for efficient path planning
- Supporting classes for parameters, links, actuators, and actions
"""

from ..Environment.Obstacles import Obstacle, CircleObstacle, Point
import numpy as np
import enum as Enum
import copy
import random
from shapely.geometry import Polygon as Polygon
from shapely.ops import unary_union


class Robot:
    """Base robot class for all MSR implementations."""
    pass


class MSR_Base(Robot):
    """
    Base class for Multi-Stable Robot implementations.

    This abstract base class provides common functionality for all MSR variants:
    - Forward kinematics computation
    - Link state management
    - Configuration management
    - Utility methods

    Subclasses must implement:
    - __init__(): Robot initialization
    - get_valid_actions(): Return valid actions for current state
    - do_action(action): Apply an action to the robot
    - get_link_states_after_action(action): Predict state after action
    - copy(): Create a deep copy of the robot
    - __hash__(): Hash function for the robot state
    - __eq__(other): Equality comparison
    """

    def _initialize_parameters(self, **kwargs):
        """
        Initialize MSR parameters - common setup for all MSR variants.

        Args:
            initial_base_position: Starting position [x, y, z]
            number_of_links: Number of links in the robot
            contracted_link_length: Length when contracted
            extended_link_length: Length when extended
            bent_link_length: Length when bent
            bent_link_angle: Bending angle in radians
            link_radius: Physical radius of links
            actuator_step_size: Minimum actuator step (may not be used)
            bend_delta_from_link: Bend actuation offset (may not be used)
            actuation_range: Actuator range (may not be used)
            ldyn, lstat, rmax, rmin: Physical parameters
            scale: Geometric scale factor
        """
        # Extract parameters with defaults
        initial_base_position = kwargs.get('initial_base_position', np.zeros([3, 1]))
        number_of_links = kwargs.get('number_of_links', 30)
        contracted_link_length = kwargs.get('contracted_link_length', 25)
        extended_link_length = kwargs.get('extended_link_length', 50)
        bent_link_length = kwargs.get('bent_link_length', 30)
        bent_link_angle = kwargs.get('bent_link_angle', np.deg2rad(10))
        link_radius = kwargs.get('link_radius', 19)
        actuator_step_size = kwargs.get('actuator_step_size', 1)
        bend_delta_from_link = kwargs.get('bend_delta_from_link', -40)
        actuation_range = kwargs.get('actuator_actuation_length', 125)
        ldyn = kwargs.get('ldyn', 10)
        lstat = kwargs.get('lstat', 20)
        rmax = kwargs.get('rmax', 10)
        rmin = kwargs.get('rmin', 5)
        scale = kwargs.get('scale', 1.0)

        # Initialize MSR parameters
        MSR_Parameters.initialize(
            number_of_links=number_of_links,
            contracted_link_length=contracted_link_length,
            extended_link_length=extended_link_length,
            bent_link_length=bent_link_length,
            bent_link_angle=bent_link_angle,
            link_radius=link_radius,
            initial_base_position=initial_base_position,
            actuator_step_size=actuator_step_size,
            bend_delta_from_link=bend_delta_from_link,
            actuation_range=actuation_range,
            max_link_allowed=number_of_links - 1,
            ldyn=ldyn,
            lstat=lstat,
            rmax=rmax,
            rmin=rmin,
            scale=scale)

        # Return the SCALED number of links (after scaling is applied in initialize)
        return MSR_Parameters.number_of_links

    def update_shape(self):
        """Update the robot's shape by computing forward kinematics."""
        self.forward_kinematics()

    def forward_kinematics(self, LinkNumber=None):
        """
        Compute forward kinematics for the robot.

        Args:
            LinkNumber: Link up to which to compute kinematics (default: all links)

        Returns:
            Tuple of (position, transformation_matrix, all_positions)
        """
        return self.links.forward_kinematics(LinkNumber)

    def get_link_position_rotation(self, link_number=None):
        """
        Get position and rotation matrix for a specific link.

        Args:
            link_number: Link index (default: last link)

        Returns:
            Tuple of (position, rotation_matrix, all_positions)
        """
        if link_number is None:
            link_number = MSR_Parameters.number_of_links - 1
        return self.forward_kinematics(link_number)

    def set_configuration(self, link_states):
        """
        Set the robot configuration from a list of link states.

        Args:
            link_states: List of tuples (state_string, delta_length, delta_orientation)
                        or strings ['E', 'BR', 'BL', 'C'] for backward compatibility
        """
        self.links.set_configuration(link_states)

    def get_configuration(self):
        """
        Get the current robot configuration.

        Returns:
            List of tuples (state_string, delta_length, delta_orientation) for each link
        """
        return self.links.get_configuration()

    def get_link_states(self):
        """
        Get the current states of all links.

        Returns:
            List of tuples (state_string, delta_length, delta_orientation) for each link
        """
        return self.links.get_configuration()

    def set_link_states(self, link_states):
        """
        Set the states of all links in the robot.

        Args:
            link_states: List of tuples (state_string, delta_length, delta_orientation)
                        or strings for backward compatibility
        """
        self.links.set_configuration(link_states)
    
    def get_discrete_states(self):
        """
        Get only the discrete states (without delta values) for all links.
        
        Returns:
            List of state strings ['E', 'BR', 'BL', 'C']
        """
        states = self.get_link_states()
        return [state[0] for state in states]

    def get_end_effector_position_orientation(self):
        """
        Get position and orientation of the end effector.

        Returns:
            Tuple of (position_array, orientation_vector)
        """
        position, transform, _ = self.get_link_position_rotation()
        # Extract the 3x3 rotation matrix from the 4x4 transform
        rotation = transform[:3, :3]
        return position.flatten(), np.array(np.matmul(rotation, np.array([1, 0, 0]))).flatten()

    def length_to_link(self, link_number):
        """
        Calculate total length of the robot up to specified link.

        Args:
            link_number: Link up to which to calculate length

        Returns:
            Total length as float
        """
        if link_number < 0 or link_number >= MSR_Parameters.number_of_links:
            raise ValueError("Invalid link number.")

        total_length = 0
        for i in range(link_number + 1):
            link = self.links[i]
            if link.is_extended:
                total_length += MSR_Parameters.extended_link_length
            elif link.is_bent_left or link.is_bent_right:
                total_length += MSR_Parameters.bent_link_length
            else:
                total_length += MSR_Parameters.contracted_link_length
        return total_length

    def visualize_frustas(self, ax, color='blue', alpha=0.5):
        """
        Visualize robot frustas on given axes.

        Args:
            ax: Matplotlib axes object
            color: Color for visualization
            alpha: Transparency level
        """
        for link in self.links.values():
            if hasattr(link, 'frusta') and link.frusta is not None:
                link.frusta.visualize(ax, color=color, alpha=alpha)

    # Abstract methods that must be implemented by subclasses
    def get_valid_actions(self):
        """Get all valid actions for the current robot configuration."""
        raise NotImplementedError("Subclasses must implement get_valid_actions()")

    def do_action(self, action):
        """Perform a single action on the robot."""
        raise NotImplementedError("Subclasses must implement do_action()")

    def get_link_states_after_action(self, action):
        """Predict link states after applying an action."""
        raise NotImplementedError("Subclasses must implement get_link_states_after_action()")

    def copy(self, Type=None):
        """Create a deep copy of the robot."""
        raise NotImplementedError("Subclasses must implement copy()")

    def __hash__(self):
        """Generate hash for the robot state."""
        raise NotImplementedError("Subclasses must implement __hash__()")

    def __eq__(self, other):
        """Check equality with another robot."""
        raise NotImplementedError("Subclasses must implement __eq__()")


class MSR_Parameters(object):
    """
    Global parameters class for Multi-Stable Robot (MSR) configuration.

    This class stores all physical and operational parameters used across
    the MSR system including link dimensions, actuator properties, and
    kinematic constraints.
    """
    number_of_links = 0
    forward_kinematics_cache = {}
    forward_kinematics_high_res_cache = {}
    actions = None
    initial_base_position = np.zeros([3, 1])
    contracted_link_length = 0
    actuation_range = 100
    extended_link_length = 0
    bend_delta_from_link = 0
    bent_link_length = 0
    bent_link_angle = 0
    sin_of_bent_angle = 0
    cos_of_bent_angle = 0
    link_radius = 0

    # Physical parameters
    ldyn = 10      # Dynamic length component
    lstat = 20     # Static length component
    rmax = 10      # Maximum radius
    rmin = 5       # Minimum radius
    scale = 1.0    # Geometric scale factor

    @staticmethod
    def initialize(initial_base_position=np.zeros([1, 3]),
                   number_of_links=30,
                   bent_link_length=30,
                   bent_link_angle=np.deg2rad(10),
                   link_radius=19,
                   max_link_allowed=30,
                   bend_delta_from_link=-40,
                   actuator_step_size=1,
                   actuation_range=125,
                   ldyn=15,
                   lstat=25,
                   rmax=10,
                   rmin=5,
                   contracted_link_length=25,
                   extended_link_length=50,
                   scale=1.0):
        """
        Initialize MSR parameters with given configuration.

        Args:
            initial_base_position: Starting position of the robot base [x, y, z]
            number_of_links: Total number of links in the robot (base value before scaling)
            bent_link_length: Length of links when bent (base value before scaling)
            bent_link_angle: Angle of bend in radians (base value before scaling)
            link_radius: Physical radius of each link (NOT scaled)
            max_link_allowed: Maximum link index for actuator positioning
            bend_delta_from_link: Offset for bend actuation
            actuator_step_size: Minimum step size for actuator movement
            actuation_range: Maximum range of actuator influence
            ldyn: Dynamic length component (base value before scaling)
            lstat: Static length component (base value before scaling)
            rmax: Maximum radius (NOT scaled - radii stay constant)
            rmin: Minimum radius (NOT scaled - radii stay constant)
            contracted_link_length: Length when fully contracted (base value before scaling)
            extended_link_length: Length when fully extended (base value before scaling)
            scale: Scale factor - multiplies number of links, divides lengths and bend angle
                   to maintain same overall robot shape
        """
        # Apply scale transformations:
        # - Number of links is multiplied by scale
        # - Link lengths are divided by scale (more links, shorter each)
        # - Bend angle is divided by scale (more links, smaller bends to maintain shape)
        # - Radii remain unchanged
        
        scaled_number_of_links = int(number_of_links * scale)
        scaled_ldyn = ldyn / scale
        scaled_lstat = lstat / scale
        scaled_bent_link_angle = bent_link_angle / scale
        
        MSR_Parameters.number_of_links = scaled_number_of_links
        MSR_Parameters.contracted_link_length = scaled_lstat - scaled_ldyn
        MSR_Parameters.extended_link_length = scaled_lstat + scaled_ldyn
        MSR_Parameters.bent_link_length = scaled_lstat
        MSR_Parameters.bent_link_angle = scaled_bent_link_angle
        MSR_Parameters.sin_of_bent_angle = np.sin(scaled_bent_link_angle)
        MSR_Parameters.cos_of_bent_angle = np.cos(scaled_bent_link_angle)
        MSR_Parameters.link_radius = link_radius  # NOT scaled
        MSR_Parameters.ldyn = scaled_ldyn
        MSR_Parameters.lstat = scaled_lstat
        MSR_Parameters.rmax = rmax  # NOT scaled
        MSR_Parameters.rmin = rmin  # NOT scaled
        MSR_Parameters.scale = scale
        MSR_Parameters.max_link_allowed = max_link_allowed
        MSR_Parameters.bend_delta_from_link = bend_delta_from_link
        MSR_Parameters.actuator_step_size = actuator_step_size
        MSR_Parameters.actuation_range = actuation_range
        MSR_Parameters.forward_kinematics_cache = {}
        MSR_Parameters.actions = None
        MSR_Parameters.initial_base_position = np.array(initial_base_position, dtype=np.float64).reshape(-1)
        MSR_Parameters.initial_base_orientation = 0
        
class MSR_Kinematic_Model(MSR_Base):
    """
    Multi-Stable Robot kinematic model with actuator-based control.

    This class implements MSR functionality using an actuator that moves along
    the robot and affects ranges of links. Actions are enum-based (B, E, C, O, MF, MB).

    State representation: link states + actuator position + actuator orientation
    Action space: 4-6 actions per state (actuator commands)
    """

    def __init__(self, **kwargs):
        """
        Initialize the MSR kinematic model with actuator.

        Args:
            isCopy (bool): If True, initialize as a copy without full setup
            initial_base_position: Starting position [x, y, z]
            number_of_links: Number of links in the robot
            initial_state: List of link states. Can be:
                          - List of strings: ['E', 'BR', 'BL', 'C']
                          - List of tuples: [('E', 5, 0.1), ('BR', 0, 0.05), ('C', -3, 0.0)]
                          - None (default): all links contracted
                          Each tuple is (state_string, delta_length, delta_orientation)
            initial_actuator_link: Initial actuator position (default: 0)
            initial_actuator_orientation: Initial actuator orientation (default: right/True)
            contracted_link_length: Length when contracted
            extended_link_length: Length when extended
            bent_link_length: Length when bent
            bent_link_angle: Bending angle in radians
            link_radius: Physical radius of links
            actuator_step_size: Minimum actuator step
            bend_delta_from_link: Bend actuation offset
            actuator_actuation_length: Actuator range
            simplified_actuator: Use SimpleActuator if True
            ldyn, lstat, rmax, rmin: Physical parameters
        """
        isCopy = kwargs.get('isCopy', False)

        if isCopy:
            self.actuator = kwargs.get('actuator', None)
            self.links = kwargs.get('links', None)
            if self.links is not None:
                self.links.is_updated = False
            return

        # Initialize parameters using base class
        number_of_links = self._initialize_parameters(**kwargs)

        # Initialize links (default: all contracted)
        self.links = Links(number_of_links=number_of_links)

        # Set initial link states if provided
        initial_state = kwargs.get('initial_state', None)
        if initial_state is not None:
            self.set_link_states(initial_state)
        # Otherwise, all links default to 'C' (contracted) as initialized in Links

        # Initialize actuator (specific to this class)
        simplified_actuator = kwargs.get('simplified_actuator', False)
        if not simplified_actuator:
            self.actuator = Actuator()
        else:
            self.actuator = SimpleActuator()

        # Set initial actuator position and orientation
        initial_actuator_link = kwargs.get('initial_actuator_link', 0)
        initial_actuator_orientation = kwargs.get('initial_actuator_orientation', True)  # True = right

        self.actuator.current_link = initial_actuator_link
        self.actuator.is_oriented_right = initial_actuator_orientation

    def get_valid_actions(self, linknum=None, Actuator=None):
        """
        Get all valid actions for the current robot configuration.
        
        Args:
            linknum: Specific link number to check (default: current actuator link)
            Actuator: Specific actuator to check (default: robot's actuator)
            
        Returns:
            List of valid Actions_MSR that can be performed
        """
        AllowedActions = [Action for Action in Actions_MSR]
        if Actuator is None:
            Actuator = self.actuator
        if linknum is None:
            link = self.links[self.current_link()]
        else:
            link = self.links[linknum]
        # Boundary constraints for actuator movement
        if Actuator.current_link == 0:
            AllowedActions = [Action for Action in AllowedActions if Action != Actions_MSR.MB]
        if Actuator.current_link == MSR_Parameters.max_link_allowed:
            AllowedActions = [Action for Action in AllowedActions if Action != Actions_MSR.MF]

        if link.is_extended or link.is_bent_left or link.is_bent_right:
            AllowedActions = [Action for Action in AllowedActions if Action != Actions_MSR.E and Action != Actions_MSR.B]

        # Remove contract action if already contracted
        if not link.is_bent_left and not link.is_bent_right and not link.is_extended:
            AllowedActions = [Action for Action in AllowedActions if Action != Actions_MSR.C]


        # # Remove extend action if already extended
        # if link.is_extended:
        #     AllowedActions = [Action for Action in AllowedActions if Action != Actions_MSR.E]
            
        # # Remove bend action if already bent in the actuator's direction
        # if link.is_bent_left and Actuator.is_oriented_left or link.is_bent_right and Actuator.is_oriented_right:
        #     AllowedActions = [Action for Action in AllowedActions if Action != Actions_MSR.B]
            
        # # Remove contract action if already contracted
        # if not link.is_bent_left and not link.is_bent_right and not link.is_extended:
        #     AllowedActions = [Action for Action in AllowedActions if Action != Actions_MSR.C]
            

        return AllowedActions

    def get_configuration(self):
        """
        Get the complete robot configuration for hashing/comparison.
        
        Returns:
            Tuple of (link_states, actuator_position, actuator_orientation)
        """
        return (tuple(self.get_link_states()), self.actuator.current_link, self.actuator.is_oriented_right)

    def get_link_states_after_action(self, action):
        """
        Predict link states after applying an action (without actually applying it).
        
        Args:
            action: Action to simulate
            
        Returns:
            List of predicted link states (tuples)
        """
        current_sequence = self.get_link_states()
        new_sequence = copy.deepcopy(current_sequence)

        if action == Actions_MSR.B:
            links_for_bending = self.actuator.get_links_for_bend()
            if self.actuator.is_oriented_right:
                for link in links_for_bending:
                    # Keep existing delta values, only change state
                    state, delta_len, delta_orient = new_sequence[link]
                    new_sequence[link] = ("BR", delta_len, delta_orient)
            else:
                for link in links_for_bending:
                    state, delta_len, delta_orient = new_sequence[link]
                    new_sequence[link] = ("BL", delta_len, delta_orient)
        elif action == Actions_MSR.E:
            links_for_extend = self.actuator.get_links_for_extend()
            for link in links_for_extend:
                state, delta_len, delta_orient = new_sequence[link]
                new_sequence[link] = ("E", delta_len, delta_orient)
        elif action == Actions_MSR.C:
            links_for_contract = self.actuator.get_links_for_contract()
            for link in links_for_contract:
                state, delta_len, delta_orient = new_sequence[link]
                new_sequence[link] = ("C", delta_len, delta_orient)

        return new_sequence
    @staticmethod
    def init_from_input(input_file, isFullRobot=False):
        """
        Initialize robot from input file configuration.
        
        Args:
            input_file: Dictionary containing robot configuration
            isFullRobot: Legacy parameter (ignored)
            
        Returns:
            Initialized robot instance (MSR_Kinematic_Model or PointRobot)
        """
        if input_file["robot"]["type"] == "MSRPoint":
            return PointRobot(
                initial_base_position=input_file["robot"].get("base_position", None),
                number_of_links=input_file["robot"].get("number_of_links", None),
                contracted_link_length=input_file["robot"].get("contracted_link_length", None),
                extended_link_length=input_file["robot"].get("extended_link_length", None),
                bent_link_length=input_file["robot"].get("bent_link_length", None),
                bent_link_angle=(input_file["robot"].get("bent_link_angle_rad", None)),
                link_radius=input_file["robot"].get("LinkRadius", None),
                actuator_step_size=input_file["robot"].get("actuator_min_step_size", None),
                bend_delta_from_link=input_file["robot"].get("actuator_bend_delta", None),
                actuator_actuation_length=input_file["robot"].get("actuator_actuation_length", None),
                simplified_actuator=input_file["robot"].get("simplified_actuator", None),
                ldyn=input_file["robot"].get("l_dyn", None),
                lstat=input_file["robot"].get("l_stat", None),
                rmax=input_file["robot"].get("r_max", None),
                rmin=input_file["robot"].get("r_min", None),
                scale=input_file["robot"].get("scale", 1.0),
                initial_state=input_file["robot"].get("initial_state", None),
                initial_actuator_link=input_file["robot"].get("initial_actuator_link", 0),
                # Support both old and new parameter names for backward compatibility
                initial_actuator_orientation=input_file["robot"].get("initial_actuator_right",
                    input_file["robot"].get("initial_actuator_orientation", True))
            )
        else:
            return MSR_Kinematic_Model(
                initial_base_position=input_file["robot"].get("base_position", None),
                number_of_links=input_file["robot"].get("number_of_links", None),
                contracted_link_length=input_file["robot"].get("contracted_link_length", None),
                extended_link_length=input_file["robot"].get("extended_link_length", None),
                bent_link_length=input_file["robot"].get("bent_link_length", None),
                bent_link_angle=(input_file["robot"].get("bent_link_angle_rad", None)),
                link_radius=input_file["robot"].get("LinkRadius", None),
                actuator_step_size=input_file["robot"].get("actuator_min_step_size", None),
                bend_delta_from_link=input_file["robot"].get("actuator_bend_delta", None),
                actuator_actuation_length=input_file["robot"].get("actuator_actuation_length", None),
                simplified_actuator=input_file["robot"].get("simplified_actuator", None),
                ldyn=input_file["robot"].get("l_dyn", None),
                lstat=input_file["robot"].get("l_stat", None),
                rmax=input_file["robot"].get("r_max", None),
                rmin=input_file["robot"].get("r_min", None),
                scale=input_file["robot"].get("scale", 1.0),
                initial_state=input_file["robot"].get("initial_state", None),
                initial_actuator_link=input_file["robot"].get("initial_actuator_link", 0),
                # Support both old and new parameter names for backward compatibility
                initial_actuator_orientation=input_file["robot"].get("initial_actuator_right",
                    input_file["robot"].get("initial_actuator_orientation", True))
            )
    def current_link(self):
        """Get the current link number where the actuator is positioned."""
        return self.actuator.current_link 

    def apply_actions(self, actions):
        """
        Apply a sequence of actions to the robot.
        
        Args:
            actions: List of actions to apply in order
        """
        self.__init__(self.number_of_links)
        for action in actions:
            self.do_action(action)

    def do_action(self, action):
        """
        Perform a single action on the robot.
        
        Args:
            action: Action to perform
            
        Returns:
            Boolean indicating success
        """
        return self.actuator.do_action(action=action, robot=self)

    def convert_to_point(self):
        """
        Convert the current robot to a point representation.

        Returns:
            PointRobot instance with same configuration
        """
        point_robot = PointRobot(isCopy=True, links=copy.deepcopy(self.links), actuator=copy.deepcopy(self.actuator))
        return point_robot

    def convert_to_full_robot(self):
        """
        Convert to full robot (deprecated - returns self for compatibility).

        Returns:
            Self (kinematic model is the standard representation)
        """
        return self.copy()

    def copy(self, Type=None):
        """
        Create a deep copy of the robot.
        
        Args:
            Type: Robot class to copy to (default: same type)
            
        Returns:
            Deep copy of the robot
        """
        if Type is None:
            Type = type(self)
        robot_copy = Type(isCopy=True)
        robot_copy.links = copy.deepcopy(self.links)
        robot_copy.actuator = copy.deepcopy(self.actuator)
        robot_copy.links.is_updated = False
        return robot_copy

    def visualize_frustas(self, ax, color='blue', alpha=0.5):
        """
        Visualize robot frustas on given axes.
        
        Args:
            ax: Matplotlib axes object
            color: Color for visualization
            alpha: Transparency level
        """
        self.forward_kinematics()
        frustas = self.links.get_all_frustas()
        for i, frusta in enumerate(frustas):
            if frusta is not None:
                vertices = frusta.get_vertices()
                if vertices is not None and len(vertices) >= 3:
                    xy_coords = vertices[:, :2]
                    polygon = Polygon(xy_coords, closed=True, color=color, alpha=alpha, edgecolor='black')
                    ax.add_patch(polygon)

    def get_actuator_position(self):
        """
        Get the current position of the actuator.
        
        Returns:
            Position array of actuator
        """
        allpositions = self.get_link_position_rotation()[2]
        actuator_position = allpositions[self.current_link(), :]
        return actuator_position

    def update(self):
        """Update robot state if needed."""
        if self.links.is_updated:
            return
        self.forward_kinematics()

    def __hash__(self):
        """Generate hash for robot state."""
        return hash((self.links.__hash__(), self.actuator.current_link, self.actuator.is_oriented_right))

    def __eq__(self, other):
        """Check equality with another robot."""
        if not isinstance(other, MSR_Kinematic_Model):
            return False
        return (self.links == other.links and
                self.actuator.current_link == other.actuator.current_link and
                self.actuator.is_oriented_right == other.actuator.is_oriented_right)


class PointRobot(MSR_Kinematic_Model):
    """
    Point robot representation for efficient path planning.
    
    This class represents the robot as a point for simplified collision detection
    and path planning. It inherits all kinematic functionality from MSR_Kinematic_Model
    but treats the robot as a point during collision checking.
    """

    def convert(self, other: 'MSR_Kinematic_Model'):
        """
        Convert from another robot configuration.
        
        Args:
            other: Source robot to copy configuration from
        """
        self.links = copy.deepcopy(other.links)
        self.actuator = copy.deepcopy(other.actuator)



class Frusta:
    """
    Geometric representation of a robot link as a frustum.
    
    This class handles the 3D geometric representation of individual robot links,
    including vertex calculation for visualization and collision detection.
    """

    def __init__(self, position=np.array([0, 0, 0]), orientation=np.array([1, 0, 0]), 
                 l_dyn=10, l_stat=20, r_max=10, r_min=8, theta=np.deg2rad(0)):
        """
        Initialize frustum geometry.
        
        Args:
            position: 3D position of frustum base
            orientation: Orientation vector
            l_dyn: Dynamic length component
            l_stat: Static length component
            r_max: Maximum radius
            r_min: Minimum radius
            theta: Rotation angle
        """
        self.position = position
        self.orientation = orientation / np.linalg.norm(orientation)
        self.l_dyn = l_dyn
        self.theta = theta
        self.rmax = r_max
        self.rmin = r_min
        self.state = 'contracted'  # or 'extended'

    def set_position(self, position):
        """Set frustum position."""
        self.position = np.array(position)

    def get_position(self):
        """Get frustum position."""
        return self.position

    def set_orientation(self, orientation):
        """Set frustum orientation (normalized)."""
        self.orientation = np.array(orientation) / np.linalg.norm(orientation)

    def get_orientation(self):
        """Get frustum orientation."""
        return self.orientation

    def get_vertices(self, isContracted=True):
        """
        Calculate frustum vertices for visualization/collision detection.

        Args:
            isContracted: Whether frustum is in contracted state

        Returns:
            Array of vertex positions
        """
        # Note: Scaling is already applied in MSR_Parameters.initialize()
        # so we use the parameters as-is
        lstat_scaled = MSR_Parameters.lstat
        ldyn_scaled = MSR_Parameters.ldyn
        rmax_scaled = MSR_Parameters.rmax
        rmin_scaled = MSR_Parameters.rmin

        if self.state != 'extended':
            vertices = np.array([
                np.array([lstat_scaled, -rmax_scaled, 0]),
                np.array([lstat_scaled, rmax_scaled, 0]),
                np.array([0, rmin_scaled, 0]),
                np.array([0, -rmin_scaled, 0])
            ])
        else:
            vertices = np.array([
                np.array([lstat_scaled + ldyn_scaled, -rmin_scaled, 0]),
                np.array([lstat_scaled + ldyn_scaled, rmin_scaled, 0]),
                np.array([lstat_scaled, rmax_scaled, 0]),
                np.array([0, rmin_scaled, 0]),
                np.array([0, -rmin_scaled, 0]),
                np.array([lstat_scaled, -rmax_scaled, 0])
            ])

        # Create rotation matrix to align with orientation
        angle = np.arctan2(self.orientation[1], self.orientation[0])
        rotation_matrix = np.matrix([
            [np.cos(angle), -np.sin(angle), 0],
            [np.sin(angle), np.cos(angle), 0],
            [0, 0, 1]
        ])

        # Rotate vertices and add position
        for i in range(len(vertices)):
            vertices[i] = np.array([np.matmul(rotation_matrix, np.transpose(vertices[i])) + self.position]).flatten()

        return vertices

    # Getter and setter methods for frustum properties
    def set_l_dyn(self, l_dyn):
        self.l_dyn = l_dyn

    def get_l_dyn(self):
        return self.l_dyn

    def set_l_stat(self, l_stat):
        self.l_stat = l_stat

    def get_l_stat(self):
        return self.l_stat

    def set_rmax(self, r_max):
        self.rmax = r_max

    def get_rmax(self):
        return self.rmax

    def set_rmin(self, r_min):
        self.rmin = r_min

    def get_rmin(self):
        return self.rmin

    def set_theta(self, theta):
        self.theta = theta

    def get_theta(self):
        return self.theta


class Actions_MSR(Enum.Enum):
    """
    Enumeration of all possible MSR robot actions.
    
    Actions:
        B: Bend current link in actuator's orientation direction
        E: Extend current link
        C: Contract current link
        O: Orient (flip actuator orientation)
        MF: Move actuator forward to next link
        MB: Move actuator backward to previous link
    """
    B = 1   # Bend
    E = 2   # Extend
    C = 3   # Contract
    O = 4   # Orient
    MF = 5  # Move Forward
    MB = 6  # Move Backward

    @staticmethod
    def do_action(action, robot: 'MSR_Kinematic_Model'):
        """
        Perform a single action on the robot.
        
        Args:
            action: Action to perform
            robot: Robot to perform action on
        """
        robot.actuator.do_action(action=action, robot=robot)

    @staticmethod
    def bend(robot: 'MSR_Kinematic_Model'):
        """
        Bend the current link in the direction of actuator orientation.
        
        Args:
            robot: Robot to perform action on
        """
        if robot.actuator.is_oriented_right:
            robot.links[robot.current_link()].set_state('is_bent_right', True)
            robot.links[robot.current_link()].set_state('is_bent_left', False)
            robot.links[robot.current_link()].set_state('is_extended', False)
        else:
            robot.links[robot.current_link()].set_state('is_bent_right', False)
            robot.links[robot.current_link()].set_state('is_bent_left', True)
            robot.links[robot.current_link()].set_state('is_extended', False)

    @staticmethod
    def extend(robot: 'MSR_Kinematic_Model'):
        """
        Extend the current link of the robot.
        
        Args:
            robot: Robot to perform action on
        """
        robot.links[robot.current_link()].set_state('is_extended', True)
        robot.links[robot.current_link()].set_state('is_bent_right', False)
        robot.links[robot.current_link()].set_state('is_bent_left', False)

    @staticmethod
    def contract(robot: 'MSR_Kinematic_Model'):
        """
        Contract the current link of the robot.
        
        Args:
            robot: Robot to perform action on
        """
        robot.links[robot.current_link()].set_state('is_extended', False)
        robot.links[robot.current_link()].set_state('is_bent_right', False)
        robot.links[robot.current_link()].set_state('is_bent_left', False)

    @staticmethod
    def orient(robot: 'MSR_Kinematic_Model'):
        """
        Change the orientation of the actuator.
        
        Args:
            robot: Robot to perform action on
        """
        if robot.actuator.is_oriented_right:
            robot.actuator.set_actuator_orientation_left()
        else:
            robot.actuator.set_actuator_orientation_right()

    @staticmethod
    def move_forward(robot: 'MSR_Kinematic_Model'):
        """
        Move the actuator forward to the next link.
        
        Args:
            robot: Robot to perform action on
        """
        robot.actuator.set_actuator_position(robot.current_link() + 1)

    @staticmethod
    def move_backward(robot: 'MSR_Kinematic_Model'):
        """
        Move the actuator backward to the previous link.
        
        Args:
            robot: Robot to perform action on
        """
        robot.actuator.set_actuator_position(robot.current_link() - 1)


# The different possible states the joints can be in
class LinkState():
    """
    Represents the state of a single link in the robot.
    
    Each link can be in one of four states:
    - Extended (E): Link is at maximum length
    - Bent Right (BR): Link is bent to the right
    - Bent Left (BL): Link is bent to the left  
    - Contracted (C): Link is at minimum length
    
    Additionally, each link can have continuous delta values:
    - delta_length: Continuous length adjustment (added to base length)
    - delta_orientation: Continuous orientation adjustment in radians (added to base angle)
    """

    def __init__(self, is_extended=False, is_bent_right=False, is_bent_left=False, link_id=None, 
                 delta_length=0, delta_orientation=0.0):
        """
        Initialize link state.
        
        Args:
            is_extended: Whether link is extended
            is_bent_right: Whether link is bent right
            is_bent_left: Whether link is bent left
            link_id: Unique identifier for this link
            delta_length: Continuous length adjustment (default: 0)
            delta_orientation: Continuous orientation adjustment in radians (default: 0.0)
        """
        self.is_extended = is_extended
        self.is_bent_right = is_bent_right
        self.is_bent_left = is_bent_left
        self.link_id = link_id
        self.delta_length = delta_length
        self.delta_orientation = delta_orientation
        self.frusta = Frusta(l_dyn=MSR_Parameters.ldyn, l_stat=MSR_Parameters.lstat, 
                            r_max=MSR_Parameters.rmax, r_min=MSR_Parameters.rmin)

    def set_frusta(self, position, orientation, state=None):
        """
        Set the geometric properties of the link's frustum.
        
        Args:
            position: 3D position of the frustum
            orientation: Orientation vector
            state: Override state ('extended' or 'contracted')
        """
        self.frusta.set_position(position)
        self.frusta.set_orientation(orientation)
        if state is None:
            if self.is_extended or self.is_bent_left or self.is_bent_right:
                self.frusta.state = 'extended'
            else:
                self.frusta.state = 'contracted'
        else:
            self.frusta.state = state

    def get_centroid(self):
        """
        Calculate the centroid of the link's frustum.
        
        Returns:
            Centroid position as numpy array
        """
        vertices = self.frusta.get_vertices()
        if vertices is not None and len(vertices) >= 3:
            centroid = np.mean(vertices, axis=0)
            return centroid
        return None

    def get_orientation(self):
        """Get the orientation of the link's frustum."""
        return self.frusta.get_orientation()

    def get_vertices(self):
        """Get the vertices of the link's frustum."""
        return self.frusta.get_vertices()

    def get_state(self):
        """
        Get the current discrete state as a string.
        
        Returns:
            String representation of state ("E", "BR", "BL", "C")
        """
        if self.is_extended:
            return "E"
        elif self.is_bent_right:
            return "BR"
        elif self.is_bent_left:
            return "BL"
        else:
            return "C"
    
    def get_full_state(self):
        """
        Get the complete state including delta values as a tuple.
        
        Returns:
            Tuple of (state_string, delta_length, delta_orientation)
            Example: ("E", 5, 0.1) means extended link with +5 length and +0.1 rad orientation
        """
        return (self.get_state(), self.delta_length, self.delta_orientation)
    
    def set_full_state(self, state_tuple):
        """
        Set the complete state from a tuple including delta values.
        
        Args:
            state_tuple: Tuple or list of (state_string, delta_length, delta_orientation)
                        or just state_string for discrete state only
        """
        if isinstance(state_tuple, (tuple, list)):
            state_str = state_tuple[0]
            self.delta_length = state_tuple[1] if len(state_tuple) > 1 else 0
            self.delta_orientation = state_tuple[2] if len(state_tuple) > 2 else 0.0
        else:
            state_str = state_tuple
            self.delta_length = 0
            self.delta_orientation = 0.0
        
        # Set the discrete state
        if state_str == "E":
            self.extend()
        elif state_str == "BR":
            self.bend_right()
        elif state_str == "BL":
            self.bend_left()
        elif state_str == "C":
            self.contract()
        else:
            raise ValueError(f"Invalid link state: {state_str}")
    def bend_right(self):
        '''Bend the link to the right.'''
        self.is_bent_right = True
        self.is_bent_left = False
        self.is_extended = False
    def bend_left(self):
        '''Bend the link to the Left.'''
        self.is_bent_right = False
        self.is_bent_left = True
        self.is_extended = False
    def contract(self):
        '''Contract Link.'''
        self.is_bent_right = False
        self.is_bent_left = False
        self.is_extended = False       
    def extend(self):
        '''Extend Link.'''
        self.is_bent_right = False
        self.is_bent_left = False
        self.is_extended = True       
    def set_state(self, state_name: str, new_state: bool):
        '''Set the state of the link to a new value.'''
        if hasattr(self, state_name):
            old_state = getattr(self, state_name)
            if old_state != new_state:
                setattr(self, state_name, new_state)
                return True
        return False

    def get_radius(self):
        vertices = self.get_vertices()
        centroid = self.get_centroid()
        if vertices is not None and centroid is not None:
            distances = np.linalg.norm(vertices - centroid, axis=1)
            return np.max(distances)
        return None
    def get_position_orientation_rotation(self):
        '''Return the position and orientation of the link.'''
        # Create 3D rotation matrix from orientation vector (x-axis direction)
        x_axis = np.array(self.frusta.orientation)
        x_axis = x_axis / np.linalg.norm(x_axis)
        # Assume rotation in the xy-plane, so z-axis is [0,0,1]
        z_axis = np.array([0, 0, 1])
        y_axis = np.cross(z_axis, x_axis)
        y_axis = y_axis / np.linalg.norm(y_axis)
        z_axis = np.cross(x_axis, y_axis)
        rotation_matrix = np.stack([x_axis, y_axis, z_axis], axis=1)
        return self.frusta.get_position(), self.frusta.get_orientation(), rotation_matrix
    def __hash__(self):
        '''Generate a hash based on the states of the link, including its ID.'''
        return hash((self.link_id))
    
    def __eq__(self, other):
        '''Check equality based on the states of the link, including its ID.'''
        if  isinstance(other, LinkState):
            return True
        return (self.is_extended == other.is_extended and
                self.is_bent_right == other.is_bent_right and
                self.is_bent_left == other.is_bent_left and
                self.link_id == other.link_id)
class Links(dict):
    '''Class representing a collection of link states with hashing capability.'''

    def __init__(self, number_of_links=0):
        for i in range(number_of_links):
            self[i] = LinkState(link_id=i)
        self.set_update_false()
    def set_configuration(self, link_states):
        """
        Set configuration from link states.
        
        Args:
            link_states: List of states. Each element can be:
                        - String: "E", "BR", "BL", "C" (deltas set to 0)
                        - Tuple: (state_string, delta_length, delta_orientation)
        """
        # Validate that we have enough links
        num_links = len(self)
        num_states = len(link_states)
        if num_states != num_links:
            raise ValueError(
                f"Number of states ({num_states}) does not match number of links ({num_links}). "
                f"Robot was initialized with {num_links} links but received {num_states} states."
            )
        
        for i, state in enumerate(link_states):
            if i not in self:
                raise KeyError(
                    f"Link index {i} not found in robot. "
                    f"Robot has {num_links} links (indices 0-{num_links-1}), "
                    f"but trying to set state for link {i}."
                )
            
            if isinstance(state, (tuple, list)):
                # Full state with deltas (tuple from Python, list from JSON)
                self[i].set_full_state(state)
            elif isinstance(state, str):
                # Discrete state only
                if state == "E":
                    self[i].extend()
                elif state == "BR":
                    self[i].bend_right()
                elif state == "BL":
                    self[i].bend_left()
                elif state == "C":
                    self[i].contract()
                else:
                    raise ValueError(f"Invalid link state: {state}")
                # Reset deltas when setting discrete state only
                self[i].delta_length = 0
                self[i].delta_orientation = 0.0
            else:
                raise ValueError(f"Invalid link state format: {state}")
        self.set_update_false()
    
    def get_configuration(self, link=None):
        """
        Get configuration up to specified link.
        
        Always returns tuples of (state_string, delta_length, delta_orientation)
        matching the C++ implementation.
        
        Args:
            link: Link index to get configuration up to (default: all links)
        
        Returns:
            List of tuples (state_string, delta_length, delta_orientation)
        """
        if link is None:
            link = MSR_Parameters.number_of_links - 1
        if isinstance(link, LinkState):
            link = link.link_id
        
        sequence = []
        for l in range(link + 1):
            sequence.append(self[l].get_full_state())
        return sequence
    def forward_kinematics(self, link_number):
        if link_number is None:
            link_number = MSR_Parameters.number_of_links - 1
        if self.is_updated:
            # Return the cached position, rotation matrix, and all link positions up to LinkNumber
            all_positions = self.all_link_positions
            position = all_positions[link_number+1]
            # Use the cached transform/angle instead of recomputing from positions
            # This ensures consistency with the full FK computation
            if link_number == len(self) - 1:
                # For the last link, use the cached full transform
                transform = self.cached_transform
            else:
                # For intermediate links, we need to recompute the transform
                # This branch is rarely used, so we'll do a partial FK
                current_angle = self.cached_angles[link_number]
                transform = np.eye(4)
                transform[0, 3] = position[0]
                transform[1, 3] = position[1]
                transform[2, 3] = position[2]
                transform[0, 0] = np.cos(current_angle)
                transform[0, 1] = -np.sin(current_angle)
                transform[1, 0] = np.sin(current_angle)
                transform[1, 1] = np.cos(current_angle)
                transform[2, 2] = 1
                transform[3, 3] = 1
            return position, transform, all_positions[:link_number+2]
        start_link = 0
        current_position  = copy.deepcopy(np.array(MSR_Parameters.initial_base_position).flatten())
        current_angle = 0
        all_link_positions = [copy.deepcopy(current_position)]
        all_link_angles = [0.0]  # Cache angles for each link
        
        prev_position = copy.deepcopy(current_position)
        prev_angle = copy.deepcopy(current_angle)

        # Note: Scaling is already applied in MSR_Parameters.initialize()
        # so we use the parameters as-is
        lstat_scaled = MSR_Parameters.lstat
        ldyn_scaled = MSR_Parameters.ldyn

        for link in self.get_links_in_index_range(start=start_link, end=link_number):

            # Calculate base length and angle change for this link
            if link.is_extended:
                link_length = ldyn_scaled + lstat_scaled
                angle_change = 0
                state = "extended"
            elif link.is_bent_left:
                link_length = lstat_scaled
                angle_change = MSR_Parameters.bent_link_angle
                state = "extended"
            elif link.is_bent_right:
                link_length = lstat_scaled
                angle_change = -MSR_Parameters.bent_link_angle
                state = "extended"
            else:
                link_length = lstat_scaled - ldyn_scaled
                angle_change = 0
                state = "contracted"
            
            # Add delta values to base length and angle
            link_length += link.delta_length
            angle_change += link.delta_orientation
            
            # Update position using total length
            current_position[0] = current_position[0] + link_length * np.cos(current_angle)
            current_position[1] = current_position[1] + link_length * np.sin(current_angle)
            
            # Update angle with total change
            current_angle = current_angle + angle_change
            
            link.set_frusta(position=prev_position, orientation=[np.cos(prev_angle), np.sin(prev_angle), 0], state=state)
            prev_position = copy.deepcopy(current_position)
            prev_angle = copy.deepcopy(current_angle)

            all_link_positions.append(copy.deepcopy(current_position))
            all_link_angles.append(copy.deepcopy(current_angle))
            
        transform = np.eye(4)
        transform[0, 3] = current_position[0]
        transform[1, 3] = current_position[1]
        transform[2, 3] = current_position[2]
        transform[0, 0] = np.cos(current_angle)
        transform[0, 1] = -np.sin(current_angle)
        transform[1, 0] = np.sin(current_angle)
        transform[1, 1] = np.cos(current_angle)
        transform[2, 2] = 1
        transform[3, 3] = 1
        
        # Cache results for subsequent calls
        self.all_link_positions = np.array(all_link_positions)
        self.cached_angles = all_link_angles
        self.cached_transform = transform.copy()
        self.is_updated = True
        return current_position, transform, self.all_link_positions
    def set_update_false(self):
        self.is_updated = False
        self.all_link_positions = None
        self.cached_angles = None
        self.cached_transform = None
    def get_links_in_index_range(self, start, end):
        '''Get a sublist of links from the current list.'''
        if end >= len(self):
            end = len(self)
        # Return a list of LinkState objects from start (inclusive) to end (exclusive)
        return [self[i] for i in range(start, end+1)]
    
    def get_links_up_to_index(self,index):
        return self.get_links_in_index_range( 0, index)
    def get_all_frustas(self):
        if not self.is_updated:
            self.forward_kinematics(MSR_Parameters.number_of_links-1)
        return [self[i].frusta for i in range(len(self))]
    
    def __eq__(self, other):
        '''Check equality based on the states of all links, considering the index of each link.'''
        if not isinstance(other, Links):
            return False
        return all(
            self_link.is_extended == other_link.is_extended and
            self_link.is_bent_right == other_link.is_bent_right and
            self_link.is_bent_left == other_link.is_bent_left and
            self_link.delta_length == other_link.delta_length and
            abs(self_link.delta_orientation - other_link.delta_orientation) < 1e-9
            for self_link, other_link in zip(self, other)
        )
    
    def __hash__(self):
        '''Generate a hash based on the states of all links, including their indices and delta values.'''
        return hash(tuple(
            (index, link.is_extended, link.is_bent_right, link.is_bent_left, 
             link.delta_length, round(link.delta_orientation, 6))
            for index, link in enumerate(self)
        ))
    def __iter__(self):
        '''Iterate over the links in the collection.'''
        for key in self.keys():
            yield self[key]




class SimpleActuator :
    def __init__(self, initial_link=0):


        self.current_link = initial_link
        self.is_oriented_right = True
        self.is_oriented_left = False
    def get_links_for_bend(self,actuator_delta=0,actuation_range=0):
        return [self.current_link]
    def get_links_for_extend(self,actuator_delta=0,actuation_range=0):
        return [self.current_link]   
    def get_links_for_contract(self,actuator_delta=0,actuation_range=0):
        return self.get_links_for_extend(actuator_delta,actuation_range)
    def do_action(self, action,robot=None):
        if action == Actions_MSR.MF:
            if self.current_link + 1 <= MSR_Parameters.max_link_allowed:
                self.current_link += 1
                return True
            return False
        elif action == Actions_MSR.MB:
            if self.current_link - 1 >= 0:
                self.current_link -= 1
                
                return True
            return False
        elif action == Actions_MSR.B:
            links_to_bend = self.get_links_for_bend()
            for link in links_to_bend:
                if self.is_oriented_right:
                    robot.links[link].bend_right()
                else:
                    robot.links[link].bend_left()
            robot.links.is_updated = False
            if hasattr(robot.links, "all_link_positions"):
                robot.links.all_link_positions = None
            return True
        elif action == Actions_MSR.E:
            links_to_extend = self.get_links_for_extend()

            for link in links_to_extend:
                robot.links[link].extend()
            robot.links.is_updated = False
            return True
        elif action == Actions_MSR.C:
            links_to_extend = self.get_links_for_extend()

            for link in links_to_extend:
                robot.links.is_updated = False
                robot.links[link].contract()
            return True
        elif action == Actions_MSR.O:
            self.is_oriented_left = not self.is_oriented_left
            self.is_oriented_right = not self.is_oriented_right
            return True
        

    def set_actuator_orientation_right(self):
        '''Set the orientation of the actuator to the right.'''
        self.is_oriented_right = True
        self.is_oriented_left = False

    def get_links_in_range(self, *args, **kwargs):
        return [self.current_link]
    def set_actuator_orientation_left(self):
        '''Set the orientation of the actuator to the left.'''
        self.is_oriented_right = False
        self.is_oriented_left = True
        
class Actuator(SimpleActuator):
    def __init__(self, initial_link=0,
                 actuator_step_size=1,
                 bend_delta_from_link=0,
                 actuation_range=1):
        super().__init__(initial_link)
        self.actuator_step_size = actuator_step_size
        self.bend_delta_from_link = bend_delta_from_link
        self.actuation_range = actuation_range
    def do_action(self, action,robot=None):
        if action == Actions_MSR.E:
            links_to_extend = self.get_links_for_extend(actuator_delta=0,actuation_range=MSR_Parameters.actuation_range)
            for link in links_to_extend:
                if robot.links[link].is_extended or robot.links[link].is_bent_left or robot.links[link].is_bent_right:
                    return False
            return super().do_action(action,robot)
        elif action == Actions_MSR.B:
            links_to_bend = self.get_links_for_bend(actuator_delta=MSR_Parameters.bend_delta_from_link,actuation_range=MSR_Parameters.actuation_range)
            for link in links_to_bend:
                if robot.links[link].is_extended or robot.links[link].is_bent_left or robot.links[link].is_bent_right:
                    return False
            return super().do_action(action,robot)
        else:
            return super().do_action(action,robot)
    def get_links_for_bend(self,actuator_delta = MSR_Parameters.bend_delta_from_link,actuation_range = MSR_Parameters.contracted_link_length):
        number_of_links_to_actuate = int(actuation_range / MSR_Parameters.contracted_link_length)
        middle_link = int(self.current_link + actuator_delta/MSR_Parameters.contracted_link_length) 
        start_link = max(0, middle_link - number_of_links_to_actuate // 2)
        end_link = min(MSR_Parameters.number_of_links - 1, middle_link + number_of_links_to_actuate // 2)

        return list(range(start_link, end_link + 1))
    
    def get_links_for_extend(self, actuator_delta=0, actuation_range=MSR_Parameters.actuation_range):
        """
        Calculate links affected by extend action.
        
        Args:
            actuator_delta: Offset from current position
            actuation_range: Range of actuation
            
        Returns:
            List of link indices
        """
        number_of_links_to_actuate = int(actuation_range / MSR_Parameters.contracted_link_length)
        middle_link = int(self.current_link + actuator_delta / MSR_Parameters.contracted_link_length)
        start_link = max(0, middle_link - number_of_links_to_actuate // 2)
        end_link = min(MSR_Parameters.number_of_links - 1, middle_link + number_of_links_to_actuate // 2)

        return list(range(start_link, end_link + 1))


# Legacy aliases for backward compatibility
MSR_Order0_lite = MSR_Kinematic_Model
MSR_Point = PointRobot  
MSR_Order0 = MSR_Kinematic_Model




