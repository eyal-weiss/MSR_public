from ..Environment.Environment import Environment as Env
from ..Algorithms.BuildingBlocks import (
    BuildingBlocks,
    BuildingBlocks_MSR
)
from ..Algorithms.AStarPlanner import AstarAgent, MHAstarAgent
from ..Algorithms.RRTPlanner import RRTAgent
from ..Algorithms.Robots import MSR_Kinematic_Model, PointRobot, MSR_Parameters, Actions_MSR
from ..Algorithms.collision_detection import MSR_Collision_Detection, MSR_Point_Collision_Detection
from ..InputFileHandler import load_json_with_defaults
from ..visualize import Visualizer
import numpy as np
import os
import enum
import pickle
from datetime import datetime
import time as time
import tracemalloc
try:
    import psutil
    HAS_PSUTIL = True
except ImportError:
    HAS_PSUTIL = False
from ..msr_logger import msr_logger as logging

class ActuatorPose(dict):
    '''Class representing the pose of an actuator.'''
    def __init__(self, s=0, theta=0):
        self["s"] = s  # Position in mm
        self["theta"] = theta  # Angle in radians\
    def set_s(self, s):
        self["s"] = s
    def set_theta(self, theta):
        self["theta"] = theta
    def get_s(self):
        return self["s"]
    def get_theta(self):
        return self["theta"]
class InflationMode(enum.Enum):
    RETRACT = 0
    EXTEND = 1
    BEND = 2
    STOP = 3
    EXTEND_FROM_BOT = 4
    UNCONFIGURED = 5
class Command(dict):
    '''Class representing a command for the robot.'''
    def __init__(self, actuator_pose_goal=None, inflation_mode=InflationMode.STOP):
        if actuator_pose_goal is None:
            actuator_pose_goal = ActuatorPose()
        self["actuator_pose_goal"] = actuator_pose_goal  # ActuatorPose object
        self["inflation_mode"] = inflation_mode  # InflationMode enum
    def set_actuator_pose_goal(self, actuator_pose_goal):
        self["actuator_pose_goal"] = actuator_pose_goal
    def set_inflation_mode(self, inflation_mode):
        self["inflation_mode"] = inflation_mode
    def get_actuator_pose_goal(self):
        return self["actuator_pose_goal"]
    def get_inflation_mode(self):
        return self["inflation_mode"]
class SolverParameters(object):
    '''Class representing the parameters of the Multi-Stable Robot (MSR).'''
    clearance = 1.0
    @staticmethod
    def initialize(clearance = 1.0):
        SolverParameters.clearance = clearance


# Solver class to initialize the environment, robot, planner, and visualizer
class Basic_Motion_Planner:
    def __init__(self, input_file,filename=None, initialize_robot=True,output_file_dir=None):
        if filename is not None:
            self.output_file_name = filename
        else:
            self.output_file_name = "Result_" + datetime.now().strftime("%Y%m%d_%H%M%S")
        if output_file_dir is not None:
            self.file_path = output_file_dir
        else:
            self.file_path = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'results')
        self.input_file = input_file
        if initialize_robot:
            if input_file["robot"]["type"] == "MSR_Kinematic_Model":
                self.robot = MSR_Kinematic_Model.init_from_input(input_file = input_file)
                BuildingBlocksClass = BuildingBlocks_MSR
            elif input_file["robot"]["type"] == "MSR_Dynamic_Model":
                # For now, use kinematic model as placeholder until ROS dynamic model is available
                self.robot = MSR_Kinematic_Model.init_from_input(input_file = input_file)
                BuildingBlocksClass = BuildingBlocks_MSR
            elif input_file["robot"]["type"] == "MSR_Partial_Abstraction":
                # Partial abstraction uses kinematic model with abstracted collision detection
                self.robot = MSR_Kinematic_Model.init_from_input(input_file = input_file)
                BuildingBlocksClass = BuildingBlocks_MSR
            elif input_file["robot"]["type"] == "MSRPoint":
                self.robot = PointRobot.init_from_input(input_file = input_file)
                BuildingBlocksClass = BuildingBlocks_MSR  # PointRobot uses MSR building blocks
            elif input_file["robot"]["type"] == "Roadmap":
                # Roadmap planning: C++ handles roadmap construction and planning
                # Create a minimal MSR robot for visualization purposes
                # The robot will be at the start pose specified in base_position/base_orientation
                self.robot = MSR_Kinematic_Model.init_from_input(input_file = input_file)
                BuildingBlocksClass = BuildingBlocks_MSR
            elif input_file["robot"]["type"] == "MSR_Actuator_Only":
                # MSR_Actuator_Only: C++ only implementation
                # Create a kinematic model for visualization purposes
                # The robot inherits from MSR_Kinematic_Model so it uses the same structure
                self.robot = MSR_Kinematic_Model.init_from_input(input_file = input_file)
                # Mark this robot as actuator-only for visualization purposes
                self.robot._is_actuator_only = True
                BuildingBlocksClass = BuildingBlocks_MSR
            else:
                raise ValueError(f"Unknown robot type: {input_file['robot']['type']}")
        else:
            self.robot = None
            BuildingBlocksClass = BuildingBlocks  # Default to legacy BuildingBlocks

        self.building_blocks = BuildingBlocksClass(input_file)

        self.collision_detector = None
        self.clearance = input_file["environment"]["clearance"]
        self.actions = []
        self.states = []  # Store states as tuples: (link_states, actuator_link, actuator_oriented_right)
        self.solution_time = 0
        self.preproccesing_time=0
        self.solution_cost = np.inf
        self.number_of_expanded_nodes = 0
        self.memory_usage_mb = 0.0
        self.compilation_time = 0.0
        self.validation_test = None  # Can be True, False, or None (NaN)
        
        # Initialize the planner based on the input configuration
        w = input_file["run_parameters"]["Astar_weight"]
        max_nodes = input_file["run_parameters"].get("max_nodes", 10000000)
        if input_file["run_parameters"]["planner"] == "MHAstar":
            self.planner = MHAstarAgent(
                w=w,
                max_nodes=max_nodes,
                pop_From_open_list_function=self.building_blocks.pop_item_from_openlist,
                heuristic_functions=self.building_blocks.get_MHAstar_heuristics(),
                goal_test_function=self.building_blocks.is_goal,
                successors_function=self.building_blocks.successors,
                edge_evaluation_function=self.building_blocks.edge_evaluation
            )
        elif input_file["run_parameters"]["planner"] == "RRT":
            rrt_params = input_file["run_parameters"].get("rrt_parameters", {})
            self.planner = RRTAgent(
                max_iterations=rrt_params.get("max_iterations", 100000),
                extend_steps=rrt_params.get("extend_steps", 10),
                goal_bias=rrt_params.get("goal_bias", 0.15),
                goal_test_function=self.building_blocks.is_goal,
                successors_function=self.building_blocks.successors,
                edge_evaluation_function=self.building_blocks.edge_evaluation,
                goal_position=input_file["goal"]["position"],
                goal_orientation=input_file["goal"]["orientation"],
                workspace_bounds=input_file["environment"]["borders"],
                random_action_prob=rrt_params.get("random_action_prob", 0.2),
                seed=rrt_params.get("seed", None)
            )
        else:
            self.planner = AstarAgent(
                w=w,
                max_nodes=max_nodes,
                pop_From_open_list_function=self.building_blocks.pop_item_from_openlist,
                heuristic_function=self.building_blocks.heuristic,
                goal_test_function=self.building_blocks.is_goal,
                successors_function=self.building_blocks.successors,
                edge_evaluation_function=self.building_blocks.edge_evaluation
            )
        
    def update_goal_position_orientation(self, goal_position, goal_orientation):
        # Update the goal position and orientation in the building blocks
        self.building_blocks.goal_position = np.array(goal_position)
        self.building_blocks.goal_orientation = np.array(goal_orientation)
        if hasattr(self, 'environment') and self.environment is not None:
            self.environment.goal_position = np.array(goal_position)
            self.environment.goal_orientation = np.array(goal_orientation)
        if hasattr(self, 'visualizer') and self.visualizer is not None:
            self.visualizer.env.goal_position = np.array(goal_position)
            self.visualizer.env.goal_orientation = np.array(goal_orientation)
            self.visualizer.goal_position = np.array(goal_position)
            self.visualizer.goal_orientation = np.array(goal_orientation)
        return

    def update_initial_position_orientation(self, initial_position, initial_orientation):
        # Update the initial position and orientation in the building blocks
        self.building_blocks.initial_position = np.array(initial_position)
        self.building_blocks.initial_orientation = np.array(initial_orientation)
        MSR_Parameters.initial_base_position = np.array(initial_position)
        MSR_Parameters.initial_base_orientation = np.array(initial_orientation)
        return
    def reset_planner(self):

        # Get planner configuration from input file
        w = self.input_file["run_parameters"]["Astar_weight"]
        max_nodes = self.input_file["run_parameters"].get("max_nodes", 10000000)
        
        # Initialize the correct planner based on configuration
        if self.input_file["run_parameters"]["planner"] == "Astar":
            self.planner = AstarAgent(
                w=w,
                max_nodes=max_nodes,
                pop_From_open_list_function=self.building_blocks.pop_item_from_openlist,
                heuristic_function=self.building_blocks.heuristic,
                goal_test_function=self.building_blocks.is_goal,
                successors_function=self.building_blocks.successors,
                edge_evaluation_function=self.building_blocks.edge_evaluation
            )
        elif self.input_file["run_parameters"]["planner"] == "MHAstar":
            self.planner = MHAstarAgent(
                w=w,
                max_nodes=max_nodes,
                pop_From_open_list_function=self.building_blocks.pop_item_from_openlist,
                heuristic_functions=self.building_blocks.get_MHAstar_heuristics(),
                goal_test_function=self.building_blocks.is_goal,
                successors_function=self.building_blocks.successors,
                edge_evaluation_function=self.building_blocks.edge_evaluation
            )
        elif self.input_file["run_parameters"]["planner"] == "RRT":
            rrt_params = self.input_file["run_parameters"].get("rrt_parameters", {})
            self.planner = RRTAgent(
                max_iterations=rrt_params.get("max_iterations", 100000),
                extend_steps=rrt_params.get("extend_steps", 10),
                goal_bias=rrt_params.get("goal_bias", 0.15),
                goal_test_function=self.building_blocks.is_goal,
                successors_function=self.building_blocks.successors,
                edge_evaluation_function=self.building_blocks.edge_evaluation,
                goal_position=self.input_file["goal"]["position"],
                goal_orientation=self.input_file["goal"]["orientation"],
                workspace_bounds=self.input_file["environment"]["borders"],
                random_action_prob=rrt_params.get("random_action_prob", 0.2),
                seed=rrt_params.get("seed", None)
            )
        
    def solve_with_cpp(self,Scenario_data, cpp_executable_path=None):
        """Solve using C++ motion planner.

        Args:
            cpp_executable_path: Optional path to pre-built C++ executable.
                               If None, compiles from source.
        """
        # Track memory before starting
        if HAS_PSUTIL:
            process = psutil.Process()
            memory_before = process.memory_info().rss / 1024 / 1024  # MB
        else:
            memory_before = 0.0

        compilation_start_time = time.time()

        logging.highlight("Starting search with C++ planner...")
        logging.highlight(f"Scenario run parameters:")
        logging.info(f"  Planner: C++ {self.input_file['run_parameters'].get('planner', 'Astar')} (from motion_planner.cpp)")
        logging.info(f"  A* Weight: {self.input_file['run_parameters']['Astar_weight']}")
        logging.info(f"  Max Nodes: {self.input_file['run_parameters'].get('max_nodes', 10000000)}")
        logging.info(f"  Robot Type: {self.input_file['robot']['type']}")
        logging.info(f"  Clearance: {self.clearance}")

        logging.highlight(f"  Robot Parameters:")
        if hasattr(self.robot, 'links') and self.robot.links:
            logging.info(f"    Number of Links: {len(self.robot.links)}")
        logging.info(f"    Scale: {MSR_Parameters.scale}")
        if hasattr(self.robot, 'actuator') and self.robot.actuator:
            logging.info(f"    Actuator Current Link: {self.robot.actuator.current_link}")
            logging.info(f"    Actuator Oriented Left: {self.robot.actuator.is_oriented_left}")
        if hasattr(self.robot, 'get_end_effector_position_orientation'):
            ee_pos, ee_orient = self.robot.get_end_effector_position_orientation()
            logging.info(f"    Initial End Effector Position: {ee_pos}")
            logging.info(f"    Initial End Effector Orientation: {ee_orient}")

        # Import C++ wrapper
        import sys
        sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))
        from cpp_wrapper import CPPMotionPlanner

        # Get compile_cpp flag from run_parameters (default to False)
        compile_cpp = self.input_file['run_parameters'].get('compile_cpp', False)

        # Initialize C++ planner (with or without executable path)
        cpp_planner = CPPMotionPlanner(force_compile=compile_cpp)

        # Track compilation time separately
        self.compilation_time = time.time() - compilation_start_time

        # Start timing for actual solving (excludes compilation)
        solve_start_time = time.time()

        # Call C++ solver with JSON input and timeout
        # Allow per-scenario override via run_parameters['cpp_timeout_seconds'].
        # If not provided or set to None, the C++ process will run indefinitely.
        try:
            run_params_local = Scenario_data.get("run_parameters", {}) if isinstance(Scenario_data, dict) else {}
            timeout_value = run_params_local.get("cpp_timeout_seconds", None)
            timeout_value = None
            if timeout_value is not None:
                # Ensure integer seconds or fallback to None
                try:
                    timeout_value = int(timeout_value)
                except Exception:
                    timeout_value = None
        except Exception:
            timeout_value = None

        cpp_result = cpp_planner.solve(Scenario_data, timeout=timeout_value)

        # Convert C++ results to Python format
        if cpp_result['success']:
            # Check if this is pure roadmap planning (roadmap robot type OR solve_for_roadmap flag)
            # solve_for_roadmap is in the roadmap section
            is_roadmap = (self.input_file["robot"]["type"] == "Roadmap" or 
                         self.input_file.get("roadmap", {}).get("solve_for_roadmap", False))
            
            # Store roadmap data if available (for roadmap or hierarchical planning)
            logging.info(f"Checking for roadmap data: 'roadmap_path' in cpp_result = {'roadmap_path' in cpp_result}, 'roadmap_nodes' in cpp_result = {'roadmap_nodes' in cpp_result}")
            if 'roadmap_path' in cpp_result and 'roadmap_nodes' in cpp_result:
                self.roadmap_path = cpp_result.get('roadmap_path', [])
                self.roadmap_nodes = cpp_result.get('roadmap_nodes', [])
                self.roadmap_edges = cpp_result.get('roadmap_edges', [])
                logging.info(f"Stored roadmap data: {len(self.roadmap_path)} waypoints, {len(self.roadmap_nodes)} nodes")
            
            if is_roadmap:
                # Pure roadmap planning: no MSR actions or states
                actions = []
                states = []
            else:
                # MSR planning (regular or hierarchical): convert action strings to Actions_MSR enum
                if 'actions' in cpp_result and cpp_result['actions']:
                    actions = [Actions_MSR[action_str] for action_str in cpp_result['actions']]
                else:
                    actions = []
                
                # Parse states from C++ output if available
                if 'states' in cpp_result and cpp_result['states']:
                    # States are compact state strings from C++
                    # Parse them into tuples: (link_states_list, actuator_link, actuator_oriented_right)
                    # Format from C++: "link_states:actuator_link:actuator_oriented_right"
                    # where link_states is like "E:0:0,E:5.2:0.01,BR:-3.1:0.02,C:0:0" (with deltas)
                    states = []
                    for state_str in cpp_result['states']:
                        # Parse format: "link_states_string:actuator_link:actuator_oriented_right"
                        # link_states_string contains states with deltas: "E:0:0,BR:5.2:0.01,C:0:0"
                        parts = state_str.rsplit(':', 2)  # Split from right to get last 2 fields (actuator_link, oriented_right)
                        if len(parts) >= 3:
                            link_states_str = parts[0]
                            actuator_link = int(parts[1])
                            actuator_oriented_right = (parts[2] == '1')
                            
                            # Convert link_states string to list of tuples
                            # Each link state: "STATE:delta_length:delta_orientation"
                            link_states = []
                            for link_str in link_states_str.split(','):
                                link_str = link_str.strip()
                                if not link_str:  # Skip empty strings
                                    continue
                                link_parts = link_str.split(':')
                                if len(link_parts) >= 3:
                                    # Full format with deltas
                                    state_letter = link_parts[0]
                                    # Strip 'L' suffix that C++ may add for long integers
                                    delta_len = float(link_parts[1].rstrip('L'))
                                    delta_ori = float(link_parts[2].rstrip('L'))
                                    link_states.append((state_letter, delta_len, delta_ori))
                                elif len(link_parts) >= 1:
                                    # Legacy format without deltas
                                    link_states.append((link_parts[0], 0.0, 0.0))
                            
                            # For MSR_Actuator_Only: link_states contains ALL links, but Python robot
                            # expects only the actuated links. Truncate to match robot's expected count.
                            expected_num_links = len(self.robot.links)
                            if len(link_states) != expected_num_links:
                                # Truncate or pad to match expected number
                                if len(link_states) > expected_num_links:
                                    link_states = link_states[:expected_num_links]
                                else:
                                    # Pad with contracted states if needed
                                    while len(link_states) < expected_num_links:
                                        link_states.append(('C', 0.0, 0.0))
                            
                            state_tuple = (
                                link_states,
                                actuator_link,
                                actuator_oriented_right
                            )
                            states.append(state_tuple)
                else:
                    # Fallback: Reconstruct states by replaying actions
                    states = []
                    current_state = self.robot.copy()
                    # Add initial state
                    initial_tuple = (
                        current_state.get_link_states(),
                        current_state.actuator.current_link,
                        current_state.actuator.is_oriented_right
                    )
                    states.append(initial_tuple)
                    
                    for action in actions:
                        current_state.do_action(action)
                        state_tuple = (
                            current_state.get_link_states(),
                            current_state.actuator.current_link,
                            current_state.actuator.is_oriented_right
                        )
                        states.append(state_tuple)

            cost = cpp_result['cost']
            number_of_expanded_nodes = cpp_result['nodes_expanded']
            number_of_created_nodes = 0  # Not available from C++

            logging.success(f"C++ planner found solution with {len(actions)} actions")
        else:
            logging.fail("C++ planner failed to find solution")
            if 'error' in cpp_result:
                logging.error(f"Error: {cpp_result['error']}")
            actions, states, cost = None, None, float('inf')
            # Still extract node count even on failure (important for max_nodes limit tracking)
            number_of_expanded_nodes = cpp_result.get('nodes_expanded', 0)
            number_of_created_nodes = 0  # Not available from C++

        self.actions = actions
        self.states = states
        # Use C++ reported time if available (more accurate), otherwise use wall time
        if 'time' in cpp_result and cpp_result['time'] > 0:
            self.solution_time = cpp_result['time']
        else:
            self.solution_time = time.time() - solve_start_time
        self.solution_cost = cost
        self.number_of_expanded_nodes = number_of_expanded_nodes

        # Store parsed configuration from C++
        self.parsed_config = cpp_result.get('parsed_config', {})

        # Track memory after solving
        if HAS_PSUTIL:
            memory_after = process.memory_info().rss / 1024 / 1024  # MB
            self.memory_usage_mb = memory_after - memory_before
        else:
            self.memory_usage_mb = 0.0

        # Use C++ memory if reported, otherwise use measured Python process memory delta
        if 'memory_mb' in cpp_result and cpp_result['memory_mb'] > 0:
            self.memory_usage_mb = cpp_result['memory_mb']

        # Extract validation_test if available
        if 'validation_test' in cpp_result:
            self.validation_test = cpp_result['validation_test']

        # Log performance metrics
        logging.info(f"C++ solver time: {self.solution_time:.3f}s (excluding compilation: {self.compilation_time:.3f}s)")
        logging.info(f"Nodes expanded: {number_of_expanded_nodes}")
        if number_of_expanded_nodes > 0 and self.solution_time > 0:
            logging.info(f"Nodes per second: {number_of_expanded_nodes/self.solution_time:.0f}")
        logging.info(f"Memory usage: {self.memory_usage_mb:.2f} MB")
        logging.info(f"Solution cost: {cost:.2f}")

        return actions, states, cost, number_of_expanded_nodes, number_of_created_nodes

    def solve(self, use_cpp=False):
        """
        Solve motion planning problem.

        Args:
            use_cpp: If True, use C++ motion planner. If False, use Python planner.
        """
        if use_cpp:
            return self.solve_with_cpp()

        # Start memory tracking
        tracemalloc.start()
        if HAS_PSUTIL:
            process = psutil.Process()
            memory_before = process.memory_info().rss / 1024 / 1024  # MB
        else:
            memory_before = 0.0

        start_time = time.time()
        # Perform the search using the planner and return the actions, states, cost, and node statistics
        logging.highlight("Starting search...")
        logging.highlight(f"Scenario run parameters:")
        logging.info(f"  Planner: {self.input_file['run_parameters']['planner']}")
        logging.info(f"  Heuristic: {self.input_file['run_parameters'].get('Astar_heuristic', 'Not specified')}")
        logging.info(f"  A* Weight: {self.input_file['run_parameters']['Astar_weight']}")
        logging.info(f"  Max Nodes: {self.input_file['run_parameters'].get('max_nodes', 10000000)}")
        logging.info(f"  Robot Type: {self.input_file['robot']['type']}")
        logging.info(f"  Clearance: {self.clearance}")

        logging.highlight(f"  Robot Parameters:")
        if hasattr(self.robot, 'length'):
            logging.info(f"    Robot Length: {self.robot.length}")
        if hasattr(self.robot, 'link_radius'):
            logging.info(f"    Link Radius: {self.robot.link_radius}")
        if hasattr(self.robot, 'links') and self.robot.links:
            logging.info(f"    Number of Links: {len(self.robot.links)}")
        logging.info(f"    Scale: {MSR_Parameters.scale}")
        if hasattr(self.robot, 'actuator') and self.robot.actuator:
            logging.info(f"    Actuator Current Link: {self.robot.actuator.current_link}")
            logging.info(f"    Actuator Oriented Left: {self.robot.actuator.is_oriented_left}")
        if hasattr(self.robot, 'get_end_effector_position_orientation'):
            ee_pos, ee_orient = self.robot.get_end_effector_position_orientation()
            logging.info(f"    Initial End Effector Position: {ee_pos}")
            logging.info(f"    Initial End Effector Orientation: {ee_orient}")

        # Add safety check for max_nodes
        max_nodes = self.input_file['run_parameters'].get('max_nodes', 10000000)
        if max_nodes > 100000:
            logging.warning(f"Very large max_nodes value: {max_nodes}. This might cause long execution times.")
            logging.warning("Consider reducing max_nodes or using C++ planner for better performance.")

        # Test goal condition on initial state
        logging.info("Testing goal condition on initial state...")
        try:
            is_initial_goal = self.building_blocks.is_goal(state=self.robot)
            logging.info(f"Initial state is goal: {is_initial_goal}")
            if is_initial_goal:
                logging.warning("Initial state is already at goal! Planning may finish immediately.")
        except Exception as e:
            logging.error(f"Error testing goal condition: {e}")


        planner_name = self.input_file['run_parameters']['planner']
        logging.highlight(f"Starting {planner_name} search...")
        result = self.planner.search(self.robot)

        # Handle both Final_Path objects and tuple returns
        from .AStarPlanner import Final_Path
        if isinstance(result, Final_Path):
            actions = result.actions
            python_states = result.states  # Robot objects from planner
            cost = result.cost
            number_of_expanded_nodes = result.node_expansions
            number_of_created_nodes = 0  # Not available in Final_Path
            
            # Convert robot state objects to tuples
            states = []
            for state in python_states:
                state_tuple = (
                    state.get_link_states(),
                    state.actuator.current_link,
                    state.actuator.is_oriented_right
                )
                states.append(state_tuple)
        elif result is None:
            logging.error("Planner returned None - no solution found")
            actions, states, cost = None, None, float('inf')
            # Still get node count from planner even when no solution found (important for max_nodes tracking)
            number_of_expanded_nodes = self.planner.number_of_expanded_nodes
            number_of_created_nodes = 0
        else:
            # Handle tuple format for backward compatibility
            actions, python_states, cost, number_of_expanded_nodes, number_of_created_nodes = result
            
            # Convert robot state objects to tuples
            states = []
            for state in python_states:
                state_tuple = (
                    state.get_link_states(),
                    state.actuator.current_link,
                    state.actuator.is_oriented_right
                )
                states.append(state_tuple)

        self.actions = actions
        self.states = states
        self.solution_time = time.time() - start_time
        self.number_of_expanded_nodes = number_of_expanded_nodes
        self.solution_cost = cost

        # Track memory usage
        current, peak = tracemalloc.get_traced_memory()
        tracemalloc.stop()
        memory_after = process.memory_info().rss / 1024 / 1024  # MB

        # Use the larger of tracemalloc peak or process memory delta
        tracemalloc_mb = peak / 1024 / 1024
        process_delta_mb = memory_after - memory_before
        self.memory_usage_mb = max(tracemalloc_mb, process_delta_mb)

        # Log performance metrics
        logging.info(f"Python solver time: {self.solution_time:.3f}s")
        logging.info(f"Nodes expanded: {number_of_expanded_nodes}")
        if number_of_expanded_nodes > 0 and self.solution_time > 0:
            logging.info(f"Nodes per second: {number_of_expanded_nodes/self.solution_time:.0f}")
        logging.info(f"Memory usage: {self.memory_usage_mb:.2f} MB")
        logging.info(f"Solution cost: {cost:.2f}")

        return actions, states, cost, number_of_expanded_nodes,number_of_created_nodes
    def actions_to_msg(self,actions):
        initial_state = self.robot.copy()
        initial_actuator_position = initial_state.length_to_link(initial_state.actuator.current_link)
        if initial_state.actuator.is_oriented_left:
            angle = -np.pi/2
        else:
            angle = np.pi/2
        initial_actuator_orientation = angle
        Initial_pose = ActuatorPose(s = initial_actuator_position, theta=initial_actuator_orientation)
        Initial_inflation_mode = InflationMode.STOP
        Initial_command = Command(actuator_pose_goal=Initial_pose,inflation_mode=Initial_inflation_mode)
        commands = [Initial_command]
        
        # Convert actions to ROS messages
        current_state = initial_state.copy()
        for action in actions:
            current_state.do_action(action)
            actuator_position = current_state.length_to_link(current_state.actuator.current_link)
            if current_state.actuator.is_oriented_left:
                angle = -np.pi/2
            else:
                angle = np.pi/2
            actuator_orientation = angle
            actuator_pose = ActuatorPose(s=actuator_position, theta=actuator_orientation)
            if action.name == 'E':
                inflation_mode = InflationMode.EXTEND
            elif action.name == 'B':
                inflation_mode = InflationMode.BEND
            else:
                inflation_mode = InflationMode.STOP
            commands.append(Command(actuator_pose_goal=actuator_pose,inflation_mode=inflation_mode))
        return commands
    def print_results(self):
        """Print comprehensive performance results."""
        print("\n" + "="*80)
        print("PERFORMANCE RESULTS")
        print("="*80)

        if self.actions is None:
            logging.fail("No solution found")
            print("Status: FAILED")
        else:
            logging.success("Found a solution!")
            print("Status: SUCCESS")
            print(f"Solution length: {len(self.actions)} actions")

        print(f"\nTiming:")
        print(f"  Preprocessing time: {self.preproccesing_time:.4f}s")
        print(f"  Solution time: {self.solution_time:.4f}s")
        if self.compilation_time > 0:
            print(f"  Compilation time: {self.compilation_time:.4f}s (excluded from solution time)")
        print(f"  Total time: {self.preproccesing_time + self.solution_time:.4f}s")

        print(f"\nSearch Statistics:")
        print(f"  Nodes expanded: {self.number_of_expanded_nodes}")
        if self.solution_time > 0 and self.number_of_expanded_nodes > 0:
            print(f"  Nodes per second: {self.number_of_expanded_nodes/self.solution_time:.0f}")

        print(f"\nMemory:")
        print(f"  Memory usage: {self.memory_usage_mb:.2f} MB")

        print(f"\nSolution Quality:")
        if self.solution_cost != float('inf'):
            print(f"  Solution cost: {self.solution_cost:.4f}")
            if self.actions is not None:
                print(f"  Number of actions: {len(self.actions)}")
        else:
            print(f"  Solution cost: N/A")

        print("="*80 + "\n")
    def preprocess_environment(self,collision_detector=None):

        start_time = time.time()
        
        if collision_detector is not None:
            # self.building_blocks.collision_detection_grid = Obstacle_Grid(MSR_Parameters.link_radius, self.environment.clearence, self.environment.borders, [])
            self.collision_detector = collision_detector
            self.building_blocks.collision_detector = self.collision_detector 
        else:
            if self.input_file["robot"]["type"] == "MSRPoint":
                self.collision_detector = MSR_Point_Collision_Detection(self.environment.obstacles,self.environment.borders,self.clearance)
            else:
                self.collision_detector = MSR_Collision_Detection(self.environment.obstacles,self.environment.borders,self.clearance)
            self.building_blocks.collision_detector =   self.collision_detector
        logging.initialize_visualizer( self.environment)
        self.preproccesing_time = time.time() - start_time
    def save_environment(self,name,folder=None):
        if self.building_blocks.collision_detector:
            if folder is not None:
                results_dir = folder
            else:
                results_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'Scenarios')
            os.makedirs(results_dir, exist_ok=True)
            grid_file_path = os.path.join(results_dir, name)
            with open(grid_file_path + '.pkl', 'wb') as f:
                pickle.dump(self.building_blocks.collision_detector, f)
                logging.info(f"Collision grid saved to {grid_file_path}.pkl")
            return self.building_blocks.collision_detector
        else:
            return None
        pass
    def export_results(self, name_extension=""):
        # Use the configured output directory (self.file_path) if available
        if hasattr(self, 'file_path') and self.file_path:
            results_dir = self.file_path
        else:
            # Fallback to default results directory
            results_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'results')

        os.makedirs(results_dir, exist_ok=True)
        # Create the output file path
        output_file_path = os.path.join(results_dir, self.output_file_name + name_extension + ".txt")

        with open(output_file_path, "w") as output_file:
            # Write configuration information
            output_file.write("="*80 + "\n")
            output_file.write("MOTION PLANNING RESULTS\n")
            output_file.write("="*80 + "\n\n")

            # Write configuration - use parsed C++ config if available, otherwise use input file
            output_file.write("Configuration:\n")

            # Check if we have parsed configuration from C++ planner
            if hasattr(self, 'parsed_config') and self.parsed_config:
                output_file.write("  (As interpreted by C++ planner after JSON parsing)\n\n")

                # Run Parameters
                output_file.write("  Run Parameters:\n")
                output_file.write(f"    Planner: {self.parsed_config.get('planner', 'N/A')}\n")
                output_file.write(f"    A* Weight: {self.parsed_config.get('astar_weight', 'N/A')}\n")
                output_file.write(f"    Heuristic: {self.parsed_config.get('astar_heuristic', 'N/A')}\n")
                output_file.write(f"    Max Nodes: {self.parsed_config.get('max_nodes', 'N/A')}\n")
                output_file.write(f"    Max Memory MB: {self.parsed_config.get('max_memory_mb', 'N/A')}\n")
                output_file.write(f"    Use Roadmap: {self.parsed_config.get('use_roadmap', 'N/A')}\n\n")

                # Robot Parameters
                output_file.write("  Robot Parameters:\n")
                output_file.write(f"    Robot Type: {self.parsed_config.get('robot_type', 'N/A')}\n")
                output_file.write(f"    Number of Links: {self.parsed_config.get('number_of_links', 'N/A')}\n")
                output_file.write(f"    Scale: {self.parsed_config.get('scale', 'N/A')}\n")
                output_file.write(f"    Base Position: {self.parsed_config.get('base_position', 'N/A')}\n")
                output_file.write(f"    Base Orientation: {self.parsed_config.get('base_orientation', 'N/A')}\n")
                output_file.write(f"    Bent Link Angle (rad): {self.parsed_config.get('bent_link_angle_rad', 'N/A')}\n")
                output_file.write(f"    L_dyn: {self.parsed_config.get('l_dyn', 'N/A')}\n")
                output_file.write(f"    L_stat: {self.parsed_config.get('l_stat', 'N/A')}\n")
                output_file.write(f"    R_max: {self.parsed_config.get('r_max', 'N/A')}\n")
                output_file.write(f"    R_min: {self.parsed_config.get('r_min', 'N/A')}\n")
                output_file.write(f"    Collision Cache Enabled: {self.parsed_config.get('collision_cache_enabled', 'N/A')}\n\n")

                # Environment Parameters
                output_file.write("  Environment Parameters:\n")
                output_file.write(f"    Clearance: {self.parsed_config.get('clearance', 'N/A')}\n")
                output_file.write(f"    Borders: {self.parsed_config.get('borders', 'N/A')}\n")
                output_file.write(f"    Number of Obstacles: {self.parsed_config.get('num_obstacles', 'N/A')}\n\n")

                # Goal Parameters
                output_file.write("  Goal Parameters:\n")
                output_file.write(f"    Goal Position: {self.parsed_config.get('goal_position', 'N/A')}\n")
                output_file.write(f"    Goal Orientation: {self.parsed_config.get('goal_orientation', 'N/A')}\n")
                output_file.write(f"    Tolerance Radius: {self.parsed_config.get('tolerance_radius', 'N/A')}\n")
                output_file.write(f"    Orientation Tolerance (rad): {self.parsed_config.get('orientation_tolerance_rad', 'N/A')}\n\n")

                # Roadmap Parameters (if applicable)
                if self.parsed_config.get('use_roadmap', False) or self.parsed_config.get('use_custom_waypoints', False):
                    output_file.write("  Roadmap Parameters:\n")
                    output_file.write(f"    Step Size: {self.parsed_config.get('step_size', 'N/A')}\n")
                    output_file.write(f"    Max Bends: {self.parsed_config.get('max_bends', 'N/A')}\n")
                    output_file.write(f"    Use Obstacle Vertices: {self.parsed_config.get('use_obstacle_vertices', 'N/A')}\n")
                    output_file.write(f"    Discretize Obstacle Orientations: {self.parsed_config.get('discretize_obstacle_orientations', 'N/A')}\n")
                    output_file.write(f"    Allow Dynamic Nodes: {self.parsed_config.get('allow_dynamic_nodes', 'N/A')}\n")
                    output_file.write(f"    Roadmap Tolerance Scale: {self.parsed_config.get('roadmap_tolerance_scale', 'N/A')}\n\n")

                # Waypoint Parameters (if applicable)
                if self.parsed_config.get('use_custom_waypoints', False):
                    output_file.write("  Waypoint Parameters:\n")
                    output_file.write(f"    Use Custom Waypoints: {self.parsed_config.get('use_custom_waypoints', 'N/A')}\n")
                    output_file.write(f"    Number of Waypoints: {self.parsed_config.get('num_waypoints', 'N/A')}\n\n")

                # Partial Abstraction Parameters (if applicable)
                if self.parsed_config.get('robot_type') == 'MSR_Partial_Abstraction':
                    output_file.write("  Partial Abstraction Parameters:\n")
                    output_file.write(f"    Num Links to Check: {self.parsed_config.get('partial_abstraction_num_links', 'N/A')}\n")
                    output_file.write(f"    Check End Effector: {self.parsed_config.get('partial_abstraction_check_end_effector', 'N/A')}\n")
                    output_file.write(f"    Randomly Select Link: {self.parsed_config.get('partial_abstraction_randomly_select_link', 'N/A')}\n")
                    output_file.write(f"    A* Weight: {self.parsed_config.get('partial_abstraction_astar_weight', 'N/A')}\n")
                    output_file.write(f"    Max Nodes: {self.parsed_config.get('partial_abstraction_max_nodes', 'N/A')}\n")
                    output_file.write(f"    Collision Cache Enabled: {self.parsed_config.get('partial_abstraction_collision_cache_enabled', 'N/A')}\n\n")
            else:
                # Fallback to input file configuration (for Python planner or when C++ config not available)
                output_file.write("  (From input JSON file)\n\n")
                output_file.write(f"  Planner: {self.input_file['run_parameters']['planner']}\n")
                output_file.write(f"  Heuristic: {self.input_file['run_parameters'].get('Astar_heuristic', 'Not specified')}\n")
                output_file.write(f"  A* Weight: {self.input_file['run_parameters']['Astar_weight']}\n")
                output_file.write(f"  Max Nodes: {self.input_file['run_parameters'].get('max_nodes', 10000000)}\n")
                output_file.write(f"  Robot Type: {self.input_file['robot']['type']}\n")
                output_file.write(f"  Clearance: {self.clearance}\n")
                output_file.write(f"  Use C++: {self.input_file['run_parameters'].get('use_cpp', False)}\n\n")

            # Solution status
            if self.actions is not None:
                output_file.write("Status: SUCCESS\n")
                output_file.write(f"Solution length: {len(self.actions)} actions\n\n")
            else:
                output_file.write("Status: FAILED - No solution found\n\n")

            # Timing information
            output_file.write("Timing:\n")
            output_file.write(f"  Preprocessing time: {self.preproccesing_time:.4f}s\n")
            output_file.write(f"  Solution time: {self.solution_time:.4f}s\n")
            if self.compilation_time > 0:
                output_file.write(f"  Compilation time: {self.compilation_time:.4f}s (excluded from solution time)\n")
            output_file.write(f"  Total time: {self.preproccesing_time + self.solution_time:.4f}s\n\n")

            # Search statistics
            output_file.write("Search Statistics:\n")
            output_file.write(f"  Nodes expanded: {self.number_of_expanded_nodes}\n")
            try:
                nodes_per_sec = self.number_of_expanded_nodes / self.solution_time if self.solution_time > 0 else 0
                output_file.write(f"  Nodes per second: {nodes_per_sec:.0f}\n")
            except Exception:
                output_file.write(f"  Nodes per second: N/A\n")
            output_file.write("\n")

            # Memory usage
            output_file.write("Memory:\n")
            output_file.write(f"  Memory usage: {self.memory_usage_mb:.2f} MB\n\n")

            # Solution quality
            output_file.write("Solution Quality:\n")
            if self.solution_cost != float('inf'):
                output_file.write(f"  Solution cost: {self.solution_cost:.4f}\n")
                if self.actions is not None:
                    output_file.write(f"  Number of actions: {len(self.actions)}\n")
            else:
                output_file.write(f"  Solution cost: N/A\n")

            # Validation test result
            if self.validation_test is None:
                output_file.write(f"  Validation_Test: NaN\n\n")
            elif self.validation_test is True:
                output_file.write(f"  Validation_Test: True\n\n")
            elif self.validation_test is False:
                output_file.write(f"  Validation_Test: False\n\n")
            else:
                output_file.write(f"  Validation_Test: NaN\n\n")

            # Actions or Roadmap Path
            if hasattr(self, 'roadmap_path') and self.roadmap_path:
                # For hierarchical or roadmap planning, save the roadmap path waypoints
                output_file.write("Roadmap Path:\n")
                output_file.write(f"  Number of waypoints: {len(self.roadmap_path)}\n")
                output_file.write("  Waypoints (x, y, z, orientation_x, orientation_y, orientation_z):\n")
                for idx, waypoint in enumerate(self.roadmap_path):
                    pos = waypoint['position']
                    orient = waypoint['orientation']
                    output_file.write(f"    {idx}: ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}, {orient[0]:.3f}, {orient[1]:.3f}, {orient[2]:.3f})\n")
                output_file.write("\n")
                
                # If this is hierarchical planning (has both roadmap and MSR actions), save MSR actions too
                if self.actions and self.input_file["robot"]["type"] != "Roadmap":
                    output_file.write("MSR Actions (Detailed Level):\n")
                    output_file.write(f"  Number of actions: {len(self.actions)}\n")
                    output_file.write(f"  Actions: {self.actions}\n\n")
            elif self.actions:
                # For pure MSR planning, save actions
                output_file.write("Actions:\n")
                output_file.write(str(self.actions) + "\n\n")
            
            # States (if available)
            if hasattr(self, 'states') and self.states:
                output_file.write("States:\n")
                output_file.write("Format: (link_states, actuator_link, actuator_oriented_right)\n")
                for idx, state in enumerate(self.states):
                    output_file.write(f"  State {idx}: {state}\n")
                output_file.write("\n")
            
            # output_file.write("Number of Expanded Nodes:\n")
            # output_file.write(str(self.planner.number_of_expanded_nodes) + "\n")
            # output_file.write("Number of Created Nodes:\n")
            # output_file.write(str(self.building_blocks.number_of_created_nodes) + "\n")
            # output_file.write("Expanded_nodes_per_second:\n")
            # output_file.write(str(self.planner.number_of_expanded_nodes/self.solution_time) + "\n")
            try:
                heuristic_nodes_created = self.building_blocks.heuristic_nodes_created
                heuristic_nodes_expanded = self.building_blocks.heuristic_nodes_expanded

                output_file.write("Number of Expanded Nodes In Heuristic:\n")
                output_file.write(str(heuristic_nodes_expanded) + "\n")
                output_file.write("Number of Created Nodes In Heuristic:\n")
                output_file.write(str(heuristic_nodes_created) + "\n")

            except:
                pass
        return output_file_path
    def solve_logger(self):
        pass
    def solve_logger_exit(self):
        pass
class MotionPlanningManager(Basic_Motion_Planner):
    def __init__(self, input_file,filename=None,usefullrobot = False,log_mode = None,output_file_dir=None):
        if log_mode is None:
            log_mode = input_file["run_parameters"].get("logging_level", "INFO")
            logging.setLevel(log_mode )
        # Generate a unique output name based on the current timestamp
        
        if usefullrobot:
            super().__init__(input_file, filename, initialize_robot=False,output_file_dir=output_file_dir)
            self.robot = MSR_Kinematic_Model.init_from_input(input_file=input_file,isFullRobot=True)
            self.robot.update_shape()
        else:
            super().__init__(input_file, filename, initialize_robot=True,output_file_dir=output_file_dir)
        
        # Always convert to MSR_Kinematic_Model for visualization and environment
        # regardless of what robot type was used for solving
        self.initial_robot = self.robot.copy(MSR_Kinematic_Model)
        
        # Preserve the actuator-only flag if it was set
        if hasattr(self.robot, '_is_actuator_only') and self.robot._is_actuator_only:
            self.initial_robot._is_actuator_only = True

        self.environment = Env(input_file,self.initial_robot)
        self.actions = []
        self.solution_time = 0
        self.preproccesing_time=0
        self.solution_cost = np.inf
        # Initialize building blocks for the robot's planning and goal-checking
       



        # Set the initial end-effector position and orientation in the environment
        self.environment.initial_end_effector_position = self.initial_robot.get_end_effector_position_orientation()[0]
        self.environment.initial_end_effector_orientation = self.initial_robot.get_end_effector_position_orientation()[1]

        self.visualizer = Visualizer(env=self.environment, input_file=input_file, OutputFileName=self.output_file_name,output_file_dir=self.file_path)

    # def reset_planner(self):
    #     # Note: With new function-based approach, would need to pass individual functions
    #     # instead of building_blocks to recreate planner
    #     pass
        

    

    # Solve the problem using the planner and return the results
    def solve_logger(self):
        pass



    # Visualize the environment and the initial robot state

    def visualize_initial_robot(self):
        # Plot the environment and the robot's initial state
        self.visualizer.visualize_environment()
        self.visualizer.visualize_robot(self.initial_robot)
        self.visualizer.show()
        return

    # Visualize the robot's actions in the environment
    def visualize_path_and_save_as_GIF(self, actions=None,filename=None,limits = None, states=None):

        if filename is not None:
            self.visualizer.output_file_name = filename
        else:
            self.visualizer.output_file_name = self.output_file_name

        # Determine output directory (same as results)
        if hasattr(self, 'file_path') and self.file_path:
            results_dir = self.file_path
        else:
            results_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'results')
        os.makedirs(results_dir, exist_ok=True)
        
        # Create full output path
        output_filename = self.output_file_name if hasattr(self, 'output_file_name') else "result"
        output_path = os.path.join(results_dir, output_filename)

        # Check visualize_roadmap flag
        visualize_roadmap = self.input_file['run_parameters'].get('visualize_roadmap', False)
        use_custom_waypoints = self.input_file['run_parameters'].get('use_custom_waypoints', False)
        is_roadmap_robot = self.input_file["robot"]["type"] == "Roadmap"
        # solve_for_roadmap is in the roadmap section, not robot section
        solve_for_roadmap = self.input_file.get("roadmap", {}).get("solve_for_roadmap", False)
        has_roadmap_data = hasattr(self, 'roadmap_path') and hasattr(self, 'roadmap_nodes')
        # When custom waypoints are used, we want to visualize them (roadmap_path contains the waypoints)
        # Note: has_roadmap_data will be False if only roadmap_path exists without roadmap_nodes
        has_waypoint_path = hasattr(self, 'roadmap_path') and self.roadmap_path
        
        # Get actions and states
        if actions is None:
            actions = self.actions
        if states is None:
            states = getattr(self, 'states', None)
        
        # Case 1: Pure roadmap robot or solving FOR roadmap - create roadmap animation
        if (is_roadmap_robot or solve_for_roadmap) and has_roadmap_data:
            import matplotlib.pyplot as plt
            import matplotlib.animation as animation
            
            # Create static visualization
            fig, ax = plt.subplots(figsize=(12, 10))
            self.visualizer.visualize_environment(axes=ax)
            self.visualizer.visualize_roadmap_with_edges(
                roadmap_nodes=self.roadmap_nodes,
                roadmap_edges=getattr(self, 'roadmap_edges', None),
                roadmap_path=self.roadmap_path,
                axes=ax,
                node_color='lightblue',
                path_color='red',
                path_width=3,
                node_size=10
            )
            plt.title(f"Roadmap Path (Cost: {self.solution_cost:.2f}, Nodes Expanded: {self.number_of_expanded_nodes})")
            plt.tight_layout()
            plt.savefig(output_path + "_roadmap.png", dpi=150, bbox_inches='tight')
            plt.close()
            logging.info(f"Roadmap static visualization saved to: {output_path}_roadmap.png")
            
            # Create animated GIF
            if len(self.roadmap_path) > 1:
                fig, ax = plt.subplots(figsize=(12, 10))
                self.visualizer.visualize_environment(axes=ax)
                
                # Draw roadmap edges first (so they appear behind nodes)
                if hasattr(self, 'roadmap_edges') and self.roadmap_edges and self.roadmap_nodes:
                    for edge in self.roadmap_edges:
                        idx1, idx2 = edge
                        if idx1 < len(self.roadmap_nodes) and idx2 < len(self.roadmap_nodes):
                            node1 = self.roadmap_nodes[idx1]
                            node2 = self.roadmap_nodes[idx2]
                            ax.plot([node1['position'][0], node2['position'][0]],
                                   [node1['position'][1], node2['position'][1]],
                                   color='gray', alpha=0.3, linewidth=0.5, zorder=0)
                
                # Draw all roadmap nodes
                if self.roadmap_nodes:
                    x_coords = [node['position'][0] for node in self.roadmap_nodes]
                    y_coords = [node['position'][1] for node in self.roadmap_nodes]
                    ax.scatter(x_coords, y_coords, c='lightblue', alpha=0.3, s=10, zorder=1)
                
                # Draw the complete path as a faint line
                path_x = [pose['position'][0] for pose in self.roadmap_path]
                path_y = [pose['position'][1] for pose in self.roadmap_path]
                ax.plot(path_x, path_y, color='red', linewidth=1, alpha=0.3, zorder=2)
                
                # Create animated marker
                marker, = ax.plot([], [], 'go', markersize=15, label='Current Position', zorder=3)
                trajectory_line, = ax.plot([], [], 'g-', linewidth=3, label='Traveled Path', zorder=2)
                
                # Mark start and goal
                ax.plot(self.roadmap_path[0]['position'][0], self.roadmap_path[0]['position'][1],
                       'bs', markersize=12, label='Start', zorder=3)
                ax.plot(self.roadmap_path[-1]['position'][0], self.roadmap_path[-1]['position'][1],
                       'r*', markersize=15, label='Goal', zorder=3)
                
                ax.legend()
                title = ax.set_title(f"Roadmap Path Animation (Waypoint 0/{len(self.roadmap_path)-1})")
                
                # Animation function
                traveled_x = []
                traveled_y = []
                
                def animate(frame):
                    waypoint = self.roadmap_path[frame]
                    x, y = waypoint['position'][0], waypoint['position'][1]
                    marker.set_data([x], [y])
                    
                    traveled_x.append(x)
                    traveled_y.append(y)
                    trajectory_line.set_data(traveled_x, traveled_y)
                    
                    title.set_text(f"Roadmap Path Animation (Waypoint {frame}/{len(self.roadmap_path)-1})")
                    return marker, trajectory_line, title
                
                # Create animation
                anim = animation.FuncAnimation(fig, animate, frames=len(self.roadmap_path),
                                             interval=500, blit=True, repeat=True)
                
                # Save as GIF
                gif_path = output_path + ".gif"
                try:
                    anim.save(gif_path, writer='pillow', fps=2, dpi=100)
                    logging.info(f"Roadmap animation saved to: {gif_path}")
                except Exception as e:
                    logging.warning(f"Could not save GIF animation: {e}")
                    logging.warning("Install pillow with: pip install pillow")
                
                plt.close()
            return
        
        # Case 2: Hierarchical planning (MSR robot with roadmap data and actions)
        # OR custom waypoints (MSR robot with waypoint path and actions)
        if not is_roadmap_robot and (has_roadmap_data or (use_custom_waypoints and has_waypoint_path)) and actions and (visualize_roadmap or use_custom_waypoints):
            import matplotlib.pyplot as plt
            
            logging.info(f"Using hierarchical visualization with roadmap/waypoints overlay (use_custom_waypoints={use_custom_waypoints})")
            
            # Create separate static PNG for roadmap nodes and path
            fig, ax = plt.subplots(figsize=(12, 10))
            self.visualizer.visualize_environment(axes=ax)
            self.visualizer.visualize_roadmap_with_edges(
                roadmap_nodes=self.roadmap_nodes if has_roadmap_data else [],
                roadmap_edges=getattr(self, 'roadmap_edges', None) if has_roadmap_data else None,
                roadmap_path=self.roadmap_path,
                axes=ax,
                node_color='lightblue',
                path_color='orange',
                path_width=2,
                node_size=10
            )
            title_suffix = "Custom Waypoints" if use_custom_waypoints and not has_roadmap_data else "Roadmap (High-Level Path)"
            plt.title(title_suffix)
            plt.tight_layout()
            plt.savefig(output_path + "_roadmap.png", dpi=150, bbox_inches='tight')
            plt.close()
            logging.info(f"{'Waypoint' if use_custom_waypoints else 'Roadmap'} visualization saved to: {output_path}_roadmap.png")
            
            # Visualize robot actions with roadmap in background
            self.visualizer.visualize_actions(
                self.initial_robot, 
                actions, 
                filename=filename, 
                limits=limits, 
                states=states,
                roadmap_path=self.roadmap_path,
                roadmap_nodes=self.roadmap_nodes if has_roadmap_data else [],
                roadmap_edges=getattr(self, 'roadmap_edges', None) if has_roadmap_data else None
            )
            return
        
        # Case 3: MSR robot with actions only (visualize_roadmap=False or no roadmap data)
        if actions:
            logging.info(f"Using standard MSR visualization (visualize_roadmap={visualize_roadmap}, has_roadmap_data={has_roadmap_data})")
            self.visualizer.visualize_actions(self.initial_robot, actions, filename=filename, limits=limits, states=states)
        else:
            logging.warning("No actions to visualize")

    # Update the goal position and orientation for the planner
    def visualize_scenario(self,axes):
        robot = self.initial_robot
        goal_position = self.building_blocks.goal_position
        goal_orientation = self.building_blocks.goal_orientation
        angular_tol = self.building_blocks.goal_orientation_tolerance_angle
        goal_radius = self.building_blocks.goal_tolerance_radius
        self.visualizer.visualize_scenario(axes=axes,robot=robot,
                                           goal_position=goal_position,
                                           goal_orientation=goal_orientation,
                                           goal_radius=goal_radius,
                                           goal_angle_tolerence=angular_tol)
    def test_path(self,actions):
        # Test the path generated by the planner
        current_state = self.initial_robot.copy()
        prevstate = self.initial_robot.copy()
        for stepindex,action in enumerate(actions):
            current_state.do_action(action)
            if self.environment.is_in_collision(current_state,prevstate):
                print("Collision detected at step", stepindex)
                self.visualizer.visualize_environment()
                self.visualizer.visualize_robot(current_state,color='red')
                self.visualizer.visualize_robot(prevstate)
                self.visualizer.show()

                return False
            prevstate = current_state.copy()
        print("No collision detected")
        
        
        self.visualizer.visualize_environment()
        self.visualizer.visualize_robot(current_state,color='red')
        self.visualizer.visualize_robot(self.initial_robot)
        self.visualizer.show()
        return True
    def exit_condition_met(self,input_data):
        # Check if the exit condition is met based on the number of actions taken
        end_effector_position, end_effector_orientation = input_data.get_end_effector_position_orientation()
        goal_position = self.building_blocks.goal_position
        goal_orientation = self.building_blocks.goal_orientation

        position_tolerance = self.building_blocks.goal_tolerance_radius
        orientation_tolerance = self.building_blocks.goal_orientation_tolerance_angle

        position_reached = np.linalg.norm(np.array(end_effector_position) - np.array(goal_position)) <= position_tolerance
        orientation_reached = np.linalg.norm(np.array(end_effector_orientation) - np.array(goal_orientation)) <= orientation_tolerance

        return position_reached and orientation_reached
                   
class MSRPointHeuristicManager(Basic_Motion_Planner):
    def __init__(self,Input,robot=None):

        
        Input["run_parameters"]["Astar_heuristic"] = "Euclidean"
        Input["run_parameters"]["planner"] = "Astar"
        Input["run_parameters"]["max_nodes"] = 10000

        Input["robot"]["type"] = "MSRPoint"

        if robot is None:
            initialize_robot = True

        else:
            initialize_robot = False
        super().__init__(Input,initialize_robot=initialize_robot)
        # self.planner.w = 1
        
        if robot is not None:
            self.robot= robot.convert_to_point()
    def preprocess_environment(self, collision_detector=None):
        self.collision_detector = MSR_Point_Collision_Detection(collision_detector)
        self.building_blocks.collision_detector = self.collision_detector

        return self.collision_detector



# Main execution block
if __name__ == "__main__":
    # Load the input configuration from a JSON file
    data_file_path = os.path.join(os.path.dirname(__file__), 'MSR_Input.json')
    Input = load_json_with_defaults(data_file_path)

    # Initialize the solver with the input configuration
    solver = MotionPlanningManager(Input)

    # Solve the problem and retrieve the results
    result = solver.solve()
    
    # Handle both Final_Path objects and tuple returns
    from .AStarPlanner import Final_Path
    if isinstance(result, Final_Path):
        actions = result.actions
        states = result.states
        cost = result.cost
        number_of_expanded_nodes = result.node_expansions
    elif result is None:
        actions, states, cost, number_of_expanded_nodes = None, None, float('inf'), 0
    else:
        # Handle tuple format for backward compatibility  
        actions, states, cost, number_of_expanded_nodes, _ = result
    
    # Uncomment the following lines to visualize or print results
    # solver.visualize()
    # print(f"Cost: {cost}")
    # print(f"Expanded nodes: {number_of_expanded_nodes}")
