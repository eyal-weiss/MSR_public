# import rAclpy 
# import rclpy.executors
# from rclpy.node import Node

# from msr_interfaces.action import PlanMotion
# from msr_interfaces.msg import Command
# from rclpy.action import ActionServer
# from rclpy.action.server import ServerGoalHandle

# from ament_index_python.packages import get_package_share_directory

import pandas as pd
import os
import numpy as np

# from msr_interfaces.action import PlanMotion
# from msr_interfaces.msg import Command
# from msr_interfaces.srv import DynModel

from Algorithms.MotionPlanningManager import MotionPlanningManager as MP
from InputFileHandler import initialize_for_experiment

config_path = os.path.join(os.path.dirname(__file__), 'config')

# class MPAlgo(Node):
class MPAlgo():
    """
    Motion Planning Algorithm interface with ROS Dynamic Model service.
    
    This class provides:
    1. Motion planning interface for ROS integration
    2. Dynamic model service client interface (srv/DynModel)
    
    Service Format (srv/DynModel):
        Request:
            float64[] ActuationPose[] initial_state
        Response:
            Pose[] robot_state
    """

    def __init__(self):
        # super().__init__("mp_algo")
        robot_config = os.path.join(config_path, 'robot_config.yaml')
        env_config = os.path.join(config_path, 'env.yaml')

        self.input_file = initialize_for_experiment(robot_config, env_config)
        self.motion_planner = MP(self.input_file, log_mode="INFO")
        self.motion_planner.preprocess_environment()
        
        # Initialize ROS dynamic model service client
        self.ros_dynamic_model_available = False
        self.dyn_model_client = None
        self._initialize_dynamic_model_service()
    
    def _initialize_dynamic_model_service(self):
        """
        Initialize ROS dynamic model service client.
        
        Creates ROS service client for srv/DynModel:
            Request: float64[] ActuationPose[] initial_state
            Response: Pose[] robot_state
        """
        try:
            # TODO: Uncomment when ROS is available
            # import rclpy
            # from msr_interfaces.srv import DynModel
            # 
            # # Create service client
            # self.dyn_model_client = self.create_client(DynModel, 'dynamic_model')
            # 
            # # Wait for service to be available (with timeout)
            # self.ros_dynamic_model_available = self.dyn_model_client.wait_for_service(timeout_sec=1.0)
            # 
            # if self.ros_dynamic_model_available:
            #     print("ROS Dynamic Model service connected")
            # else:
            #     print("ROS Dynamic Model service not available")
            
            # Placeholder: Service not available yet
            self.ros_dynamic_model_available = False
            print("ROS Dynamic Model service client initialized (not connected)")
            
        except Exception as e:
            print(f"Failed to initialize dynamic model service: {e}")
            self.ros_dynamic_model_available = False
    
    def call_dynamic_model(self, initial_state, actuation_pose):
        """
        Call ROS dynamic model service to compute next state.
        
        Service Format (srv/DynModel):
            Request:
                float64[] initial_state      - Current robot actuation poses
                ActuationPose[] actuation    - Actuation command to apply
            Response:
                Pose[] robot_state           - Resulting robot state after actuation
        
        Args:
            initial_state: dict with 'link_states', 'actuator_link', 'actuator_oriented_right'
            actuation_pose: Action string (e.g., "B", "E", "C", "O", "MF", "MB")
            
        Returns:
            dict: Next robot state with keys:
                - 'link_states': List of link states
                - 'actuator_link': Actuator position
                - 'actuator_oriented_right': Actuator orientation (True/False)
        """
        if not self.ros_dynamic_model_available or self.dyn_model_client is None:
            raise Exception("ROS Dynamic Model service not available")
        
        try:
            # TODO: Uncomment when ROS is available
            # import rclpy
            # from msr_interfaces.srv import DynModel
            # 
            # # Create service request
            # request = DynModel.Request()
            # 
            # # Convert initial_state dict to float64[] format
            # # Format: [link0_state, link1_state, ..., linkN_state, actuator_link, actuator_oriented_right]
            # state_array = self._convert_state_to_array(initial_state)
            # request.initial_state = state_array
            # 
            # # Convert actuation_pose string to ActuationPose message
            # request.actuation = self._convert_action_to_actuation_pose(actuation_pose)
            # 
            # # Call service (async)
            # future = self.dyn_model_client.call_async(request)
            # rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            # 
            # if future.result() is not None:
            #     response = future.result()
            #     # Convert Pose[] robot_state back to our dict format
            #     return self._convert_poses_to_state(response.robot_state)
            # else:
            #     raise Exception("Service call failed - no response")
            
            # Placeholder: This should never be reached when ROS is available
            raise Exception("ROS service implementation not active")
            
        except Exception as e:
            raise Exception(f"Dynamic model service call failed: {e}")
    
    def _convert_state_to_array(self, state_dict):
        """
        Convert state dictionary to float64[] array for ROS service.
        
        Args:
            state_dict: dict with 'link_states', 'actuator_link', 'actuator_oriented_right'
            
        Returns:
            list of float64: State array for ROS service
        """
        # Map link states to numeric values
        state_map = {'C': 0.0, 'E': 1.0, 'BR': 2.0, 'BL': 3.0}
        
        state_array = []
        for link_state in state_dict['link_states']:
            state_array.append(state_map.get(link_state, 0.0))
        
        # Append actuator information
        state_array.append(float(state_dict['actuator_link']))
        state_array.append(1.0 if state_dict['actuator_oriented_right'] else 0.0)
        
        return state_array
    
    def _convert_action_to_actuation_pose(self, action_str):
        """
        Convert action string to ActuationPose message for ROS service.
        
        Args:
            action_str: Action string (e.g., "B", "E", "C", "O", "MF", "MB")
            
        Returns:
            ActuationPose message (or equivalent representation)
        """
        # TODO: Convert to actual ActuationPose message when ROS is available
        # For now, return action string
        return action_str
    
    def _convert_poses_to_state(self, robot_state_poses):
        """
        Convert ROS Pose[] robot_state response to state dictionary.
        
        Args:
            robot_state_poses: List of Pose messages from ROS service response
            
        Returns:
            dict: State dictionary with link_states, actuator_link, actuator_oriented_right
        """
        # TODO: Parse actual Pose[] messages when ROS is available
        # This is placeholder logic
        return {
            'link_states': [],
            'actuator_link': 0,
            'actuator_oriented_right': True
        }
    
    def get_initial_state(self, num_links=30):
        """
        Get initial contracted state for the robot.
        
        Args:
            num_links: Number of links in the robot
            
        Returns:
            dict: Initial state with all links contracted
        """
        return {
            'link_states': ['C'] * num_links,
            'actuator_link': 0,
            'actuator_oriented_right': True
        }
    
    def solve(self, goal_position, goal_orientation, base_position, base_orientation):
        """
        Solve motion planning problem.
        
        Args:
            goal_position: Target end effector position [x, y, z]
            goal_orientation: Target end effector orientation
            base_position: Initial base position [x, y, z]
            base_orientation: Initial base orientation
            
        Returns:
            tuple: (commands, actions) - Motion planning solution
        """
        self.motion_planner.update_goal_position_orientation(goal_position, goal_orientation)
        self.motion_planner.update_initial_position_orientation(base_position, base_orientation)
        self.motion_planner.reset_planner()
        actions = self.motion_planner.solve()[0]
        return self.motion_planner.actions_to_msg(actions), actions




def main(args=None):
    node = MPAlgo()
    commands,actions = node.solve([50,-100,0],[-1,0,0],[0,0,0],[1,0,0])
    for command in commands:
        print(command)
    node.motion_planner.print_results()
    node.motion_planner.visualize_path_and_save_as_GIF(actions,limits = [0,200,-200,200])
if __name__ == "__main__":
    main()