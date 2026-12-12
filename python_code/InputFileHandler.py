import json
import yaml
import os
import copy
import numpy as np

# Get the path to Motion_Planning_Parameters.json
_current_dir = os.path.dirname(os.path.abspath(__file__))
_workspace_dir = os.path.dirname(_current_dir)
_motion_planning_params_path = os.path.join(_workspace_dir, "Motion_Planning_Parameters.json")

def _load_default_values():
    """Load default values from Motion_Planning_Parameters.json"""
    try:
        if os.path.exists(_motion_planning_params_path):
            with open(_motion_planning_params_path, 'r') as f:
                config = json.load(f)
            return config.get("default_values", {})
        else:
            print(f"Warning: Motion_Planning_Parameters.json not found at {_motion_planning_params_path}")
            return _get_fallback_defaults()
    except Exception as e:
        print(f"Warning: Could not load Motion_Planning_Parameters.json: {e}")
        return _get_fallback_defaults()

def _get_fallback_defaults():
    """Fallback default values if JSON file cannot be loaded"""
    return {
        "run_parameters": {
            "planner": "Astar",
            "Astar_weight": 1,
            "Astar_heuristic": "Euclidean",
            "max_nodes": 10000000,
            "logging_level": "INFO",
            "save_path": True,
            "save_animation": True,
            "use_cpp": False
        },
        "robot": {
            "type": "MSR_Kinematic_Model",
            "number_of_links": 30,
            "scale": 1,
            "base_position": [0, 0, 0],
            "base_orientation": [1, 0, 0],
            "initial_state": None,
            "bent_link_angle_rad": 0.21,
            "l_dyn": 15,
            "l_stat": 35,
            "r_max": 10,
            "r_min": 8,
            "actuator_bend_delta": -40,
            "actuator_actuation_length": 125,
            "simplified_actuator": True
        },
        "environment": {
            "type": "TwoDimEnvironment",
            "clearance": 1,
            "borders": [-100, 1200, -480, 400],
            "obstacles": []
        },
        "goal": {
            "position": np.array([0, 0, 0]),
            "orientation": np.array([1, 0, 0]),
            "tolerance_radius": 26,
            "orientation_tolerance_rad": 0.22
        }
    }

# Load default values from JSON file
_loaded_defaults = _load_default_values()

# Convert position and orientation arrays to numpy arrays if needed
if "goal" in _loaded_defaults:
    if "position" in _loaded_defaults["goal"]:
        _loaded_defaults["goal"]["position"] = np.array(_loaded_defaults["goal"]["position"])
    if "orientation" in _loaded_defaults["goal"]:
        _loaded_defaults["goal"]["orientation"] = np.array(_loaded_defaults["goal"]["orientation"])

default_values = _loaded_defaults

def _process_initial_state(initial_state):
    """
    Process initial_state to ensure it's in a consistent format for both Python and C++.
    
    Args:
        initial_state: Can be:
            - None: Returns None (all links default to 'C')
            - List of strings: ['C', 'E', 'BR', 'BL', ...]
            - List of tuples/lists: [['C', 0, 0.0], ['E', 5, 0.1], ...]
    
    Returns:
        Processed initial_state in consistent format:
            - None if input is None
            - List of strings or tuples (Python format)
            - Also validates format and converts to proper types
    """
    if initial_state is None:
        return None
    
    if not isinstance(initial_state, list):
        raise ValueError(f"initial_state must be a list, got {type(initial_state)}")
    
    processed = []
    for i, state in enumerate(initial_state):
        if isinstance(state, str):
            # Simple string format: 'C', 'E', 'BR', 'BL'
            state_upper = state.strip().upper()
            if state_upper not in ['C', 'E', 'BR', 'BL']:
                raise ValueError(f"Invalid state '{state}' at index {i}. Must be C, E, BR, or BL")
            processed.append(state_upper)
        elif isinstance(state, (list, tuple)):
            # Tuple format: [state, delta_length, delta_orientation]
            if len(state) != 3:
                raise ValueError(
                    f"State tuple at index {i} must have 3 elements [state, delta_length, delta_orientation], "
                    f"got {len(state)} elements: {state}"
                )
            
            state_str, delta_len, delta_orient = state
            
            # Validate and convert state string
            if not isinstance(state_str, str):
                raise ValueError(f"State name at index {i} must be a string, got {type(state_str)}")
            state_str = state_str.strip().upper()
            if state_str not in ['C', 'E', 'BR', 'BL']:
                raise ValueError(f"Invalid state '{state_str}' at index {i}. Must be C, E, BR, or BL")
            
            # Validate and convert delta_length (can be int or float)
            if not isinstance(delta_len, (int, float)):
                try:
                    delta_len = float(delta_len)
                except (ValueError, TypeError):
                    raise ValueError(
                        f"delta_length at index {i} must be numeric, got {type(delta_len)}: {delta_len}"
                    )
            
            # Validate and convert delta_orientation (must be float)
            if not isinstance(delta_orient, (int, float)):
                try:
                    delta_orient = float(delta_orient)
                except (ValueError, TypeError):
                    raise ValueError(
                        f"delta_orientation at index {i} must be numeric, got {type(delta_orient)}: {delta_orient}"
                    )
            delta_orient = float(delta_orient)
            
            # Store as list (JSON-compatible format for C++)
            processed.append([state_str, delta_len, delta_orient])
        else:
            raise ValueError(
                f"State at index {i} must be either a string or a 3-element tuple/list, "
                f"got {type(state)}: {state}"
            )
    
    return processed

def update_json(new_data):
    data = default_values.copy()

    def update_nested(data, new_data):
        for key, value in new_data.items():
            if isinstance(value, dict) and key in data and isinstance(data[key], dict):
                update_nested(data[key], value)
            elif key.endswith('_deg'):
                rad_key = key[:-4] + '_rad'
                data[rad_key] = np.deg2rad(value)
            else:
                data[key] = value

    update_nested(data, new_data)
    return data


def update_data_with_file(data, file_data):
    if file_data is None:
        return data
    for key, value in file_data.items():
        if isinstance(file_data[key], dict):
            if key not in data or not isinstance(data[key], dict):
                # If the key is not in data or is not a dict, initialize it
                data[key] = {}
            data[key] = update_data_with_file(copy.deepcopy(data[key]), file_data[key])
        elif key.endswith('_deg'):
            rad_key = key[:-4] + '_rad'
            data[rad_key] = np.deg2rad(value)
        else:
            data[key] = value
                
    return data
def env_yaml_to_dict(yaml_file_path):
    with open(yaml_file_path, 'r') as file:
        config = yaml.safe_load(file)
    return config
def robot_cofig_yaml_to_dict(yaml_file_path):
    with open(yaml_file_path, 'r') as file:
        config = yaml.safe_load(file)
    return config
def initialize_for_experiment(robot_config_path, env_config_path):
    
    data = {}
    
    robot_config = robot_cofig_yaml_to_dict(robot_config_path)
    env_config = env_yaml_to_dict(env_config_path)
    data["robot"] = {}
    data["environment"] = {}
    data['robot']["number_of_links"] = robot_config["joints_number"]
    data["robot"]["base_position"] = robot_config["base_position"]
    # Calculate angle from base orientation vector
    base_orientation_vector = robot_config["base_orientation"]

    # Convert quaternion to angle (assuming quaternion is [x, y, z, w])
    quaternion = base_orientation_vector
    # For 2D rotation from quaternion, extract yaw angle
    data["robot"]["base_orientation"] = [1, 0, 0]  # Assuming rotation around z-axis only

    data["robot"]["bent_link_angle_rad"] = robot_config["bend_angle_const"]
    data["robot"]["l_dyn"] = robot_config["dyn_length"]
    data["robot"]["l_stat"] = robot_config["zeta_b"]
    data["robot"]["r_min"] = robot_config["ri"]
    data["robot"]["r_max"] = robot_config["ro"]
    data["robot"]["actuator_bend_delta"] = robot_config["bend_actuator_offset"]
    data["robot"]["simplified_actuator"]= True
    data["robot"]["actuator_actuation_length"]= 5*( data["robot"]["l_stat"] - data["robot"]["l_dyn"])

    data["environment"]["borders"] =[0,0,0,0]
    data["environment"]["borders"][0] = env_config["bounds"]['z'][0]
    data["environment"]["borders"][1] = env_config["bounds"]['z'][1]
    data["environment"]["borders"][2] = env_config["bounds"]['x'][0]
    data["environment"]["borders"][3] = env_config["bounds"]['x'][1]
    data["environment"]["obstacles"] = []
    all_obstacles = []
    if "obstacles" in env_config:
        for env_config_obstacle in env_config["obstacles"]:
            v1 = env_config_obstacle["vertices"][0]
            v2 = env_config_obstacle["vertices"][1]
            vertices = [np.array([v1[1], v1[0]]).flatten(),
                        np.array([v2[1], v1[0]]).flatten(),
                        np.array([v2[1], v2[0]]).flatten(),
                        np.array([v1[1], v2[0]]).flatten()]
            all_obstacles.append({"type": "Polygon", "vertices": vertices})
    data["environment"]["obstacles"] = all_obstacles
    # data["robot"].update(robot_config)
    # data["environment"].update(env_config)
    data["goal"] = {}
    if "goal" in env_config:
        data["goal"].update(env_config["goal"])
    else:
        data["goal"].update({"position": [data["robot"]["l_stat"]*data['robot']["number_of_links"], 0, 0], "orientation_rad": 0, "tolerance_radius": 26, "orientation_tolerance_rad": 1.0})
    data["run_parameters"] = {}
    data["run_parameters"]["planner"] = "Astar"
    data["goal"]["tolerance_radius"] = (data["robot"]["l_stat"]+data["robot"]["l_dyn"])*2
    data["goal"]["orientation_tolerance_rad"] = data["robot"]["bent_link_angle_rad"]*4
    data["robot"]["scale"] = 1

    return load_json_with_defaults(Data=data)
def load_json_with_defaults(file_path=None , Data=None):
    """
    Load a JSON file and return its contents as a dictionary.
    If a key is missing, it will use the explicitly defined default values.

    :param file_path: Path to the JSON file.
    :return: A dictionary with the JSON data and default values for missing keys.
    """

    data = copy.deepcopy(default_values)  # Start with default values

    if file_path and os.path.exists(file_path):
        with open(file_path, 'r') as file:
            Data = json.load(file)

    
    
    data = update_data_with_file(data, Data)

    # Process initial_state if present
    if "robot" in data and "initial_state" in data["robot"]:
        try:
            data["robot"]["initial_state"] = _process_initial_state(data["robot"]["initial_state"])
        except ValueError as e:
            print(f"Warning: Error processing initial_state: {e}")
            print("Using default (all contracted)")
            data["robot"]["initial_state"] = None

    # Scale parameter is now handled directly in MSR_Parameters
    # No need to modify the loaded data here - scale will be applied during geometry computation
    return data
