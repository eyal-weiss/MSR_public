"""
Simple tool to validate a solution path for collisions.

Usage:
    python tests/validate_solution_path.py <scenario_file> <actions_string>

Example:
    python tests/validate_solution_path.py tests/Benchmark_Scenarios/Benchmark_3.json "MF,MF,MF,MF,MF,MF,MF,MF,MF,MF,MF,MF,MF,O,B,MF,B,MF,B"
"""

import sys
import os

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from python_code.InputFileHandler import load_json_with_defaults
from python_code.Algorithms.Robots import MSR_Kinematic_Model, Actions_MSR
from python_code.Algorithms.collision_detection import MSR_Collision_Detection
from python_code.Environment.Environment import Environment


def parse_actions(actions_string):
    """Parse action string like 'MF,MF,O,B' into action enums."""
    action_map = {
        "B": Actions_MSR.B,
        "E": Actions_MSR.E,
        "C": Actions_MSR.C,
        "O": Actions_MSR.O,
        "MF": Actions_MSR.MF,
        "MB": Actions_MSR.MB
    }

    action_strings = [a.strip() for a in actions_string.split(',')]
    actions = []
    for a_str in action_strings:
        if a_str in action_map:
            actions.append(action_map[a_str])
        else:
            print(f"WARNING: Unknown action '{a_str}'")

    return actions


def validate_path(scenario_file, actions_string):
    """Validate a path given as action sequence."""

    # Load scenario
    config = load_json_with_defaults(scenario_file)
    num_links = config['robot']['number_of_links']

    # Initialize robot at start
    initial_state = ["C"] * num_links
    robot = MSR_Kinematic_Model(
        initial_state=initial_state,
        num_links=num_links
    )

    # Initialize collision detector (using Python/SAT)
    env = Environment(config)
    clearance = config.get('environment', {}).get('clearance', 5)
    collision_detector = MSR_Collision_Detection(env.obstacles, env.borders, clearance)

    # Parse actions
    actions = parse_actions(actions_string)

    print(f"Validating path with {len(actions)} actions")
    print(f"Scenario: {os.path.basename(scenario_file)}")
    print(f"Number of links: {num_links}")
    print(f"Actions: {actions_string}")
    print("=" * 70)

    # Execute path and check each state
    collision_states = []
    all_states = [robot.get_link_states()]

    # Check initial state
    if collision_detector(robot):
        _, position, _ = robot.forward_kinematics()
        print(f"State 0 (INITIAL): ❌ COLLISION - {robot.get_link_states()}")
        collision_states.append((0, robot.get_link_states(), position))
    else:
        print(f"State 0 (INITIAL): ✓ OK")

    # Execute actions
    for i, action in enumerate(actions):
        # Try to apply action
        valid_actions = robot.get_valid_actions()

        if action not in valid_actions:
            print(f"\nERROR: Action {i+1} ({action.name}) is not valid at this state!")
            print(f"  Current state: {robot.get_link_states()}")
            print(f"  Valid actions: {[a.name for a in valid_actions]}")
            break

        success = robot.do_action(action)

        if not success:
            print(f"\nERROR: Failed to apply action {i+1} ({action.name})")
            break

        # Check collision
        current_state = robot.get_link_states()
        all_states.append(current_state)

        if collision_detector(robot):
            _, position, _ = robot.forward_kinematics()
            print(f"State {i+1} (after {action.name}): ❌ COLLISION")
            print(f"  State: {current_state}")
            print(f"  End position: {position}")
            collision_states.append((i+1, current_state, position))
        else:
            _, position, _ = robot.forward_kinematics()
            print(f"State {i+1} (after {action.name}): ✓ OK - {position}")

    # Summary
    print("\n" + "=" * 70)
    print("SUMMARY")
    print("=" * 70)
    print(f"Total states checked: {len(all_states)}")
    print(f"States in collision: {len(collision_states)}")

    if len(collision_states) == 0:
        print("\n✓ PATH IS VALID - No collisions detected!")
    else:
        print(f"\n❌ PATH IS INVALID - {len(collision_states)} collision(s) detected!")
        print("\nCollision details:")
        for state_idx, state, position in collision_states:
            print(f"  State {state_idx}: {state}")
            print(f"    Position: [{position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f}]")

    return len(collision_states) == 0


if __name__ == "__main__":
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)

    scenario_file = sys.argv[1]
    actions_string = sys.argv[2]

    if not os.path.exists(scenario_file):
        print(f"ERROR: Scenario file not found: {scenario_file}")
        sys.exit(1)

    valid = validate_path(scenario_file, actions_string)
    sys.exit(0 if valid else 1)
