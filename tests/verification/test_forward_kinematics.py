"""
Forward Kinematics Verification Test

Compares forward kinematics between Python and C++ implementations to verify:
1. Identical results for the same configurations
2. Consistent caching behavior with sequential calls
3. Correct scaling behavior with different scale parameters
"""

import sys
import os
import argparse
import numpy as np
import subprocess
import json
import tempfile

# Add paths
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

from python_code.InputFileHandler import load_json_with_defaults
from python_code.Algorithms.Robots import MSR_Kinematic_Model, MSR_Parameters
from tests.test_framework import (
    TestFramework,
    create_verification_test_case,
    VerificationTestCase
)
from tests.utilities import find_and_compile_cpp_binary

# ============================================================================
# TEST CONFIGURATION - Magic Numbers
# ============================================================================
DEFAULT_NUM_CONFIGURATIONS = 10000  # Number of random configurations to test
DEFAULT_SCALE_VALUES = [0.5, 1.0, 2.0]  # Scale factors to test
RANDOM_SEED = 41  # Random seed for reproducibility
TOLERANCE = 1e-6  # Numerical tolerance for comparisons


def get_all_possible_link_states():
    """
    Get all possible link states from the robot model.

    Returns:
        list: List of possible link state strings
    """
    return ["C", "E", "BR", "BL"]


def generate_test_configurations(num_configs, num_links, seed=RANDOM_SEED):
    """
    Generate test configurations for FK testing.

    Args:
        num_configs: Number of configurations to generate
        num_links: Number of links in robot
        seed: Random seed for reproducibility

    Returns:
        List of configurations (each configuration is a list of link states)
    """
    rng = np.random.default_rng(seed)
    base_states = get_all_possible_link_states()

    configurations = []

    # Deterministic patterns - one for each possible state
    for state in base_states:
        configurations.append([state] * num_links)

    # Alternating patterns
    configurations.append(["E" if i % 2 == 0 else "C" for i in range(num_links)])
    configurations.append(["BR" if i % 3 == 0 else "BL" if i % 3 == 1 else "E" for i in range(num_links)])

    # Random configurations
    remaining = max(0, num_configs - len(configurations))
    for _ in range(remaining):
        config = [rng.choice(base_states) for _ in range(num_links)]
        configurations.append(config)

    return configurations[:num_configs]


def run_cpp_forward_kinematics(link_states, scale=1.0, scenario_file=None):
    """
    Run C++ forward kinematics test.

    Args:
        link_states: List of link states
        scale: Scale parameter
        scenario_file: Path to scenario file (optional)

    Returns:
        tuple: (end_position, orientation, all_positions) or None on error
    """
    try:
        bin_path = find_and_compile_cpp_binary('forward_kinematics_test')
        states_arg = ' '.join(link_states)

        # Create temp file for JSON output
        tmp = tempfile.NamedTemporaryFile(prefix='fk_out_', suffix='.json', delete=False)
        tmp_path = tmp.name
        tmp.close()

        try:
            # Run C++ binary with scale parameter
            cmd = [bin_path, states_arg, '--output', tmp_path, '--scale', str(scale)]
            if scenario_file:
                cmd.extend(['--scenario', scenario_file])
            result = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                timeout=10
            )

            if result.returncode != 0:
                return None, f"C++ binary failed: {result.stderr}"

            # Read output
            with open(tmp_path, 'r') as f:
                data = json.load(f)

            end_pos = np.array(data.get('end_position', [0, 0, 0]))
            orientation = np.array(data.get('orientation', [1, 0, 0]))
            all_positions = np.array(data.get('all_positions', []))

            return (end_pos, orientation, all_positions), None

        finally:
            if os.path.exists(tmp_path):
                os.unlink(tmp_path)

    except Exception as e:
        return None, str(e)


def run_python_forward_kinematics(link_states, config, scale=1.0):
    """
    Run Python forward kinematics.

    Args:
        link_states: List of link states (for base number of links)
        config: Robot configuration
        scale: Scale parameter

    Returns:
        tuple: (end_position, orientation, all_positions)
    """
    # Update scale in config
    config['robot']['scale'] = scale

    # Initialize robot (this will scale the number of links internally)
    robot = MSR_Kinematic_Model(
        initial_base_position=config['robot']['base_position'],
        number_of_links=config['robot']['number_of_links'],
        ldyn=config['robot']['l_dyn'],
        lstat=config['robot']['l_stat'],
        rmax=config['robot']['r_max'],
        rmin=config['robot']['r_min'],
        bent_link_angle=config['robot']['bent_link_angle_rad'],
        scale=scale
    )

    # Scale the link states to match the scaled number of links
    # If scale < 1: truncate to fewer links
    # If scale > 1: repeat pattern to match more links
    from python_code.Algorithms.Robots import MSR_Parameters
    scaled_num_links = MSR_Parameters.number_of_links
    
    if len(link_states) < scaled_num_links:
        # Need more states - repeat the pattern
        scaled_link_states = (link_states * ((scaled_num_links // len(link_states)) + 1))[:scaled_num_links]
    else:
        # Need fewer states - truncate
        scaled_link_states = link_states[:scaled_num_links]

    # Set link states
    robot.set_link_states(scaled_link_states)

    # Run forward kinematics
    end_pos, transform, all_positions = robot.forward_kinematics()

    # Extract orientation from transform
    orientation = np.array([transform[0][0], transform[1][0], 0])

    return end_pos, orientation, all_positions


def compare_fk_results(py_result, cpp_result, tolerance=TOLERANCE):
    """
    Compare Python and C++ FK results.

    Args:
        py_result: Python FK result tuple
        cpp_result: C++ FK result tuple
        tolerance: Numerical tolerance for comparison

    Returns:
        tuple: (passed, error_message)
    """
    py_end, py_orient, py_all = py_result
    cpp_end, cpp_orient, cpp_all = cpp_result

    # Compare end positions
    end_diff = np.linalg.norm(py_end - cpp_end)
    if end_diff > tolerance:
        return False, f"End position mismatch: diff={end_diff:.2e}"

    # Compare orientations
    orient_diff = np.linalg.norm(py_orient - cpp_orient)
    if orient_diff > tolerance:
        return False, f"Orientation mismatch: diff={orient_diff:.2e}"

    # Compare all positions
    if py_all.shape != cpp_all.shape:
        return False, f"Position array shape mismatch: {py_all.shape} vs {cpp_all.shape}"

    pos_diff = np.max(np.linalg.norm(py_all - cpp_all, axis=1))
    if pos_diff > tolerance:
        return False, f"Position array mismatch: max_diff={pos_diff:.2e}"

    return True, "Results match within tolerance"


def run_forward_kinematics_test(
    scenario_file: str,
    num_configs: int = DEFAULT_NUM_CONFIGURATIONS,
    scales: list = None,
    output_dir: str = None
):
    """
    Run forward kinematics verification test.

    Args:
        scenario_file: Path to scenario JSON file
        num_configs: Number of configurations to test
        scales: List of scale values to test
        output_dir: Optional output directory for results
    """
    if scales is None:
        scales = DEFAULT_SCALE_VALUES

    # Initialize test framework
    framework = TestFramework("forward_kinematics", "verification", output_dir=output_dir)

    # Load configuration
    config = load_json_with_defaults(scenario_file)
    num_links = config['robot']['number_of_links']

    # Generate test configurations
    configurations = generate_test_configurations(num_configs, num_links)

    # Store test results
    test_cases = []
    test_num = 1

    print(f"Running Forward Kinematics Verification Test")
    print(f"=" * 60)
    print(f"Number of configurations: {num_configs}")
    print(f"Number of links: {num_links}")
    print(f"Scale values: {scales}")
    print(f"=" * 60)

    # Test each configuration with each scale
    for config_idx, link_states in enumerate(configurations):
        for scale in scales:
            test_info = f"Config {config_idx+1}, Scale {scale}"

            try:
                # Run Python FK
                py_result = run_python_forward_kinematics(link_states, config, scale)

                # Run C++ FK
                cpp_result, error = run_cpp_forward_kinematics(link_states, scale, scenario_file)

                if cpp_result is None:
                    test_case = create_verification_test_case(
                        test_num, test_info, False, f"C++ execution failed: {error}"
                    )
                else:
                    # Compare results
                    passed, msg = compare_fk_results(py_result, cpp_result)
                    test_case = create_verification_test_case(
                        test_num, test_info, passed, msg
                    )

            except Exception as e:
                test_case = create_verification_test_case(
                    test_num, test_info, False, "", error=e
                )

            test_cases.append(test_case)
            test_num += 1

    # Test caching behavior (sequential calls)
    print("\nTesting caching behavior...")
    test_config = configurations[0]

    for scale in scales:
        test_info = f"Cache test, Scale {scale}"

        try:
            # First call
            py_result1 = run_python_forward_kinematics(test_config, config, scale)
            cpp_result1, _ = run_cpp_forward_kinematics(test_config, scale, scenario_file)

            # Second call (should use cache)
            py_result2 = run_python_forward_kinematics(test_config, config, scale)
            cpp_result2, _ = run_cpp_forward_kinematics(test_config, scale, scenario_file)

            # Compare first and second calls
            passed1, msg1 = compare_fk_results(py_result1, py_result2)
            passed2, msg2 = compare_fk_results(cpp_result1, cpp_result2) if cpp_result1 and cpp_result2 else (False, "C++ error")

            if passed1 and passed2:
                test_case = create_verification_test_case(
                    test_num, test_info, True, "Caching consistent"
                )
            else:
                test_case = create_verification_test_case(
                    test_num, test_info, False, f"Caching inconsistent: PY:{msg1}, CPP:{msg2}"
                )

        except Exception as e:
            test_case = create_verification_test_case(
                test_num, test_info, False, "", error=e
            )

        test_cases.append(test_case)
        test_num += 1

    # Save results
    csv_path = framework.save_verification_results(test_cases)

    # Save metadata
    framework.save_test_metadata({
        "scenario_file": scenario_file,
        "num_configs": num_configs,
        "num_links": num_links,
        "scales_tested": scales,
        "total_tests": len(test_cases)
    })

    # Print summary
    passed = sum(1 for case in test_cases if case.result.value == "PASS")
    total = len(test_cases)
    print(f"\n{'='*60}")
    print(f"Test Summary: {passed}/{total} passed ({passed/total*100:.1f}%)")
    print(f"Results saved to: {csv_path}")
    print(f"{'='*60}")

    return passed == total


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Forward Kinematics Verification Test")
    parser.add_argument(
        "--scenario",
        type=str,
        default="Scenarios/test1.json",
        help="Path to scenario JSON file"
    )
    parser.add_argument(
        "--num-configs",
        type=int,
        default=DEFAULT_NUM_CONFIGURATIONS,
        help=f"Number of configurations to test (default: {DEFAULT_NUM_CONFIGURATIONS})"
    )
    parser.add_argument(
        "--scales",
        type=float,
        nargs='+',
        default=DEFAULT_SCALE_VALUES,
        help=f"Scale values to test (default: {DEFAULT_SCALE_VALUES})"
    )
    parser.add_argument(
        "--output-dir",
        type=str,
        default=None,
        help="Output directory for test results (default: auto-generated timestamped folder)"
    )

    args = parser.parse_args()

    success = run_forward_kinematics_test(
        args.scenario,
        args.num_configs,
        args.scales,
        args.output_dir
    )

    sys.exit(0 if success else 1)
