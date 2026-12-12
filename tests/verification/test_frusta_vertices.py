"""
Frusta Vertices Verification Test

Compares frusta vertices between Python and C++ implementations to verify:
1. Identical vertex positions for the same link configurations
2. Correct geometry generation for all link states (E, BR, BL, C)
3. Consistent scaling behavior with different scale parameters
4. Proper vertex ordering and coordinate systems

This test specifically targets the geometric differences that may cause
collision detection mismatches, particularly for bent-right (BR) links.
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
TOLERANCE = 1e-6  # Numerical tolerance for vertex comparisons


def get_all_possible_link_states():
    """
    Get all possible link states from the robot model.

    Returns:
        list: List of possible link state strings
    """
    return ["C", "E", "BR", "BL"]


def generate_test_configurations(num_configs, num_links, seed=RANDOM_SEED):
    """
    Generate test configurations for frusta vertices testing.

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

    # Single BR link at different positions (critical for debugging BR issues)
    for i in range(min(5, num_links)):
        config = ["C"] * num_links
        config[i] = "BR"
        configurations.append(config)

    # Single BL link at different positions (for comparison with BR)
    for i in range(min(5, num_links)):
        config = ["C"] * num_links
        config[i] = "BL"
        configurations.append(config)

    # Mixed patterns
    configurations.append(["E" if i % 2 == 0 else "C" for i in range(num_links)])
    configurations.append(["BR" if i % 3 == 0 else "BL" if i % 3 == 1 else "E" for i in range(num_links)])
    pattern = ["BR", "BL", "E", "C"]
    extended_pattern = (pattern * (num_links // 4 + 1))[:num_links]
    configurations.append(extended_pattern)

    # Random configurations
    remaining = max(0, num_configs - len(configurations))
    for _ in range(remaining):
        config = [rng.choice(base_states) for _ in range(num_links)]
        configurations.append(config)

    return configurations[:num_configs]


def run_cpp_frusta_vertices(link_states, scale=1.0, scenario_file=None):
    """
    Run C++ frusta vertices extraction.

    Args:
        link_states: List of link states
        scale: Scale parameter
        scenario_file: Path to scenario file (optional)

    Returns:
        tuple: (dict of link_id -> vertices_array) or None on error
    """
    try:
        bin_path = find_and_compile_cpp_binary('frusta_vertices_test')
        states_arg = ' '.join(link_states)

        # Create temp file for JSON output
        tmp = tempfile.NamedTemporaryFile(prefix='frusta_out_', suffix='.json', delete=False)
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

            # Parse vertices for each link
            link_vertices = {}
            for link_data in data.get('links', []):
                link_id = link_data['link_id']
                vertices = np.array(link_data['vertices'])  # Shape: (N, 3)
                link_vertices[link_id] = vertices

            return link_vertices, None

        finally:
            if os.path.exists(tmp_path):
                os.unlink(tmp_path)

    except Exception as e:
        return None, str(e)


def run_python_frusta_vertices(link_states, config, scale=1.0):
    """
    Run Python frusta vertices extraction.

    Args:
        link_states: List of link states (for base number of links)
        config: Robot configuration
        scale: Scale parameter

    Returns:
        dict: link_id -> vertices_array (N x 3)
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

    # Update forward kinematics to ensure vertices are computed
    robot.update()

    # Extract vertices for each link
    link_vertices = {}
    for link in robot.links:
        link_id = link.link_id
        vertices = link.get_vertices()  # Returns numpy array
        link_vertices[link_id] = np.array(vertices)

    return link_vertices


def compare_vertices(py_vertices, cpp_vertices, tolerance=TOLERANCE):
    """
    Compare Python and C++ vertices for all links.

    Args:
        py_vertices: Dict of link_id -> vertices from Python
        cpp_vertices: Dict of link_id -> vertices from C++
        tolerance: Numerical tolerance for comparison

    Returns:
        tuple: (passed, error_message, details_dict)
    """
    # Check that we have the same links
    py_links = set(py_vertices.keys())
    cpp_links = set(cpp_vertices.keys())

    if py_links != cpp_links:
        return False, f"Link ID mismatch: Python={py_links}, C++={cpp_links}", {}

    details = {}
    max_diff_overall = 0.0
    failing_links = []

    for link_id in sorted(py_links):
        py_verts = py_vertices[link_id]
        cpp_verts = cpp_vertices[link_id]

        # Check shape
        if py_verts.shape != cpp_verts.shape:
            details[link_id] = {
                'passed': False,
                'error': f"Shape mismatch: {py_verts.shape} vs {cpp_verts.shape}"
            }
            failing_links.append(link_id)
            continue

        # Compute differences
        diff = py_verts - cpp_verts
        max_diff = np.max(np.abs(diff))
        mean_diff = np.mean(np.abs(diff))
        
        max_diff_overall = max(max_diff_overall, max_diff)

        passed = max_diff <= tolerance

        details[link_id] = {
            'passed': passed,
            'max_diff': float(max_diff),
            'mean_diff': float(mean_diff),
            'shape': py_verts.shape
        }

        if not passed:
            failing_links.append(link_id)
            details[link_id]['py_sample'] = py_verts[0].tolist()  # First vertex
            details[link_id]['cpp_sample'] = cpp_verts[0].tolist()

    if failing_links:
        msg = f"Vertices mismatch for {len(failing_links)} links (max_diff={max_diff_overall:.2e}): {failing_links[:5]}"
        return False, msg, details
    else:
        msg = f"All {len(py_links)} links match (max_diff={max_diff_overall:.2e})"
        return True, msg, details


def run_frusta_vertices_test(
    scenario_file: str,
    num_configs: int = DEFAULT_NUM_CONFIGURATIONS,
    scales: list = None,
    output_dir: str = None,
    verbose: bool = False
):
    """
    Run frusta vertices verification test.

    Args:
        scenario_file: Path to scenario JSON file
        num_configs: Number of configurations to test
        scales: List of scale values to test
        output_dir: Optional output directory for results
        verbose: Print detailed information for each test
    """
    if scales is None:
        scales = DEFAULT_SCALE_VALUES

    # Initialize test framework
    framework = TestFramework("frusta_vertices", "verification", output_dir=output_dir)

    # Load configuration
    config = load_json_with_defaults(scenario_file)
    num_links = config['robot']['number_of_links']

    # Generate test configurations
    configurations = generate_test_configurations(num_configs, num_links)

    # Store test results
    test_cases = []
    test_num = 1

    print(f"Running Frusta Vertices Verification Test")
    print(f"=" * 60)
    print(f"Number of configurations: {num_configs}")
    print(f"Number of links: {num_links}")
    print(f"Scale values: {scales}")
    print(f"=" * 60)

    # Test each configuration with each scale
    for config_idx, link_states in enumerate(configurations):
        for scale in scales:
            # Create readable state summary (first 5 links)
            state_summary = ','.join(link_states[:5])
            if len(link_states) > 5:
                state_summary += "..."
            
            test_info = f"Config {config_idx+1} [{state_summary}], Scale {scale}"
            test_config_data = {
                'config_idx': config_idx,
                'link_states': link_states,
                'scale': scale
            }

            try:
                # Run Python vertices extraction
                py_vertices = run_python_frusta_vertices(link_states, config, scale)

                # Scale link states for C++ (same logic as Python)
                from python_code.Algorithms.Robots import MSR_Parameters
                scaled_num_links = int(config['robot']['number_of_links'] * scale)
                
                if len(link_states) < scaled_num_links:
                    # Need more states - repeat the pattern
                    scaled_link_states = (link_states * ((scaled_num_links // len(link_states)) + 1))[:scaled_num_links]
                else:
                    # Need fewer states - truncate
                    scaled_link_states = link_states[:scaled_num_links]

                # Run C++ vertices extraction with scaled states
                cpp_vertices, error = run_cpp_frusta_vertices(scaled_link_states, scale, scenario_file)

                if cpp_vertices is None:
                    test_case = create_verification_test_case(
                        test_num, test_info, False, f"C++ execution failed: {error}",
                        test_config=test_config_data
                    )
                else:
                    # Compare results
                    passed, msg, details = compare_vertices(py_vertices, cpp_vertices)
                    
                    if verbose and not passed:
                        print(f"\n  Test {test_num} FAILED: {test_info}")
                        print(f"    {msg}")
                        for link_id, detail in details.items():
                            if not detail.get('passed', True):
                                print(f"    Link {link_id}: {detail}")

                    test_case = create_verification_test_case(
                        test_num, test_info, passed, msg,
                        test_config=test_config_data
                    )

            except Exception as e:
                test_case = create_verification_test_case(
                    test_num, test_info, False, "", error=e,
                    test_config=test_config_data
                )

            test_cases.append(test_case)
            test_num += 1

    # Special test: Focus on BR configurations (since they're causing issues)
    print("\nTesting BR-specific configurations...")
    br_configs = [
        (["BR"] * num_links, "All BR"),
        (["BR", "C", "C", "C"] + ["C"] * (num_links - 4), "First BR"),
        (["C", "BR", "C", "C"] + ["C"] * (num_links - 4), "Second BR"),
        (["BR", "BR", "C", "C"] + ["C"] * (num_links - 4), "First two BR"),
    ]

    for link_states, desc in br_configs:
        for scale in scales:
            test_info = f"BR Test: {desc}, Scale {scale}"
            test_config_data = {
                'description': desc,
                'link_states': link_states,
                'scale': scale
            }

            try:
                py_vertices = run_python_frusta_vertices(link_states, config, scale)
                
                # Scale link states for C++ (same logic as Python)
                scaled_num_links = int(config['robot']['number_of_links'] * scale)
                
                if len(link_states) < scaled_num_links:
                    # Need more states - repeat the pattern
                    scaled_link_states = (link_states * ((scaled_num_links // len(link_states)) + 1))[:scaled_num_links]
                else:
                    # Need fewer states - truncate
                    scaled_link_states = link_states[:scaled_num_links]
                
                cpp_vertices, error = run_cpp_frusta_vertices(scaled_link_states, scale, scenario_file)

                if cpp_vertices is None:
                    test_case = create_verification_test_case(
                        test_num, test_info, False, f"C++ execution failed: {error}",
                        test_config=test_config_data
                    )
                else:
                    passed, msg, details = compare_vertices(py_vertices, cpp_vertices)
                    
                    if verbose:
                        status = "✓" if passed else "✗"
                        print(f"  {status} {desc}: {msg}")

                    test_case = create_verification_test_case(
                        test_num, test_info, passed, msg,
                        test_config=test_config_data
                    )

            except Exception as e:
                test_case = create_verification_test_case(
                    test_num, test_info, False, "", error=e,
                    test_config=test_config_data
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
    parser = argparse.ArgumentParser(description="Frusta Vertices Verification Test")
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
    parser.add_argument(
        "--verbose",
        action='store_true',
        help="Print detailed information for each failing test"
    )

    args = parser.parse_args()

    success = run_frusta_vertices_test(
        args.scenario,
        args.num_configs,
        args.scales,
        args.output_dir,
        args.verbose
    )

    sys.exit(0 if success else 1)
