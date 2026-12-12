"""
Generate random robot configurations for collision detection testing.
This script creates a file with thousands of random configurations that can be
used by both Python and C++ test implementations.
"""
import json
import random
import os
import sys

# Add the project root to sys.path for absolute imports
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

def generate_random_configurations(num_links, num_configs, seed=42):
    """
    Generate random robot configurations.

    Args:
        num_links: Number of links in the robot
        num_configs: Number of configurations to generate
        seed: Random seed for reproducibility

    Returns:
        List of configurations, where each configuration is a list of link states
    """
    random.seed(seed)

    # Possible states for each link
    states = ["C", "E", "BL", "BR"]

    configurations = []

    for i in range(num_configs):
        # Generate a random configuration
        config = [random.choice(states) for _ in range(num_links)]
        configurations.append(config)

    return configurations


def save_configurations_to_file(configurations, output_file):
    """
    Save configurations to a JSON file.

    Args:
        configurations: List of configurations
        output_file: Path to output file
    """
    data = {
        "num_configs": len(configurations),
        "num_links": len(configurations[0]) if configurations else 0,
        "configurations": configurations
    }

    with open(output_file, 'w') as f:
        json.dump(data, f, indent=2)

    print(f"Generated {len(configurations)} configurations")
    print(f"Saved to: {output_file}")


if __name__ == "__main__":
    workspace_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '../..'))

    # Default parameters
    num_configs = 1000
    num_links = 30  # Default number of links
    seed = 42
    output_file = os.path.join(os.path.dirname(__file__), "test_configurations.json")

    # Parse command line arguments
    if len(sys.argv) > 1:
        num_configs = int(sys.argv[1])
    if len(sys.argv) > 2:
        num_links = int(sys.argv[2])
    if len(sys.argv) > 3:
        seed = int(sys.argv[3])
    if len(sys.argv) > 4:
        output_file = sys.argv[4]

    print("=" * 80)
    print("Random Configuration Generator")
    print("=" * 80)
    print(f"Number of configurations: {num_configs}")
    print(f"Number of links per config: {num_links}")
    print(f"Random seed: {seed}")
    print(f"Output file: {output_file}")
    print("=" * 80)

    # Generate configurations
    configurations = generate_random_configurations(num_links, num_configs, seed)

    # Save to file
    save_configurations_to_file(configurations, output_file)

    print("\nDone!")
