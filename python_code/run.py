
# Motion planning script with flexible command line arguments
# Supports 0-4 optional inputs: scenario_folder, scenario_file, collision_grid_dir, output_file_dir

# Set matplotlib to non-interactive backend to prevent blocking
import matplotlib
matplotlib.use('Agg')  # Use non-interactive backend

# Support both relative and absolute imports
try:
    from .InputFileHandler import load_json_with_defaults
    from .Algorithms.MotionPlanningManager import MotionPlanningManager as MP
    from .msr_logger import msr_logger
except ImportError:
    # If relative imports fail, try absolute imports
    from python_code.InputFileHandler import load_json_with_defaults
    from python_code.Algorithms.MotionPlanningManager import MotionPlanningManager as MP
    from python_code.msr_logger import msr_logger

import os
import sys
import pickle
import argparse

def parse_arguments():
    parser = argparse.ArgumentParser(description="Motion planning script with optional inputs")
    parser.add_argument("scenario_folder", nargs="?", default=None, help="Scenario folder path")
    parser.add_argument("scenario_file", nargs="?", default=None, help="Scenario file path")
    parser.add_argument("collision_grid_dir", nargs="?", default=None, help="Collision grid directory path")
    parser.add_argument("output_file_dir", nargs="?", default=None, help="Output file directory path")
    parser.add_argument("--debug", action="store_true", help="Enable debug mode with pdb breakpoint")

    return parser.parse_args()


def main():
    # === SET BREAKPOINT HERE ===
    # You can set a breakpoint on the next line to debug from the very start

    # Parse command line arguments
    args = parse_arguments()

    # Check if debug mode is enabled
    debug_mode = args.debug
    if debug_mode:
        print("\n=== DEBUG MODE ENABLED ===")
        print("Attempting to attach debugger...")

        # Try to attach debugger if not already attached
        try:
            # Check if we're already in a debugger
            if not sys.gettrace():
                # Try debugpy (VS Code debugger)
                try:
                    import debugpy
                    if not debugpy.is_client_connected():
                        print("Starting debugpy server on port 5678...")
                        debugpy.listen(5678)
                        print("Waiting for debugger to attach...")
                        print("In VS Code: Run 'Python: Attach' debug configuration")
                        debugpy.wait_for_client()
                        print("Debugger attached successfully!")
                except ImportError:
                    print("debugpy not available, trying pdb...")
                    # Fall back to pdb
                    import pdb
                    print("Starting pdb debugger...")
                    print("Use 'n' to step, 'c' to continue, 'p var' to print")
                    pdb.set_trace()
            else:
                print("Debugger already attached!")
        except Exception as e:
            print(f"Could not attach debugger: {e}")
            print("You can still set breakpoints manually in your IDE")

        print("==========================\n")

    # Store inputs in variables (None if not provided)
    scenario_folder = args.scenario_folder
    scenario_file = args.scenario_file
    collision_grid_dir = args.collision_grid_dir
    output_file_dir = args.output_file_dir

    # Display what was provided
    print(f"Scenario folder: {scenario_folder}")
    print(f"Scenario file: {scenario_file}")
    print(f"Collision grid directory: {collision_grid_dir}")
    print(f"Output file directory: {output_file_dir}")

    # Determine scenario file path
    if scenario_file and scenario_folder:
        scenario_path = os.path.join(scenario_folder, scenario_file)
    elif scenario_file:
        scenario_path = scenario_file
    elif scenario_folder:
        # If only folder provided, look for JSON files in the folder
        json_files = [f for f in os.listdir(scenario_folder) if f.endswith('.json')]
        if not json_files:
            print(f"Error: No JSON files found in {scenario_folder}")
            sys.exit(1)
        scenario_path = os.path.join(scenario_folder, json_files[0])
        print(f"Using scenario file: {json_files[0]}")
    else:
        # Default behavior: look for Scenarios folder relative to script
        default_scenarios_folder = os.path.join(os.path.dirname(__file__), "Scenarios")
        if os.path.exists(default_scenarios_folder):
            json_files = [f for f in os.listdir(default_scenarios_folder) if f.endswith('.json')]
            if json_files:
                scenario_path = os.path.join(default_scenarios_folder, json_files[0])
                print(f"No arguments provided. Using default scenario: {json_files[0]} from {default_scenarios_folder}")
            else:
                print(f"Error: No JSON files found in default scenarios folder: {default_scenarios_folder}")
                sys.exit(1)
        else:
            print(f"Error: No arguments provided and default scenarios folder not found: {default_scenarios_folder}")
            print("Please provide either scenario_folder or scenario_file as arguments")
            sys.exit(1)

    # Verify scenario file exists
    if not os.path.exists(scenario_path):
        print(f"Error: Scenario file not found at {scenario_path}")
        sys.exit(1)

    # Load scenario configuration using InputFileHandler
    print(f"Loading scenario configuration from: {scenario_path}")
    scenario_config = load_json_with_defaults(scenario_path)

    # Load collision grid if provided
    collision_grid = None
    if collision_grid_dir and os.path.exists(collision_grid_dir):
        print(f"Loading collision grid from: {collision_grid_dir}")
        with open(collision_grid_dir, 'rb') as f:
            collision_grid = pickle.load(f)

    # Initialize Motion Planning Manager
    scenario_name = os.path.splitext(os.path.basename(scenario_path))[0]
    motion_planner = MP(input_file= scenario_config,output_file_dir=output_file_dir)

    print(f"Motion planner initialized successfully for scenario: {scenario_name}")
    run_params = scenario_config.get("run_parameters", {})

    UseCPP = run_params.get("use_cpp", False)

    # Preprocess environment with collision grid
    if not UseCPP:
        motion_planner.preprocess_environment(collision_grid)

    # Initialize logger visualizer
    msr_logger.initialize_visualizer(motion_planner.environment)

    # Save collision grid if it wasn't provided
    if collision_grid is None:
        if output_file_dir:
            collision_grid = motion_planner.save_environment("Collision_Grid", output_file_dir)
            print(f"Collision grid saved to: {output_file_dir}")
        elif scenario_folder:
            collision_grid = motion_planner.save_environment("Collision_Grid", scenario_folder)
            print(f"Collision grid saved to: {scenario_folder}")

    # Solve the motion planning problem
    # In debug mode, you can set a breakpoint on the next line or anywhere above
    if debug_mode:
        print("About to solve motion planning problem...")
        print("Available objects: motion_planner, scenario_config, collision_grid")
    print("Solving motion planning problem...")
    # cpp_executable = run_params.get("cpp_executable_path", None)  # Optional: use pre-built executable

    if UseCPP:
        motion_planner.solve_with_cpp(scenario_config)  # Passes scenario config internally
    else:
        motion_planner.solve()
    motion_planner.print_results()

    # Determine output directory
    if output_file_dir:
        results_dir = output_file_dir
    else:
        # Default to results folder relative to script location
        results_dir = os.path.join(os.path.dirname(__file__), "results", scenario_name)

    # Create results directory if it doesn't exist
    os.makedirs(results_dir, exist_ok=True)
    print(f"Results will be saved to: {results_dir}")

    # Check configuration from run_parameters (as defined in InputFileHandler)
    run_params = scenario_config.get("run_parameters", {})
    should_save_path = run_params.get("save_path", True)
    should_create_gif = run_params.get("save_animation", False)

    # Create and save GIF if requested
    if should_create_gif:
        print("Creating path visualization GIF...")
        motion_planner.visualize_path_and_save_as_GIF()

    # Export results if requested
    if should_save_path:
        print("Exporting results...")
        results_file = motion_planner.export_results()
        if results_file:
            # Move results to the specified directory if not already there
            if not results_file.startswith(results_dir):
                import shutil
                new_results_path = os.path.join(results_dir, os.path.basename(results_file))
                shutil.move(results_file, new_results_path)
                print(f"Results saved to: {new_results_path}")
            else:
                print(f"Results saved to: {results_file}")

    return motion_planner


if __name__ == "__main__":
    main()
