"""
Python wrapper for C++ motion planner.

This module provides a simple interface to compile and call the C++ motion planner
and parse its results back into Python format.
"""

# Flag to enable/disable ROS dynamic model service
# Set to True when ROS dynamic model is available
USE_ROS_DYNAMIC_MODEL = False

# Flag to remove gmon.out after its gprof data has been parsed.
# Off by default: gmon.out is looked up in the current working directory, which
# may hold a profile that this wrapper did not create.
REMOVE_GMON_AFTER_PARSE = False

import subprocess
import json
import os
import glob
from typing import Dict, Optional
from python_code.msr_logger import base_logger

# Define workspace directory (parent of python_code/)
WORKSPACE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# C++ source directory relative to workspace
CPP_DIR = os.path.join(WORKSPACE_DIR, "cpp_code")


class CPPMotionPlanner:
    """Wrapper class for C++ motion planner."""

    def __init__(self, enable_profiling=False, profiler_type='perf', force_compile=False, use_ros_dynamics=False):
        """Initialize C++ motion planner wrapper.

        Args:
            enable_profiling: If True, compile with profiling enabled
            profiler_type: Type of profiler to use ('perf', 'callgrind', 'gprof', 'all')
                          - 'perf': Linux perf (sampling-based, low overhead, sees everything)
                          - 'callgrind': Valgrind callgrind (detailed call graph, cache analysis)
                          - 'gprof': GNU gprof (function-level profiling)
                          - 'all': Run all available profilers
            force_compile: If True, always compile. If False, use existing executable if available
            use_ros_dynamics: If True, use ROS dynamic model service (when available)
        """
        self.cpp_dir = CPP_DIR
        self.main_cpp = os.path.join(self.cpp_dir, 'src', 'main.cpp')
        self.build_dir = os.path.join(self.cpp_dir, 'build')
        self.enable_profiling = enable_profiling
        self.profiler_type = profiler_type if enable_profiling else None
        self.force_compile = force_compile
        self.use_ros_dynamics = use_ros_dynamics and USE_ROS_DYNAMIC_MODEL
        
        # Initialize ROS interface if needed (placeholder for future ROS integration)
        self.ros_interface = None
        if self.use_ros_dynamics:
            self._initialize_ros_interface()
        
        # Initialize Python kinematic model for placeholder dynamics
        self._robot_model = None
        self._scenario_config = None

        # Use same executable for both profiling and non-profiling
        # Profiling is controlled by running the executable with perf, not a different binary
        self.executable = os.path.join(self.build_dir, 'examples', 'msr_main')

        # Create build directory if it doesn't exist
        os.makedirs(self.build_dir, exist_ok=True)

        # Check which profilers are available
        self.available_profilers = self._check_available_profilers()
    
    def _initialize_ros_interface(self):
        """Initialize ROS interface for dynamic model service.
        
        When ROS dynamic model is available, this will:
        1. Import MP_Interface
        2. Create MPAlgo instance
        3. Verify dynamic model service is available
        """
        try:
            if USE_ROS_DYNAMIC_MODEL:
                # Import MP_Interface for ROS dynamic model integration
                from MP_Interface import MPAlgo
                self.ros_interface = MPAlgo()
                
                # Check if ROS dynamic model service is available
                if hasattr(self.ros_interface, 'ros_dynamic_model_available'):
                    if self.ros_interface.ros_dynamic_model_available:
                        base_logger.info("ROS dynamic model service is available")
                    else:
                        base_logger.warning("ROS dynamic model service not available")
                        self.use_ros_dynamics = False
                        self.ros_interface = None
                else:
                    base_logger.warning("MP_Interface does not have ROS service")
                    self.use_ros_dynamics = False
                    self.ros_interface = None
            else:
                base_logger.info("USE_ROS_DYNAMIC_MODEL is False, using kinematic model fallback")
                self.use_ros_dynamics = False
                self.ros_interface = None
                
        except Exception as e:
            base_logger.warning(f"Failed to initialize ROS interface: {e}")
            base_logger.warning("Falling back to Python kinematic model")
            self.use_ros_dynamics = False
            self.ros_interface = None

    def _check_available_profilers(self) -> Dict[str, bool]:
        """Check which profiling tools are available on the system."""
        available = {}
        
        # Check for perf
        try:
            result = subprocess.run(['perf', '--version'], capture_output=True, timeout=2)
            if result.returncode == 0:
                # Check if perf has necessary permissions
                perf_test = subprocess.run(['perf', 'stat', '--', 'echo', 'test'], 
                                          capture_output=True, timeout=5)
                if perf_test.returncode == 0:
                    available['perf'] = True
                    available['perf_permission'] = True
                else:
                    available['perf'] = True
                    available['perf_permission'] = False
                    if self.enable_profiling and self.profiler_type == 'perf':
                        base_logger.warning("⚠ perf is installed but lacks permissions")
                        base_logger.info("To enable perf, run: sudo sysctl -w kernel.perf_event_paranoid=-1")
            else:
                available['perf'] = False
                available['perf_permission'] = False
        except (FileNotFoundError, subprocess.TimeoutExpired):
            available['perf'] = False
            available['perf_permission'] = False
        
        # Check for valgrind/callgrind
        try:
            result = subprocess.run(['valgrind', '--version'], capture_output=True, timeout=2)
            available['callgrind'] = result.returncode == 0
        except (FileNotFoundError, subprocess.TimeoutExpired):
            available['callgrind'] = False
        
        # gprof is available if we have g++
        try:
            result = subprocess.run(['g++', '--version'], capture_output=True, timeout=2)
            available['gprof'] = result.returncode == 0
        except (FileNotFoundError, subprocess.TimeoutExpired):
            available['gprof'] = False
        
        if self.enable_profiling:
            usable = [k for k, v in available.items() if v and k != 'perf_permission']
            if available.get('perf') and not available.get('perf_permission'):
                usable = [p for p in usable if p != 'perf']
                usable.append('perf (needs permission)')
            base_logger.info(f"Available profilers: {usable}")
        
        return available
        
        # Check which profilers are available
        self.available_profilers = self._check_available_profilers()

    def solve(self, scenario_config, timeout: Optional[int] = None) -> Dict:
        """
        Solve motion planning problem using C++ planner.

        Args:
            scenario_config: Dictionary or JSON string containing scenario configuration.
            timeout: Optional timeout in seconds for the solver.

        Returns:
            Dictionary containing:
                - 'actions': List of action strings
                - 'states': List of state configurations
                - 'path': List of robot configurations (end effector positions)
                - 'cost': Total path cost
                - 'nodes_expanded': Number of nodes expanded
                - 'success': Whether solution was found
                - 'time': Solution time in seconds
        """
        # Convert to JSON string if dict
        if isinstance(scenario_config, dict):
            self._scenario_config = scenario_config
            json_str = json.dumps(scenario_config, indent=2)
        else:
            json_str = scenario_config
            try:
                self._scenario_config = json.loads(json_str)
            except:
                self._scenario_config = None

        # Check if compilation is needed
        needs_compile = self.force_compile or not os.path.exists(self.executable)

        if needs_compile:
            # Compile C++ code
            if not self._compile():
                return self._error_result("Compilation failed")
        else:
            base_logger.info(f"Using existing C++ executable: {self.executable}")

        # Run the compiled executable
        return self._run_planner(json_str, timeout)

    def _compile(self) -> bool:
        """
        Compile C++ source code using CMake.

        Returns:
            True if compilation successful, False otherwise
        """
        try:
            base_logger.info("Compiling C++ motion planner using CMake...")

            # Create build directory if it doesn't exist
            os.makedirs(self.build_dir, exist_ok=True)

            # Check if CMake is configured (CMakeCache.txt exists)
            cmake_cache = os.path.join(self.build_dir, 'CMakeCache.txt')
            if not os.path.exists(cmake_cache):
                base_logger.info("Configuring CMake...")
                # Run CMake configuration
                cmake_config = subprocess.run(
                    ['cmake', '..'],
                    cwd=self.build_dir,
                    capture_output=True,
                    text=True
                )

                if cmake_config.returncode != 0:
                    base_logger.error(f"CMake configuration failed:\n{cmake_config.stderr}")
                    return False

                base_logger.info("CMake configuration complete")
            else:
                base_logger.info("CMake already configured")

            # Build the msr_main target
            if self.force_compile:
                base_logger.info("Force recompiling msr_main executable (clean build)...")
            else:
                base_logger.info("Building msr_main executable...")

            # Determine number of parallel jobs
            try:
                import multiprocessing
                num_jobs = multiprocessing.cpu_count()
            except:
                num_jobs = 4

            # Build command - add --clean-first if force_compile is set
            build_cmd = ['cmake', '--build', '.', '--target', 'msr_main']
            if self.force_compile:
                build_cmd.append('--clean-first')
            build_cmd.extend(['--', f'-j{num_jobs}'])

            # Add profiling flags via CMake if needed
            if self.enable_profiling:
                base_logger.info(f"Note: Profiling enabled ({self.profiler_type})")
                base_logger.warning("Profiling with CMake build requires manual CMAKE_CXX_FLAGS configuration")
                # For profiling, you may need to reconfigure CMake with flags
                # This is a limitation - profiling works better with the shell script

            build_result = subprocess.run(
                build_cmd,
                cwd=self.build_dir,
                capture_output=True,
                text=True
            )

            if build_result.returncode != 0:
                base_logger.error(f"Build failed:\n{build_result.stderr}")
                return False

            # Verify executable was created
            if not os.path.exists(self.executable):
                base_logger.error(f"Executable not found at expected location: {self.executable}")
                return False

            base_logger.success(f"Compilation successful: {self.executable}")
            return True

        except Exception as e:
            base_logger.error(f"Compilation error: {e}")
            return False

    def _handle_dynamics_query(self, link_states: str, actuator_link: str,
                               actuator_oriented_right: str, action_str: str) -> str:
        """
        Handle a dynamics query from C++ code.

        This method receives the current robot state and an action, and returns
        the resulting state after applying the action.
        
        If USE_ROS_DYNAMIC_MODEL is True and ROS interface is available:
            Calls ROS service: srv/DynModel with (initial_state, actuation_pose)
            Returns the dynamic model's computed next state
        
        Otherwise (current implementation):
            Uses Python kinematic model as placeholder
            Applies action using MSR_Kinematic_Model.do_action()

        Args:
            link_states: Comma-separated link states (e.g., "E:0:0.0,BR:5:1.5,C:0:0.0")
            actuator_link: Current actuator link position (integer as string)
            actuator_oriented_right: Actuator orientation ("1" = right, "0" = left)
            action_str: Action string (e.g., "B", "E", "C", "O", "MF", "MB")

        Returns:
            Pipe-delimited response: <link_states>|<actuator_link>|<actuator_oriented_right>
        """
        if self.use_ros_dynamics and self.ros_interface is not None:
            # Use MP_Interface to call ROS dynamic model service
            # The service will either use ROS (if available) or fallback to kinematic model
            try:
                # Parse current state into format expected by MP_Interface
                state_list = []
                for state_str in link_states.split(','):
                    parts = state_str.split(':')
                    if len(parts) > 0:
                        state_list.append(parts[0])  # Get state letter (E, BR, BL, C)
                
                initial_state = {
                    'link_states': state_list,
                    'actuator_link': int(actuator_link),
                    'actuator_oriented_right': (actuator_oriented_right == "1")
                }
                
                # Call dynamic model through MP_Interface
                result_state = self.ros_interface.call_dynamic_model(initial_state, action_str)
                
                # Format response for C++
                formatted_states = []
                for state in result_state['link_states']:
                    formatted_states.append(f"{state}:0:0.0")
                
                formatted_link_states = ",".join(formatted_states)
                new_actuator_link = str(result_state['actuator_link'])
                new_oriented_right = "1" if result_state['actuator_oriented_right'] else "0"
                
                response = f"{formatted_link_states}|{new_actuator_link}|{new_oriented_right}"
                return response
                
            except Exception as e:
                base_logger.error(f"[Dynamics] MP_Interface call failed: {e}", color='RED')
                base_logger.warning("[Dynamics] Falling back to direct kinematic model", color='YELLOW')
        
        # Use Python kinematic model as placeholder
        return self._handle_dynamics_with_kinematic_model(link_states, actuator_link, actuator_oriented_right, action_str)
    
    def _handle_dynamics_with_kinematic_model(self, link_states: str, actuator_link: str,
                                              actuator_oriented_right: str, action_str: str) -> str:
        """
        Handle dynamics query using Python kinematic model as placeholder.
        
        This simulates what the ROS dynamic model service would do:
        1. Parse current state (including deltas if present)
        2. Apply action using kinematic model
        3. Add random noise (deltas) to simulate dynamic behavior
        4. Return resulting state with deltas
        
        Args:
            link_states: Comma-separated link states, format: "E:delta_len:delta_ori,BR:delta_len:delta_ori,..."
            actuator_link: Current actuator link position
            actuator_oriented_right: Actuator orientation
            action_str: Action string
            
        Returns:
            Pipe-delimited response with new state including deltas
        """
        try:
            # Import here to avoid circular dependencies
            from python_code.Algorithms.Robots import MSR_Kinematic_Model, Actions_MSR, MSR_Parameters
            import random
            
            # Parse link states (format: "E:delta_length:delta_orientation,BR:5.0:0.05,C:0:0")
            # Each state can have deltas for continuous values
            state_list = []
            for state_str in link_states.split(','):
                parts = state_str.split(':')
                if len(parts) >= 3:
                    # Full format with deltas
                    state_letter = parts[0]
                    delta_length = float(parts[1])
                    delta_orientation = float(parts[2])
                    state_list.append((state_letter, delta_length, delta_orientation))
                elif len(parts) > 0:
                    # Legacy format - just state letter, no deltas
                    state_list.append((parts[0], 0.0, 0.0))
            
            # Create robot with current state WITHOUT reinitializing MSR_Parameters
            # Use isCopy mode to avoid calling MSR_Parameters.initialize()
            # which would overwrite the global parameters set by MotionPlanningManager
            num_links = len(state_list) if state_list else 5
            
            # Create robot as a copy (bypasses parameter initialization)
            robot = MSR_Kinematic_Model(isCopy=True)
            
            # Manually set up the robot structure
            from python_code.Algorithms.Robots import Links, SimpleActuator
            robot.links = Links(number_of_links=num_links)
            robot.actuator = SimpleActuator()
            
            # Set link states
            robot.set_link_states(state_list)
            
            # Set actuator state
            robot.actuator.current_link = int(actuator_link)
            robot.actuator.is_oriented_right = (actuator_oriented_right == "1")
            robot.actuator.is_oriented_left = not robot.actuator.is_oriented_right
            
            # Map action string to Actions_MSR enum
            action_map = {
                "B": Actions_MSR.B,
                "E": Actions_MSR.E,
                "C": Actions_MSR.C,
                "O": Actions_MSR.O,
                "MF": Actions_MSR.MF,
                "MB": Actions_MSR.MB
            }
            
            if action_str in action_map:
                action = action_map[action_str]
                # Apply action
                success = robot.do_action(action)
                
                if success:
                    # Get resulting state with full information
                    new_link_states = robot.get_link_states()  # Returns list of tuples (state, delta_len, delta_ori)
                    new_actuator_link = str(robot.actuator.current_link)
                    new_oriented_right = "1" if robot.actuator.is_oriented_right else "0"
                    
                    # Add random noise (deltas) to simulate dynamic behavior
                    # Noise magnitude is relative to MSR parameters
                    formatted_states = []
                    
                    # Calculate maximum allowed deltas
                    # Length delta: at most half the extended link length
                    # Orientation delta: at most half the bent angle
                    max_delta_len = MSR_Parameters.extended_link_length / 10.0
                    max_delta_ori = MSR_Parameters.bent_link_angle*100 / 1.0
                    
                    noise_level = 5  # 10% noise level
                    for state_tuple in new_link_states:
                        state_letter = state_tuple[0] if isinstance(state_tuple, tuple) else state_tuple
                        existing_delta_len = state_tuple[1] if isinstance(state_tuple, tuple) and len(state_tuple) > 1 else 0.0
                        existing_delta_ori = state_tuple[2] if isinstance(state_tuple, tuple) and len(state_tuple) > 2 else 0.0
                        
                        # Accumulate noise on top of existing deltas
                        # Length noise: ±1% of ldyn per step
                        noise_delta_len = existing_delta_len + random.uniform(-noise_level * MSR_Parameters.ldyn, noise_level * MSR_Parameters.ldyn)
                        
                        # Orientation noise: ±1% of bent angle per step
                        noise_delta_ori = existing_delta_ori + random.uniform(-noise_level * MSR_Parameters.bent_link_angle, noise_level * MSR_Parameters.bent_link_angle)
                        
                        # Clamp accumulated deltas to reasonable bounds
                        # Length delta: at most ±10% of extended link length
                        max_delta_len = 0.1 * MSR_Parameters.extended_link_length
                        noise_delta_len = max(-max_delta_len, min(max_delta_len, noise_delta_len))
                        
                        # Orientation delta: at most ±10% of bent angle
                        max_delta_ori = 0.1 * MSR_Parameters.bent_link_angle
                        noise_delta_ori = max(-max_delta_ori, min(max_delta_ori, noise_delta_ori))
                        
                        # Format: state:delta_length:delta_orientation
                        formatted_states.append(f"{state_letter}:{noise_delta_len:.4f}:{noise_delta_ori:.6f}")
                    
                    formatted_link_states = ",".join(formatted_states)
                    response = f"{formatted_link_states}|{new_actuator_link}|{new_oriented_right}"
                    return response
            
            # If action failed or not recognized, return original state
            base_logger.warning(f"[Dynamics] Action {action_str} failed or not recognized, returning original state",
                              color='YELLOW')
            response = f"{link_states}|{actuator_link}|{actuator_oriented_right}"
            return response
            
        except Exception as e:
            base_logger.error(f"[Dynamics] Error in kinematic model: {e}", color='RED')
            # Return original state on error
            response = f"{link_states}|{actuator_link}|{actuator_oriented_right}"
            return response

    def _handle_state_query(self) -> str:
        """
        Handle a state query from C++ code.

        This method returns the current robot state maintained by Python.
        
        If ROS interface is available:
            Returns current state from ROS dynamic model
        Otherwise:
            Returns default initial state

        Returns:
            Pipe-delimited response: <link_states>|<actuator_link>|<actuator_oriented_right>
        """
        base_logger.info(f"[State Query] Returning initial state", color='YELLOW')
        
        if self.use_ros_dynamics and self.ros_interface is not None:
            # Get initial state from MP_Interface
            try:
                num_links = 30
                if self._scenario_config is not None:
                    num_links = self._scenario_config.get('robot', {}).get('number_of_links', 30)
                
                initial_state = self.ros_interface.get_initial_state(num_links)
                
                # Format for C++
                formatted_states = []
                for state in initial_state['link_states']:
                    formatted_states.append(f"{state}:0:0.0")
                
                formatted_link_states = ",".join(formatted_states)
                actuator_link = str(initial_state['actuator_link'])
                oriented_right = "1" if initial_state['actuator_oriented_right'] else "0"
                
                response = f"{formatted_link_states}|{actuator_link}|{oriented_right}"
                base_logger.info(f"[State Response] Sent initial state from MP_Interface ({num_links} links)", color='YELLOW')
                return response
                
            except Exception as e:
                base_logger.warning(f"[State Query] MP_Interface failed: {e}, using default", color='YELLOW')
        
        # Return default contracted state
        num_links = 30  # Default number of links
        if self._scenario_config is not None:
            num_links = self._scenario_config.get('robot', {}).get('number_of_links', 30)
        
        default_link_states = ",".join(["C:0:0.0"] * num_links)
        default_actuator_link = "0"
        default_oriented_right = "1"

        response = f"{default_link_states}|{default_actuator_link}|{default_oriented_right}"
        base_logger.info(f"[State Response] Sent initial state ({num_links} links)", color='YELLOW')
        return response

    def _run_planner(self, json_str: str, timeout: Optional[int] = None) -> Dict:
        """
        Run the compiled C++ planner executable.

        Args:
            json_str: JSON configuration string
            timeout: Optional timeout in seconds

        Returns:
            Dictionary with solution data
        """
        import time

        try:
            base_logger.info("Running C++ motion planner...")

            # Start timing for wall-clock execution time
            start_time = time.time()

            # Determine command based on profiler type
            if self.enable_profiling and self.profiler_type == 'perf' and self.available_profilers.get('perf'):
                # Check if we already know perf doesn't have permissions
                if not self.available_profilers.get('perf_permission', False):
                    base_logger.warning("⚠ perf profiler lacks permissions (already checked)")
                    base_logger.warning("Run: sudo sysctl -w kernel.perf_event_paranoid=-1")
                    base_logger.warning("Falling back to gprof profiler...")
                    cmd = [self.executable]
                    self.profiler_type = 'gprof'
                else:
                    # Run with perf
                    profiling_output = os.path.join(self.build_dir, 'perf.data')
                    cmd = ['perf', 'record', '-g', '--call-graph=dwarf', '-o', profiling_output, '--', self.executable]
                    base_logger.info("Running with perf profiler...")
            elif self.enable_profiling and self.profiler_type == 'callgrind' and self.available_profilers.get('callgrind'):
                # Run with valgrind/callgrind
                profiling_output = os.path.join(self.build_dir, 'callgrind.out')
                cmd = ['valgrind', '--tool=callgrind', f'--callgrind-out-file={profiling_output}', self.executable]
                base_logger.info("Running with callgrind profiler...")
            else:
                # Run normally (gprof will generate gmon.out automatically if compiled with -pg)
                cmd = [self.executable]
                if self.enable_profiling and self.profiler_type in ['gprof', 'all']:
                    base_logger.info("Running with gprof profiler...")

            # Set up environment with library paths
            env = os.environ.copy()
            ld_library_path = env.get('LD_LIBRARY_PATH', '')
            if ld_library_path:
                env['LD_LIBRARY_PATH'] = f"/usr/local/lib:{ld_library_path}"
            else:
                env['LD_LIBRARY_PATH'] = "/usr/local/lib"

            # Run the compiled program with JSON as stdin
            process = subprocess.Popen(
                cmd,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                universal_newlines=True,
                env=env
            )

            # Store process reference for external termination (e.g., GUI stop button)
            self.process = process

            # Send JSON to stdin with EOF marker
            process.stdin.write(json_str)
            process.stdin.write("\n__EOF__\n")  # Special marker to signal end of JSON
            process.stdin.flush()  # Don't close stdin yet - we may need it for dynamics queries

            # Read output line by line and handle dynamics queries
            output_lines = []
            base_logger.info("=== C++ Planner Output ===", color='CYAN')

            for line in iter(process.stdout.readline, ''):
                line = line.rstrip()
                if line:
                    # Check for state query (no parameters)
                    if line.startswith("DYNAMICS_QUERY_STATE:"):
                        # Handle state query - no parsing needed
                        result_state = self._handle_state_query()
                        # Send response back to C++
                        process.stdin.write(result_state + '\n')
                        process.stdin.flush()
                        base_logger.info(f"[State Response] Sent", color='YELLOW')
                    # Check for dynamics query (with state and action)
                    elif line.startswith("DYNAMICS_QUERY:"):
                        # Parse query: DYNAMICS_QUERY: <link_states>|<actuator_link>|<actuator_oriented_right>|<action>
                        parts = line.split(":", 1)
                        if len(parts) == 2:
                            query_data = parts[1].strip()
                            # Split by pipe delimiter
                            query_parts = query_data.split("|")
                            if len(query_parts) == 4:
                                link_states, actuator_link, actuator_oriented_right, action_str = query_parts
                                # Handle the query and get result
                                result_state = self._handle_dynamics_query(
                                    link_states, actuator_link, actuator_oriented_right, action_str
                                )
                                # Send response back to C++
                                process.stdin.write(result_state + '\n')
                                process.stdin.flush()
                            else:
                                base_logger.warning(f"Malformed dynamics query (expected 4 parts, got {len(query_parts)}): {line}")
                    else:
                        # Regular output line
                        self._log_cpp_line(line)
                        output_lines.append(line + '\n')

            # Close stdin now that we're done reading
            process.stdin.close()

            returncode = process.wait(timeout=timeout)
            output = ''.join(output_lines)

            base_logger.info("=== End C++ Planner Output ===", color='CYAN')
            base_logger.info(f"C++ process finished with return code: {returncode}")

            # Calculate wall-clock execution time (do this for both success and failure)
            end_time = time.time()
            wall_clock_time = end_time - start_time

            # Parse C++ output (works for both success and failure cases)
            result = self._parse_cpp_output(output)

            # Store wall-clock execution time for profiling conversion
            # Use wall-clock time if C++ didn't report its own time
            if result.get('time', 0.0) == 0.0:
                result['time'] = wall_clock_time
            self._last_execution_time = result['time']

            # If process failed, add error message but keep all parsed metrics
            if returncode != 0:
                result['error'] = f"Process failed with return code {returncode}"
                # Ensure success is marked as False
                result['success'] = False

            return result

        except Exception as e:
            base_logger.error(f"Runtime error: {e}")
            return self._error_result(str(e))

    def _parse_cpp_output(self, output: str) -> Dict:
        """
        Parse C++ planner output.

        Args:
            output: Standard output from C++ planner.

        Returns:
            Dictionary with parsed solution data.
        """
        lines = output.strip().split('\n')

        solution_data = {
            'success': False,
            'actions': [],
            'states': [],
            'path': [],
            'cost': float('inf'),
            'nodes_expanded': 0,
            'time': 0.0,
            'memory_mb': 0.0,
            'parsed_config': {}
        }

        # Look for structured result block
        in_result_block = False
        for line in lines:
            line = line.strip()

            if "=== RESULT ===" in line:
                in_result_block = True
                continue

            if "=== END RESULT ===" in line:
                in_result_block = False
                continue

            if in_result_block:
                if line.startswith("success:"):
                    solution_data['success'] = line.split(':')[1].strip().lower() == 'true'
                elif line.startswith("config:"):
                    # Parse compact config string: key=value pairs separated by semicolons
                    config_str = line.split(':', 1)[1].strip()
                    parsed_config = {}
                    for pair in config_str.split(';'):
                        if '=' in pair:
                            key, value = pair.split('=', 1)
                            key = key.strip()
                            value = value.strip()
                            # Parse value type
                            if value.lower() == 'true':
                                parsed_config[key] = True
                            elif value.lower() == 'false':
                                parsed_config[key] = False
                            elif value.startswith('[') and value.endswith(']'):
                                # Parse array
                                array_str = value[1:-1]
                                parsed_config[key] = [float(x.strip()) for x in array_str.split(',')]
                            else:
                                # Try to parse as number, fallback to string
                                try:
                                    if '.' in value:
                                        parsed_config[key] = float(value)
                                    else:
                                        parsed_config[key] = int(value)
                                except ValueError:
                                    parsed_config[key] = value
                    solution_data['parsed_config'] = parsed_config
                elif line.startswith("actions:"):
                    actions_str = line.split(':', 1)[1].strip()
                    if actions_str:
                        # Check if actions contain tuples (indicated by parentheses)
                        # If so, split by pipe '|', otherwise split by comma
                        if '(' in actions_str and ')' in actions_str:
                            solution_data['actions'] = actions_str.split('|')
                        else:
                            solution_data['actions'] = actions_str.split(',')
                elif line.startswith("states:"):
                    states_str = line.split(':', 1)[1].strip()
                    if states_str:
                        # States are pipe-delimited compact state strings
                        # Each state is in format: "E:0:0.0,BR:5:1.5,C:0:0.0"
                        solution_data['states'] = states_str.split('|')
                elif line.startswith("roadmap_path:"):
                    # Roadmap path: pipe-delimited poses in format "x,y,z,ox,oy,oz"
                    path_str = line.split(':', 1)[1].strip()
                    if path_str:
                        poses = []
                        for pose_str in path_str.split('|'):
                            coords = [float(x) for x in pose_str.split(',')]
                            poses.append({
                                'position': coords[0:3],
                                'orientation': coords[3:6]
                            })
                        solution_data['roadmap_path'] = poses
                elif line.startswith("roadmap_nodes:"):
                    # All roadmap nodes: pipe-delimited poses in format "x,y,z,ox,oy,oz"
                    nodes_str = line.split(':', 1)[1].strip()
                    if nodes_str:
                        nodes = []
                        for node_str in nodes_str.split('|'):
                            coords = [float(x) for x in node_str.split(',')]
                            nodes.append({
                                'position': coords[0:3],
                                'orientation': coords[3:6]
                            })
                        solution_data['roadmap_nodes'] = nodes
                elif line.startswith("roadmap_edges:"):
                    # Roadmap edges: pipe-delimited pairs in format "idx1,idx2"
                    edges_str = line.split(':', 1)[1].strip()
                    if edges_str:
                        edges = []
                        for edge_str in edges_str.split('|'):
                            indices = [int(x) for x in edge_str.split(',')]
                            if len(indices) == 2:
                                edges.append(indices)
                        solution_data['roadmap_edges'] = edges
                elif line.startswith("cost:"):
                    try:
                        solution_data['cost'] = float(line.split(':')[1].strip())
                    except (IndexError, ValueError):
                        pass
                elif line.startswith("num_actions:"):
                    try:
                        solution_data['num_actions'] = int(line.split(':')[1].strip())
                    except (IndexError, ValueError):
                        pass
                elif line.startswith("nodes_expanded:"):
                    try:
                        solution_data['nodes_expanded'] = int(line.split(':')[1].strip())
                    except (IndexError, ValueError):
                        pass
                elif line.startswith("memory_mb:"):
                    try:
                        solution_data['memory_mb'] = float(line.split(':')[1].strip())
                    except (IndexError, ValueError):
                        pass
                elif line.startswith("roadmap_cost:"):
                    try:
                        solution_data['roadmap_cost'] = float(line.split(':')[1].strip())
                    except (IndexError, ValueError):
                        pass
                elif line.startswith("roadmap_nodes_expanded:"):
                    try:
                        solution_data['roadmap_nodes_expanded'] = int(line.split(':')[1].strip())
                    except (IndexError, ValueError):
                        pass
                elif line.startswith("roadmap_time_sec:"):
                    try:
                        solution_data['roadmap_time_sec'] = float(line.split(':')[1].strip())
                    except (IndexError, ValueError):
                        pass
                elif line.startswith("msr_planning_time_sec:"):
                    try:
                        solution_data['msr_planning_time_sec'] = float(line.split(':')[1].strip())
                    except (IndexError, ValueError):
                        pass
                elif line.startswith("validation_test:"):
                    try:
                        val_str = line.split(':')[1].strip()
                        if val_str.lower() == 'true':
                            solution_data['validation_test'] = True
                        elif val_str.lower() == 'false':
                            solution_data['validation_test'] = False
                        else:  # NaN or any other value
                            solution_data['validation_test'] = None
                    except (IndexError, ValueError):
                        solution_data['validation_test'] = None

        # Calculate total time from roadmap_time + planning_time
        roadmap_time = solution_data.get('roadmap_time_sec', 0.0)
        planning_time = solution_data.get('msr_planning_time_sec', 0.0)
        solution_data['time'] = roadmap_time + planning_time

        return solution_data

    def _log_cpp_line(self, line: str):
        """
        Route C++ output to appropriate logger method based on content.

        Args:
            line: Line of output from C++ program
        """
        line_lower = line.lower()

        # Check for specific message types
        if 'error' in line_lower or 'failed' in line_lower:
            base_logger.error(f"[C++] {line}")
        elif 'warning' in line_lower:
            base_logger.warning(f"[C++] {line}")
        elif 'success' in line_lower or ('found' in line_lower and 'solution' in line_lower):
            base_logger.success(f"[C++] {line}")
        elif 'expanded' in line_lower and 'nodes' in line_lower:
            base_logger.progress(f"[C++] {line}")
        elif line.startswith('[POP]') or line.startswith('==='):
            # Debug output
            base_logger.info(f"[C++] {line}", color='PURPLE')
        else:
            # Default to info
            base_logger.info(f"[C++] {line}")

    def _error_result(self, error_msg: str) -> Dict:
        """
        Create an error result dictionary.

        Args:
            error_msg: Error message

        Returns:
            Dictionary with error information
        """
        return {
            'success': False,
            'error': error_msg,
            'actions': [],
            'states': [],
            'path': [],
            'cost': float('inf'),
            'nodes_expanded': 0,
            'time': 0.0,
            'parsed_config': {}
        }

    def get_profiling_data(self) -> Dict:
        """
        Parse profiling output and extract comprehensive profiling data.
        Automatically uses the appropriate parser based on profiler_type.

        Returns:
            Dictionary containing profiling information with function-level data
        """
        if not self.enable_profiling:
            return {'error': 'Profiling was not enabled'}

        profiling_results = {}
        
        # If 'all' profiler type, try all available profilers
        if self.profiler_type == 'all':
            if self.available_profilers.get('perf'):
                perf_data = self._parse_perf_data()
                if 'error' not in perf_data:
                    profiling_results['perf'] = perf_data
            
            if self.available_profilers.get('callgrind'):
                callgrind_data = self._parse_callgrind_data()
                if 'error' not in callgrind_data:
                    profiling_results['callgrind'] = callgrind_data
            
            if self.available_profilers.get('gprof'):
                gprof_data = self._parse_gprof_data()
                if 'error' not in gprof_data:
                    profiling_results['gprof'] = gprof_data
            
            if not profiling_results:
                return {'error': 'No profiling data could be parsed'}
            
            # Combine results - use perf as primary if available, otherwise callgrind, otherwise gprof
            primary_data = profiling_results.get('perf') or profiling_results.get('callgrind') or profiling_results.get('gprof')
            return {
                **primary_data,
                'all_profilers': profiling_results,
                'profiler_type': 'all'
            }
        
        # Single profiler type
        # Get actual execution time for percentage-to-time conversion
        actual_runtime = getattr(self, '_last_execution_time', 0.0)

        if self.profiler_type == 'perf':
            return self._parse_perf_data(actual_runtime)
        elif self.profiler_type == 'callgrind':
            return self._parse_callgrind_data()
        elif self.profiler_type == 'gprof':
            return self._parse_gprof_data()
        else:
            return {'error': f'Unknown profiler type: {self.profiler_type}'}

    def _parse_perf_data(self, actual_runtime: float = 0.0) -> Dict:
        """
        Parse perf profiling data.

        Args:
            actual_runtime: Actual execution time in seconds (to convert percentages to times)
        """
        perf_data_file = os.path.join(self.build_dir, 'perf.data')

        if not os.path.exists(perf_data_file):
            return {'error': 'perf.data file not found'}

        try:
            base_logger.info("Parsing perf profiling data...")
            base_logger.info("Running perf report (this may take 30-60 seconds for large runs)...")

            # Run perf report to get profiling data
            # --percent-limit 0.1 = only functions using >0.1% of time (much faster parsing)
            perf_cmd = ['perf', 'report', '-i', perf_data_file, '--stdio', '-g', 'none', '--percent-limit', '0.1']
            result = subprocess.run(perf_cmd, capture_output=True, text=True, timeout=120)  # Increased to 2 minutes

            if result.returncode != 0:
                return {'error': f'perf report failed: {result.stderr}'}

            base_logger.info("perf report completed, processing results...")

            # Save raw output
            debug_output_file = os.path.join(self.build_dir, 'perf_report.txt')
            with open(debug_output_file, 'w') as f:
                f.write(result.stdout)
            base_logger.info(f"Saved perf report to: {debug_output_file}")

            # Parse the output
            function_data = []
            lines = result.stdout.split('\n')
            
            in_data_section = False
            for line in lines:
                # Look for the data section (starts after "# Children.*Self.*Command")
                if '# Children' in line and 'Self' in line and 'Command' in line:
                    in_data_section = True
                    continue
                
                if not in_data_section or not line.strip():
                    continue
                
                # Skip comment/separator lines
                if line.strip().startswith('#'):
                    continue
                
                # Skip separator lines with dots
                if set(line.strip()) <= set('. '):
                    continue
                
                # Parse data line format: "  12.34%     0.50%  command  shared_obj  [.] function_name"
                # Split by whitespace, expecting: Children%, Self%, Command, SharedObj, [.]/[k], Symbol
                parts = line.strip().split()
                
                if len(parts) >= 5 and '%' in parts[0]:
                    try:
                        children_pct = float(parts[0].rstrip('%'))
                        self_pct = float(parts[1].rstrip('%'))
                        
                        # Find the symbol - it's after the [.] or [k] marker
                        # The marker could be at index 4 or later depending on whitespace in object name
                        symbol_start_idx = None
                        for i, part in enumerate(parts):
                            if part in ['[.]', '[k]']:
                                symbol_start_idx = i + 1
                                break
                        
                        if symbol_start_idx is None or symbol_start_idx >= len(parts):
                            # No marker found or no symbol after marker
                            continue
                        
                        # Join remaining parts as the function name
                        func_name = ' '.join(parts[symbol_start_idx:])
                        
                        # Clean up function name - remove clutter but keep class::method
                        # Remove (inlined) markers
                        func_name = func_name.replace('(inlined)', '').strip()
                        
                        # Remove template parameters BUT keep the rest of the name
                        # e.g., "AstarPlanner<State>::search" -> "AstarPlanner::search"
                        # We need to remove <...> but keep what comes after
                        while '<' in func_name and '>' in func_name:
                            start = func_name.find('<')
                            end = func_name.find('>', start)
                            if end > start:
                                # Remove the <...> part
                                func_name = func_name[:start] + func_name[end+1:]
                            else:
                                break
                        
                        # Remove return type (everything before the last space before ::)
                        # e.g., "bool AstarAgent::solve" -> "AstarAgent::solve"
                        if '::' in func_name:
                            # Find the last token before ::
                            parts_split = func_name.split()
                            # Look for the part containing ::
                            for i, part in enumerate(parts_split):
                                if '::' in part:
                                    # Take from this part onwards
                                    func_name = ' '.join(parts_split[i:])
                                    break
                        
                        # Remove parameter list (everything after opening parenthesis)
                        # e.g., "AstarAgent::solve(int, bool)" -> "AstarAgent::solve"
                        if '(' in func_name:
                            func_name = func_name.split('(')[0]
                        
                        # Clean up any trailing/leading whitespace
                        func_name = func_name.strip()

                        # Extract shared object name (column 3 in perf report)
                        # This tells us if it's from msr_main (our code) or external libraries
                        shared_object = parts[3] if len(parts) > 3 else ''

                        # Skip if it's a kernel function (we want user code)
                        if shared_object == '[unknown]' and '[k]' in parts:
                            continue

                        # Convert percentages to actual time if we have runtime
                        # Otherwise use percentages directly (backward compatibility)
                        if actual_runtime > 0:
                            total_time = (self_pct / 100.0) * actual_runtime
                            cumul_time = (children_pct / 100.0) * actual_runtime
                        else:
                            total_time = self_pct
                            cumul_time = children_pct

                        function_data.append({
                            'function': func_name,
                            'shared_object': shared_object,  # Add shared object info for filtering
                            'percentage': self_pct,  # Self time percentage
                            'cumulative_percentage': children_pct,  # Children (cumulative) percentage
                            'calls': 0,  # perf doesn't track call counts
                            'total_time': total_time,  # Actual seconds if runtime provided
                            'cumulative_time': cumul_time,  # Actual seconds if runtime provided
                            'time_per_call': 0
                        })
                    except (ValueError, IndexError) as e:
                        continue

            # Sort by cumulative percentage (Children column) - most impactful first
            function_data.sort(key=lambda x: x.get('cumulative_percentage', 0), reverse=True)

            # Normalize percentages relative to the top function
            # This treats the most significant function as 100% and scales everything else
            if function_data:
                max_percentage = function_data[0].get('cumulative_percentage', 100.0)
                if max_percentage > 0:
                    base_logger.info(f"Normalizing percentages relative to top function ({max_percentage}% -> 100%)")

                    for func in function_data:
                        # Scale both self and cumulative percentages
                        original_self_pct = func['percentage']
                        original_cumul_pct = func['cumulative_percentage']

                        # Normalize: new_pct = (old_pct / max_pct) * 100
                        func['percentage'] = (original_self_pct / max_percentage) * 100.0
                        func['cumulative_percentage'] = (original_cumul_pct / max_percentage) * 100.0

                        # Recalculate times based on normalized percentages
                        if actual_runtime > 0:
                            func['total_time'] = (func['percentage'] / 100.0) * actual_runtime
                            func['cumulative_time'] = (func['cumulative_percentage'] / 100.0) * actual_runtime

            base_logger.info(f"Parsed {len(function_data)} functions from perf output")

            return {
                'function_data': function_data,
                'total_functions': len(function_data),
                'raw_output_file': debug_output_file,
                'profiler': 'perf'
            }

        except subprocess.TimeoutExpired:
            return {'error': 'perf report timed out'}
        except Exception as e:
            import traceback
            error_detail = traceback.format_exc()
            base_logger.error(f"Error parsing perf data: {error_detail}")
            return {'error': f'Error parsing perf data: {str(e)}', 'detail': error_detail}

    def _parse_callgrind_data(self) -> Dict:
        """Parse callgrind profiling data with improved parsing for tree output."""
        callgrind_file = os.path.join(self.build_dir, 'callgrind.out')

        if not os.path.exists(callgrind_file):
            return {'error': 'callgrind.out file not found'}

        try:
            base_logger.info("Parsing callgrind profiling data...")

            # Use callgrind_annotate to get flat profile of all functions
            # --context=0: No caller/callee context, just flat list of functions
            # --inclusive=no: Show self time (time spent in function itself)
            # This gives us a simple list similar to perf's output
            annotate_cmd = ['callgrind_annotate', '--context=0', '--inclusive=no', callgrind_file]
            result = subprocess.run(annotate_cmd, capture_output=True, text=True, timeout=180)  # Increased to 3 minutes

            if result.returncode != 0:
                return {'error': f'callgrind_annotate failed: {result.stderr}'}

            # Save raw output
            debug_output_file = os.path.join(self.build_dir, 'callgrind_annotate.txt')
            with open(debug_output_file, 'w') as f:
                f.write(result.stdout)
            base_logger.info(f"Saved callgrind annotation to: {debug_output_file}")

            # Parse the output
            function_data = []
            lines = result.stdout.split('\n')

            in_data_section = False
            total_ir = 0
            msr_main_binary = os.path.join(self.build_dir, 'examples', 'msr_main')

            # First pass: find total IR
            for line in lines:
                if 'PROGRAM TOTALS' in line:
                    # Extract number from line like "15,152,102 (100.0%)  PROGRAM TOTALS"
                    parts = line.split()
                    if parts:
                        try:
                            total_ir = int(parts[0].replace(',', ''))
                        except ValueError:
                            pass
                    break

            # Second pass: parse function data (flat profile format)
            for line in lines:
                # Look for function data section header
                if line.strip().startswith('Ir') and 'file:function' in line:
                    in_data_section = True
                    continue

                if not in_data_section:
                    continue

                # Skip empty lines and separator lines
                if not line.strip() or '---' in line:
                    continue

                # Parse data lines: "ir_count (pct%)  file.cpp:function [binary]"
                # Example: "544,713 ( 3.59%)  ./elf/./elf/dl-lookup.c:do_lookup_x [/usr/lib/...]"
                # Split by whitespace
                parts = line.strip().split()
                if len(parts) >= 3:
                    try:
                        # Extract IR count (first part)
                        ir_count = int(parts[0].replace(',', ''))

                        # Extract percentage (second part is "(" and third is "3.59%)")
                        # Join them and extract the number
                        pct_str = ''.join(parts[1:3]).strip('()%')
                        percentage = float(pct_str)

                        # Extract function info (everything after percentage)
                        location_info = ' '.join(parts[3:])

                        # Extract binary/shared object (in brackets)
                        shared_object = ''
                        if '[' in location_info and ']' in location_info:
                            shared_object_full = location_info[location_info.rfind('[')+1:location_info.rfind(']')]
                            # Get just the filename
                            shared_object = os.path.basename(shared_object_full)
                            # Remove the shared object part from location string
                            location_info = location_info[:location_info.rfind('[')].strip()

                        # Extract function name (after last colon)
                        if ':' in location_info:
                            func_name = location_info.split(':', 1)[1].strip()
                        else:
                            func_name = location_info

                        # Clean up function name
                        # Remove template parameters
                        while '<' in func_name and '>' in func_name:
                            start = func_name.find('<')
                            end = func_name.find('>', start)
                            if end > start:
                                func_name = func_name[:start] + func_name[end+1:]
                            else:
                                break

                        # Remove parameters
                        if '(' in func_name:
                            func_name = func_name.split('(')[0].strip()

                        # Remove return type (everything before last space before ::)
                        if '::' in func_name:
                            parts_split = func_name.split()
                            for i, part in enumerate(parts_split):
                                if '::' in part:
                                    func_name = ' '.join(parts_split[i:])
                                    break

                        function_data.append({
                            'function': func_name,
                            'shared_object': shared_object,
                            'percentage': percentage,
                            'calls': 0,  # Would need different callgrind options to get this
                            'total_time': percentage,  # Use percentage as proxy for time
                            'cumulative_time': percentage,
                            'time_per_call': 0,
                            'ir_count': ir_count
                        })
                    except (ValueError, IndexError) as e:
                        continue

            # Sort by IR count (descending)
            function_data.sort(key=lambda x: x.get('ir_count', 0), reverse=True)

            base_logger.info(f"Parsed {len(function_data)} functions from callgrind output")

            return {
                'function_data': function_data,
                'total_functions': len(function_data),
                'raw_output_file': debug_output_file,
                'profiler': 'callgrind',
                'total_ir': total_ir
            }

        except subprocess.TimeoutExpired:
            return {'error': 'callgrind_annotate timed out'}
        except Exception as e:
            import traceback
            error_detail = traceback.format_exc()
            base_logger.error(f"Error parsing callgrind data: {error_detail}")
            return {'error': f'Error parsing callgrind data: {str(e)}', 'detail': error_detail}

    def _parse_gprof_data(self) -> Dict:
        """Parse gprof profiling data (original implementation)."""

    def _parse_gprof_data(self) -> Dict:
        """Parse gprof profiling data (original implementation)."""
        gmon_file = 'gmon.out'
        if not os.path.exists(gmon_file):
            return {'error': 'Profiling data file (gmon.out) not found'}

        try:
            # Run gprof to get profiling data
            gprof_cmd = ['gprof', '-b', self.executable, gmon_file]  # -b for brief output
            result = subprocess.run(gprof_cmd, capture_output=True, text=True, timeout=30)

            if result.returncode != 0:
                return {'error': f'gprof failed: {result.stderr}'}

            # Save raw output for debugging
            debug_output_file = os.path.join(self.build_dir, 'gprof_output.txt')
            with open(debug_output_file, 'w') as f:
                f.write(result.stdout)
            base_logger.info(f"Saved gprof output to: {debug_output_file}")

            # Parse the flat profile section
            function_data = []
            lines = result.stdout.split('\n')

            in_flat_profile = False
            header_found = False

            for i, line in enumerate(lines):
                # Look for the flat profile header
                if 'Flat profile:' in line:
                    in_flat_profile = True
                    continue

                # Look for the column header line (has "time", "seconds", "calls", "name")
                if in_flat_profile and 'time' in line and 'seconds' in line and 'calls' in line and 'name' in line:
                    header_found = True
                    continue

                if in_flat_profile and header_found:
                    # Check if we've hit the end (empty line or next section)
                    if not line.strip() or line.strip().startswith('Call graph') or line.strip().startswith('Index by'):
                        break

                    # Parse data lines - gprof format: % time, cumulative seconds, self seconds, calls, self ms/call, total ms/call, name
                    parts = line.split()

                    # Check if this looks like a data line (starts with a number)
                    if len(parts) >= 1:
                        try:
                            # Try to parse the first element as a float (percentage)
                            percent_time = float(parts[0])

                            if len(parts) >= 6:
                                running_cumulative = float(parts[1])  # This is running total, not per-function
                                self_seconds = float(parts[2])

                                # Handle different call count formats
                                calls_str = parts[3]
                                if '+' in calls_str:
                                    calls = int(calls_str.split('+')[0])
                                elif calls_str.isdigit():
                                    calls = int(calls_str)
                                else:
                                    calls = 1  # If no call count, assume at least 1

                                # For gprof, self_seconds is already the total time spent in this function
                                # across all calls. We use this as cumulative_time since gprof's output
                                # doesn't reliably give us time-including-callees (those values are often 0.00)
                                cumulative_time = self_seconds

                                # Function name is typically at index 6 or later
                                func_name_parts = []
                                for idx in range(6, len(parts)):
                                    func_name_parts.append(parts[idx])

                                func_name = ' '.join(func_name_parts) if func_name_parts else (parts[5] if len(parts) > 5 else 'unknown')

                                # Clean up function name
                                func_name = func_name.strip()

                                # Remove parameter signatures - keep only the function name
                                if '(' in func_name:
                                    func_name = func_name.split('(')[0].strip()

                                function_data.append({
                                    'function': func_name,
                                    'calls': calls,
                                    'total_time': self_seconds,  # Time in this function only
                                    'cumulative_time': cumulative_time,  # Time including called functions
                                    'time_per_call': (self_seconds / calls * 1000) if calls > 0 else 0,
                                    'percentage': percent_time
                                })

                        except (ValueError, IndexError) as e:
                            # Skip lines that don't match the expected format
                            continue

            base_logger.info(f"Parsed {len(function_data)} functions from gprof output")

            return {
                'function_data': function_data,
                'total_functions': len(function_data),
                'raw_output_file': debug_output_file,
                'profiler': 'gprof'
            }

        except subprocess.TimeoutExpired:
            return {'error': 'gprof timed out'}
        except Exception as e:
            import traceback
            error_detail = traceback.format_exc()
            base_logger.error(f"Error parsing profiling data: {error_detail}")
            return {'error': f'Error parsing profiling data: {str(e)}', 'detail': error_detail}
        finally:
            # Clean up gmon.out file (only when REMOVE_GMON_AFTER_PARSE is set)
            if REMOVE_GMON_AFTER_PARSE and os.path.exists(gmon_file):
                try:
                    os.remove(gmon_file)
                except:
                    pass

    def solve_from_file(self, json_file_path: str, timeout: Optional[int] = None) -> Dict:
        """
        Solve motion planning problem using C++ planner with JSON file.

        Args:
            json_file_path: Path to JSON scenario file.
            timeout: Optional timeout in seconds for the solver.

        Returns:
            Dictionary containing solution data.
        """
        # Load JSON file
        with open(json_file_path, 'r') as f:
            scenario_config = json.load(f)

        return self.solve(scenario_config, timeout)
