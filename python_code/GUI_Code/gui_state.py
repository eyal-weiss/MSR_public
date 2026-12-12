"""
Shared GUI State for MSR Motion Planning GUI

This module contains the GUIState class which holds all shared state
variables that need to be accessed across multiple tabs.

The GUIState pattern allows different tab classes to share common state
without tight coupling, making the code more modular and maintainable.
"""

import tkinter as tk
from typing import Optional, Dict, Any
import os


class GUIState:
    """
    Shared state container for all GUI tabs

    This class holds all state variables that are shared across multiple
    tabs in the Motion Planning GUI, including matplotlib components,
    scenario data, configuration state, and UI references.

    Attributes:
        master: Root Tk window
        scenarios_folder: Path to scenarios directory
        config_options: Configuration options loaded from JSON
        config_options_file: Path to config options JSON file
        config_file: Path to GUI config save file

        # Matplotlib components
        canvas: Matplotlib canvas widget
        ax: Matplotlib axes
        figure: Matplotlib figure

        # Scenario state
        current_scenario_path: Path to currently loaded scenario
        current_scenario_data: Data of currently loaded scenario
        current_motion_planner: Current motion planner instance

        # Config state (for Single Run tab)
        config_vars: Dictionary of configuration StringVar/IntVar variables
        config_array_widgets: Dictionary of array widget data

        # UI references
        scenario_listbox: Listbox widget for scenario selection
        output_text: ScrolledText widget for output logging

        # Preview reload management
        _preview_reload_timer: Timer for debouncing preview reloads
        _loading_scenario: Flag to prevent reload during scenario load

        # Last directories (for file dialogs)
        last_test_directory: Last used test directory
        last_batch_scenarios_directory: Last used batch scenarios directory
        last_batch_tests_directory: Last used batch tests directory
        last_profiling_directory: Last used profiling directory
    """

    def __init__(self, master: tk.Tk, scenarios_folder: str, config_options: Dict[str, Any]):
        """
        Initialize shared GUI state

        Args:
            master: Root Tk window
            scenarios_folder: Path to scenarios directory
            config_options: Configuration options dictionary
        """
        # Core references
        self.master = master
        self.scenarios_folder = scenarios_folder
        self.config_options = config_options

        # Get workspace directory (parent of python_code)
        gui_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        workspace_dir = os.path.dirname(gui_dir)

        # Config files
        self.config_options_file = os.path.join(workspace_dir, "Motion_Planning_Parameters.json")
        self.config_file = os.path.join(workspace_dir, ".gui_config.json")

        # Matplotlib components (set by main GUI during setup)
        self.canvas: Optional[Any] = None
        self.ax: Optional[Any] = None
        self.figure: Optional[Any] = None

        # Scenario state
        self.current_scenario_path: Optional[str] = None
        self.current_scenario_data: Optional[Dict[str, Any]] = None
        self.current_motion_planner: Optional[Any] = None

        # Config state (populated by Single Run tab)
        self.config_vars: Dict[str, Dict[str, tk.Variable]] = {}
        self.config_array_widgets: Dict[str, Dict[str, Any]] = {}

        # UI references (set by respective tabs)
        self.scenario_listbox: Optional[tk.Listbox] = None
        self.output_text: Optional[Any] = None  # ScrolledText widget

        # Preview reload management
        self._preview_reload_timer: Optional[str] = None
        self._loading_scenario: bool = False

        # Last directories for file dialogs
        self.last_test_directory: Optional[str] = None
        self.last_batch_scenarios_directory: Optional[str] = None
        self.last_batch_tests_directory: Optional[str] = None
        self.last_profiling_directory: Optional[str] = None

        # Scenario Generator state
        # All sg_* variables for the scenario generator tab
        self.sg_actions_performed = []
        self.sg_current_action = 0
        self.sg_current_polygon = []
        self.sg_goal = None
        self.sg_is_selecting_polygon = False
        self.sg_obstacles = []
        self.sg_basefile = None
        self.sg_robot = None
        self.sg_initial_robot = None
        self.sg_motion_planner = None
        self.sg_current_scenario_path = None
        self.sg_waypoints = []
        self.sg_selected_link = 0
        self.sg_max_links = 30
        self.sg_pending_action = None
        self.sg_robot_control_enabled = False
        self.sg_polygon_creation_enabled = False
        self.sg_obstacle_mode = None
        self.sg_rectangle_mode: Optional[tk.BooleanVar] = None
        self.sg_circle_center = None
        self.sg_circle_preview = None
        self.sg_move_obstacle_index = None
        self.sg_move_start_pos = None
        self.sg_move_preview_artists = []
        self.sg_random_generation_stop = False

        # Scenario Generator UI references (set by tab)
        self.sg_waypoint_link_var: Optional[tk.IntVar] = None
        self.sg_waypoints_listbox: Optional[tk.Listbox] = None
        self.sg_robot_control_button: Optional[Any] = None
        self.sg_obstacle_notebook: Optional[Any] = None
        self.sg_polygon_tab: Optional[Any] = None
        self.sg_circle_tab: Optional[Any] = None
        self.sg_move_tab: Optional[Any] = None
        self.sg_random_tab: Optional[Any] = None

        # Batch Generator state
        self.bg_output_text: Optional[Any] = None
        self.bg_status_label: Optional[Any] = None
        self.bg_progress_bar: Optional[Any] = None

        # Batch Run state
        self.br_output_text: Optional[Any] = None
        self.br_status_label: Optional[Any] = None
        self.br_progress_bar: Optional[Any] = None

        # State Visualization state
        self.sv_states = []
        self.sv_current_scenario_path = None
        self.sv_motion_planner = None

        # Profiling state
        self.prof_output_text: Optional[Any] = None
        self.prof_results_data = None

        # Visualize Results state
        self.line_csv_data = None
        self.line_config_df = None
        self.bar_csv_data = None
        self.bar_config_df = None

    def get_config_value(self, section: str, field_name: str, default: Any = "") -> Any:
        """
        Get value from dynamic config fields

        Args:
            section: Configuration section name
            field_name: Field name within section
            default: Default value if not found

        Returns:
            The configuration value or default if not found
        """
        if section in self.config_vars and field_name in self.config_vars[section]:
            try:
                return self.config_vars[section][field_name].get()
            except Exception:
                return default
        return default

    def set_config_value(self, section: str, field_name: str, value: Any) -> bool:
        """
        Set value in dynamic config fields

        Args:
            section: Configuration section name
            field_name: Field name within section
            value: Value to set

        Returns:
            True if successful, False otherwise
        """
        if section in self.config_vars and field_name in self.config_vars[section]:
            try:
                self.config_vars[section][field_name].set(value)
                return True
            except Exception:
                return False
        return False

    def has_config_field(self, section: str, field_name: str) -> bool:
        """
        Check if a config field exists

        Args:
            section: Configuration section name
            field_name: Field name within section

        Returns:
            True if field exists, False otherwise
        """
        return section in self.config_vars and field_name in self.config_vars[section]

    def clear_canvas(self):
        """Clear the matplotlib canvas"""
        if self.ax is not None:
            self.ax.clear()
        if self.canvas is not None:
            self.canvas.draw()

    def update_canvas(self):
        """Update/redraw the matplotlib canvas"""
        if self.canvas is not None:
            try:
                self.canvas.draw()
            except Exception:
                pass  # Silently ignore canvas update errors
