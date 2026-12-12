"""
Scenario Generator Tab for MSR Motion Planning GUI

This module contains the ScenarioGeneratorTab class which provides an interactive
interface for creating and editing motion planning scenarios.

Features:
- Interactive polygon and circle obstacle creation
- Obstacle moving, rotating, duplicating, and removal
- Robot control with keyboard and mouse
- Waypoint management
- Random obstacle generation
- Scenario loading, editing, and saving
- Real-time visualization on shared canvas

EXTRACTION STATUS: COMPLETE
All 65 _sg_ methods extracted from MotionPlanning_GUI.py (lines 1229-8378)
"""

import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import os
import json
import copy
import numpy as np
import tempfile
import threading
import traceback
import subprocess
import matplotlib.pyplot as plt

from .gui_utilities import (
    FONT_SIZE_SMALL, FONT_SIZE_NORMAL, FONT_FAMILY_DEFAULT,
    import_load_json, import_motion_planner, import_actions_msr
)


class ScenarioGeneratorTab:
    """
    Scenario Generator tab for the Motion Planning GUI

    Features:
    - Interactive obstacle creation (polygons, circles)
    - Obstacle manipulation (move, rotate, duplicate, remove)
    - Robot control and manipulation
    - Waypoint management
    - Random obstacle generation
    - Scenario file operations
    - Real-time visualization
    """

    def __init__(self, parent, gui_state):
        """
        Initialize the Scenario Generator tab

        Args:
            parent: Parent widget (typically a ttk.Notebook)
            gui_state: Shared GUI state object containing:
                - master: Root Tk window
                - canvas: Matplotlib canvas
                - ax: Matplotlib axes
                - scenarios_folder: Path to scenarios folder
                - save_gui_config: Callback to save GUI config
                - refresh_scenarios: Callback to refresh scenarios list
        """
        self.parent = parent
        self.gui_state = gui_state

        # Convenient shortcuts to gui_state members
        self.master = gui_state.master
        self.canvas = gui_state.canvas
        self.ax = gui_state.ax
        self.scenarios_folder = gui_state.scenarios_folder

        # Tab-specific state variables
        self._init_state()

    def _init_state(self):
        """Initialize tab-specific state variables"""
        # Scenario state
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

        # Robot control state
        self.sg_selected_link = 0
        self.sg_max_links = 30
        self.sg_pending_action = None
        self.sg_robot_control_enabled = False
        self.sg_polygon_creation_enabled = False

        # Obstacle creation state
        self.sg_obstacle_mode = None  # None, 'polygon', 'circle', 'move'
        self.sg_circle_center = None
        self.sg_circle_preview = None
        self.sg_move_obstacle_index = None
        self.sg_move_start_pos = None
        self.sg_move_preview_artists = []
        self.sg_random_generation_stop = False

    def setup(self):
        """
        Create and configure the tab UI

        Returns:
            ttk.Frame: The configured tab frame
        """
        self.frame = ttk.Frame(self.parent)

        # Build UI components
        self._setup_scenario_generator_tab()

        return self.frame

    def _setup_scenario_generator_tab(self):
        """Setup the scenario generator tab for creating and editing scenarios"""
        # Initialize scenario generator state
        self.sg_rectangle_mode = tk.BooleanVar(value=False)  # For rectangle polygon mode

        # Main container - single column layout for controls only
        # Visualization will be shown in the main preview panel
        controls_container = ttk.Frame(self.frame)
        controls_container.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Connect mouse events to main canvas
        self.canvas.mpl_connect('button_press_event', self._sg_on_click)
        self.canvas.mpl_connect('scroll_event', self._sg_on_scroll)

        # Setup key bindings (will be managed by state)
        self._sg_setup_key_bindings()

        # Controls panel
        # Scenario file operations
        file_frame = ttk.LabelFrame(controls_container, text="Scenario File", padding=5)
        file_frame.pack(fill=tk.X, padx=5, pady=5)

        ttk.Button(file_frame, text="Load Scenario", command=self._sg_load_scenario_from_file).pack(fill=tk.X, pady=2)
        ttk.Button(file_frame, text="Edit Scenario", command=self._sg_edit_scenario).pack(fill=tk.X, pady=2)
        ttk.Button(file_frame, text="Save Scenario", command=self._sg_save_scenario).pack(fill=tk.X, pady=2)

        # Reset buttons frame
        reset_frame = ttk.Frame(file_frame)
        reset_frame.pack(fill=tk.X, pady=2)
        ttk.Button(reset_frame, text="Reset Robot", command=self._sg_reset_robot).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))
        ttk.Button(reset_frame, text="Reset All", command=self._sg_reset_scenario).pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(2, 0))

        # Waypoints Management
        waypoints_frame = ttk.LabelFrame(controls_container, text="Waypoints", padding=5)
        waypoints_frame.pack(fill=tk.X, padx=5, pady=5)

        # Link number selection
        link_frame = ttk.Frame(waypoints_frame)
        link_frame.pack(fill=tk.X, pady=(0, 5))
        ttk.Label(link_frame, text="Link Number (-1 = end-effector):").pack(side=tk.LEFT, padx=(0, 5))
        self.sg_waypoint_link_var = tk.IntVar(value=-1)
        link_spinbox = ttk.Spinbox(
            link_frame,
            from_=-1,
            to=100,
            textvariable=self.sg_waypoint_link_var,
            width=8
        )
        link_spinbox.pack(side=tk.LEFT)

        # Waypoints listbox
        self.sg_waypoints_listbox = tk.Listbox(waypoints_frame, height=6, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        self.sg_waypoints_listbox.pack(fill=tk.X, expand=False, pady=(0, 5))

        # Waypoint control buttons
        waypoint_button_row = ttk.Frame(waypoints_frame)
        waypoint_button_row.pack(fill=tk.X, pady=2)

        ttk.Button(waypoint_button_row, text="Add Current Pose", command=self._sg_add_waypoint, width=15).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))
        ttk.Button(waypoint_button_row, text="Remove Selected", command=self._sg_remove_waypoint, width=15).pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(2, 0))

        # Info label
        info_label = ttk.Label(
            waypoints_frame,
            text="Last waypoint becomes the goal when saving",
            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL),
            foreground="gray"
        )
        info_label.pack(pady=(5, 0))

        # State Control Panel
        state_frame = ttk.LabelFrame(controls_container, text="Control Modes", padding=5)
        state_frame.pack(fill=tk.X, padx=5, pady=5)

        # Robot control toggle button
        self.sg_robot_control_button = ttk.Button(
            state_frame,
            text="Enable Robot Control",
            command=self._sg_toggle_robot_control
        )
        self.sg_robot_control_button.pack(fill=tk.X, pady=2)

        # Obstacle Creation Tab Group
        obstacle_frame = ttk.LabelFrame(controls_container, text="Obstacle Creation & Editing", padding=5)
        obstacle_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Create notebook for obstacle modes
        self.sg_obstacle_notebook = ttk.Notebook(obstacle_frame)
        self.sg_obstacle_notebook.pack(fill=tk.BOTH, expand=True)

        # Polygon creation tab
        self.sg_polygon_tab = ttk.Frame(self.sg_obstacle_notebook)
        self.sg_obstacle_notebook.add(self.sg_polygon_tab, text="Polygon")
        self._setup_polygon_tab()

        # Circle creation tab
        self.sg_circle_tab = ttk.Frame(self.sg_obstacle_notebook)
        self.sg_obstacle_notebook.add(self.sg_circle_tab, text="Circle")
        self._setup_circle_tab()

        # Move obstacle tab
        self.sg_move_tab = ttk.Frame(self.sg_obstacle_notebook)
        self.sg_obstacle_notebook.add(self.sg_move_tab, text="Move Obstacle")
        self._setup_move_tab()

        # Random generation tab
        self.sg_random_tab = ttk.Frame(self.sg_obstacle_notebook)
        self.sg_obstacle_notebook.add(self.sg_random_tab, text="Random Generate")
        self._setup_random_obstacles_tab()

        # Bind tab change to update mode
        self.sg_obstacle_notebook.bind("<<NotebookTabChanged>>", self._sg_obstacle_tab_changed)

        # Load default scenario after UI is fully set up
        # Schedule it to run after the window is ready to avoid grab errors
        self.master.after(100, self._sg_load_default_scenario)

        # Update initial visualization
        self._sg_update_plot()

    def _sg_clear_button_focus(self):
        """Remove focus from buttons to prevent accidental re-clicks with space key"""
        self.master.focus()

    def _setup_polygon_tab(self):
        """Setup the polygon creation tab"""
        # Rectangle mode checkbox
        ttk.Checkbutton(
            self.sg_polygon_tab,
            text="Rectangle Mode (2 opposite corners)",
            variable=self.sg_rectangle_mode
        ).pack(fill=tk.X, pady=5)

        # Instructions
        ttk.Label(
            self.sg_polygon_tab,
            text="Click on the canvas to add vertices.\nRectangle mode: 2 clicks for opposite corners.",
            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL),
            foreground="gray"
        ).pack(pady=5)

        # Enable/disable button
        self.sg_polygon_button = ttk.Button(
            self.sg_polygon_tab,
            text="Start Polygon Creation",
            command=self._sg_toggle_polygon_state
        )
        self.sg_polygon_button.pack(fill=tk.X, pady=5)

        # Current polygon display
        ttk.Label(self.sg_polygon_tab, text="Current polygon vertices:").pack(pady=(10, 0))
        self.sg_polygon_text = tk.Text(self.sg_polygon_tab, height=6, wrap=tk.WORD, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL))
        self.sg_polygon_text.pack(fill=tk.BOTH, expand=True, pady=5)

        # Action buttons
        poly_buttons = ttk.Frame(self.sg_polygon_tab)
        poly_buttons.pack(fill=tk.X, pady=5)
        ttk.Button(poly_buttons, text="Complete Polygon", command=self._sg_complete_polygon).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))
        ttk.Button(poly_buttons, text="Cancel Polygon", command=self._sg_cancel_polygon).pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(2, 0))

    def _setup_circle_tab(self):
        """Setup the circle creation tab"""
        # Instructions
        ttk.Label(
            self.sg_circle_tab,
            text="Click to set circle center, then click again\nto set radius. Move mouse to preview.",
            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL),
            foreground="gray",
            justify=tk.CENTER
        ).pack(pady=10)

        # Enable/disable button
        self.sg_circle_button = ttk.Button(
            self.sg_circle_tab,
            text="Start Circle Creation",
            command=self._sg_toggle_circle_state
        )
        self.sg_circle_button.pack(fill=tk.X, pady=5)

        # Status display
        ttk.Label(self.sg_circle_tab, text="Status:").pack(pady=(10, 0))
        self.sg_circle_status = tk.StringVar(value="Click 'Start' to begin")
        ttk.Label(
            self.sg_circle_tab,
            textvariable=self.sg_circle_status,
            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL),
            foreground="blue"
        ).pack(pady=5)

        # Circle parameters display
        ttk.Label(self.sg_circle_tab, text="Circle Parameters:").pack(pady=(10, 0))
        self.sg_circle_params_text = tk.Text(self.sg_circle_tab, height=4, wrap=tk.WORD, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL))
        self.sg_circle_params_text.pack(fill=tk.BOTH, expand=True, pady=5)

        # Action buttons
        circle_buttons = ttk.Frame(self.sg_circle_tab)
        circle_buttons.pack(fill=tk.X, pady=5)
        ttk.Button(circle_buttons, text="Complete Circle", command=self._sg_complete_circle).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))
        ttk.Button(circle_buttons, text="Cancel Circle", command=self._sg_cancel_circle).pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(2, 0))

    def _setup_move_tab(self):
        """Setup the move obstacle tab"""
        # Instructions
        ttk.Label(
            self.sg_move_tab,
            text="Click and drag to move, or select obstacle to edit parameters manually.",
            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL),
            foreground="gray",
            justify=tk.CENTER
        ).pack(pady=10)

        # Enable/disable button
        self.sg_move_button = ttk.Button(
            self.sg_move_tab,
            text="Enable Move Mode",
            command=self._sg_toggle_move_state
        )
        self.sg_move_button.pack(fill=tk.X, pady=5)

        # Status display
        ttk.Label(self.sg_move_tab, text="Status:").pack(pady=(10, 0))
        self.sg_move_status = tk.StringVar(value="Click 'Enable' to begin")
        ttk.Label(
            self.sg_move_tab,
            textvariable=self.sg_move_status,
            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL),
            foreground="blue"
        ).pack(pady=5)

        # Action buttons for move (initially hidden, shown during move preview)
        self.sg_move_confirm_frame = ttk.LabelFrame(self.sg_move_tab, text="Confirm Move", padding=5)
        confirm_buttons = ttk.Frame(self.sg_move_confirm_frame)
        confirm_buttons.pack(fill=tk.X)
        ttk.Button(confirm_buttons, text="✓ Confirm Move", command=self._sg_confirm_move, style='Accent.TButton').pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))
        ttk.Button(confirm_buttons, text="✗ Cancel Move", command=self._sg_cancel_move).pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(2, 0))
        # Don't pack it yet - will be shown when needed

    def _setup_random_obstacles_tab(self):
        """Setup the random obstacle generation tab"""
        # Instructions
        ttk.Label(
            self.sg_random_tab,
            text="Generate random obstacles (circles and/or polygons).\nThey will not collide with the initial robot.",
            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL),
            foreground="gray",
            justify=tk.CENTER
        ).pack(pady=10)

        # Obstacle type selection
        type_frame = ttk.LabelFrame(self.sg_random_tab, text="Obstacle Types", padding=5)
        type_frame.pack(fill=tk.X, padx=5, pady=5)

        self.sg_random_gen_circles = tk.BooleanVar(value=True)
        self.sg_random_gen_polygons = tk.BooleanVar(value=True)

        ttk.Checkbutton(type_frame, text="Generate Circles", variable=self.sg_random_gen_circles).pack(anchor=tk.W, pady=2)
        ttk.Checkbutton(type_frame, text="Generate Polygons", variable=self.sg_random_gen_polygons).pack(anchor=tk.W, pady=2)

        # Parameters frame
        params_frame = ttk.LabelFrame(self.sg_random_tab, text="Generation Parameters", padding=5)
        params_frame.pack(fill=tk.X, padx=5, pady=5)

        # Density parameter
        density_frame = ttk.Frame(params_frame)
        density_frame.pack(fill=tk.X, pady=2)
        ttk.Label(density_frame, text="Density (0-1):").pack(side=tk.LEFT, padx=(0, 5))
        self.sg_random_density = tk.DoubleVar(value=0.1)
        density_spinbox = ttk.Spinbox(
            density_frame,
            from_=0.01,
            to=0.5,
            increment=0.01,
            textvariable=self.sg_random_density,
            width=8
        )
        density_spinbox.pack(side=tk.LEFT)

        # Margin parameter
        margin_frame = ttk.Frame(params_frame)
        margin_frame.pack(fill=tk.X, pady=2)
        ttk.Label(margin_frame, text="Margin (clearance):").pack(side=tk.LEFT, padx=(0, 5))
        self.sg_random_margin = tk.DoubleVar(value=10.0)
        margin_spinbox = ttk.Spinbox(
            margin_frame,
            from_=0.0,
            to=100.0,
            increment=1.0,
            textvariable=self.sg_random_margin,
            width=8
        )
        margin_spinbox.pack(side=tk.LEFT)

        # Radius parameters - side by side
        radius_frame = ttk.Frame(params_frame)
        radius_frame.pack(fill=tk.X, pady=2)

        ttk.Label(radius_frame, text="Radius:").pack(side=tk.LEFT, padx=(0, 5))
        ttk.Label(radius_frame, text="Min:").pack(side=tk.LEFT, padx=(0, 2))
        self.sg_random_min_radius = tk.DoubleVar(value=10.0)
        ttk.Spinbox(
            radius_frame,
            from_=5.0,
            to=200.0,
            increment=5.0,
            textvariable=self.sg_random_min_radius,
            width=7
        ).pack(side=tk.LEFT, padx=(0, 8))

        ttk.Label(radius_frame, text="Max:").pack(side=tk.LEFT, padx=(0, 2))
        self.sg_random_max_radius = tk.DoubleVar(value=50.0)
        ttk.Spinbox(
            radius_frame,
            from_=10.0,
            to=300.0,
            increment=10.0,
            textvariable=self.sg_random_max_radius,
            width=7
        ).pack(side=tk.LEFT)

        # Polygon sides parameters - side by side
        sides_frame = ttk.Frame(params_frame)
        sides_frame.pack(fill=tk.X, pady=2)

        ttk.Label(sides_frame, text="Polygon Sides:").pack(side=tk.LEFT, padx=(0, 5))
        ttk.Label(sides_frame, text="Min:").pack(side=tk.LEFT, padx=(0, 2))
        self.sg_random_min_sides = tk.IntVar(value=3)
        ttk.Spinbox(
            sides_frame,
            from_=3,
            to=12,
            increment=1,
            textvariable=self.sg_random_min_sides,
            width=5
        ).pack(side=tk.LEFT, padx=(0, 8))

        ttk.Label(sides_frame, text="Max:").pack(side=tk.LEFT, padx=(0, 2))
        self.sg_random_max_sides = tk.IntVar(value=8)
        ttk.Spinbox(
            sides_frame,
            from_=3,
            to=20,
            increment=1,
            textvariable=self.sg_random_max_sides,
            width=5
        ).pack(side=tk.LEFT)

        # Status display
        ttk.Label(self.sg_random_tab, text="Status:").pack(pady=(10, 0))
        self.sg_random_status = tk.StringVar(value="Ready to generate")
        ttk.Label(
            self.sg_random_tab,
            textvariable=self.sg_random_status,
            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL),
            foreground="blue"
        ).pack(pady=5)

        # Generation buttons
        button_frame = ttk.Frame(self.sg_random_tab)
        button_frame.pack(fill=tk.X, padx=5, pady=10)

        self.sg_random_generate_button = ttk.Button(
            button_frame,
            text="Generate Obstacles",
            command=self._sg_generate_random_obstacles,
            style='Accent.TButton'
        )
        self.sg_random_generate_button.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))

        self.sg_random_stop_button = ttk.Button(
            button_frame,
            text="Stop",
            command=self._sg_stop_random_generation,
            state='disabled'
        )
        self.sg_random_stop_button.pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(2, 0))

    # === Obstacle Mode Management ===

    def _sg_obstacle_tab_changed(self, event=None):
        """Handle obstacle tab changes"""
        # Disable all obstacle modes first
        self._sg_disable_all_obstacle_modes()

    def _sg_remove_selected_action(self):
        """Remove the currently selected action from the actions list"""
        # Note: This method is kept for compatibility but actions listbox was removed
        # in favor of waypoints system
        pass

    def _sg_disable_all_obstacle_modes(self):
        """Disable all obstacle creation/editing modes"""
        # Disable polygon mode
        if self.sg_obstacle_mode == 'polygon':
            self.sg_obstacle_mode = None
            if hasattr(self, 'sg_polygon_button'):
                self.sg_polygon_button.config(text="Start Polygon Creation")
            if len(self.sg_current_polygon) > 0:
                self.sg_current_polygon = []
                self._sg_update_polygon_display()

        # Disable circle mode
        if self.sg_obstacle_mode == 'circle':
            self.sg_obstacle_mode = None
            if hasattr(self, 'sg_circle_button'):
                self.sg_circle_button.config(text="Start Circle Creation")
            self.sg_circle_center = None
            if self.sg_circle_preview:
                self.sg_circle_preview.remove()
                self.sg_circle_preview = None
            if hasattr(self, 'sg_circle_status'):
                self.sg_circle_status.set("Click 'Start' to begin")
            self._sg_update_circle_params_display()

        # Disable move mode
        if self.sg_obstacle_mode == 'move':
            self.sg_obstacle_mode = None
            if hasattr(self, 'sg_move_button'):
                self.sg_move_button.config(text="Enable Move Mode")
            self._sg_clear_move_preview()
            if hasattr(self, 'sg_move_status'):
                self.sg_move_status.set("Click 'Enable' to begin")
            if hasattr(self, 'sg_move_confirm_frame'):
                self.sg_move_confirm_frame.pack_forget()

        self._sg_update_plot()

    def _sg_toggle_polygon_state(self):
        """Toggle polygon creation mode"""
        if self.sg_obstacle_mode == 'polygon':
            # Disable polygon mode
            # If there's a polygon in progress, ask user what to do
            if len(self.sg_current_polygon) >= 3:
                result = messagebox.askyesnocancel(
                    "Polygon in Progress",
                    f"You have {len(self.sg_current_polygon)} vertices. Do you want to complete the polygon?\n\n"
                    "Yes = Complete polygon\n"
                    "No = Discard polygon\n"
                    "Cancel = Continue editing"
                )
                if result is None:  # Cancel - continue editing
                    return
                elif result:  # Yes - complete the polygon
                    self._sg_complete_polygon()
                else:  # No - discard the polygon
                    self.sg_current_polygon = []
                    self._sg_update_polygon_display()
            elif len(self.sg_current_polygon) > 0:
                # Less than 3 vertices, just discard
                self.sg_current_polygon = []
                self._sg_update_polygon_display()

            # Now disable the mode
            self.sg_obstacle_mode = None
            self.sg_polygon_button.config(text="Start Polygon Creation")
            self._sg_update_plot()
        else:
            # Enable polygon mode
            self._sg_disable_all_obstacle_modes()
            self.sg_obstacle_mode = 'polygon'
            self.sg_polygon_button.config(text="Stop Polygon Creation")
            self.sg_current_polygon = []
            self._sg_update_polygon_display()

            # Disable robot control if active
            if self.sg_robot_control_enabled:
                self.sg_robot_control_enabled = False
                self.sg_robot_control_button.config(text="Enable Robot Control")

        self._sg_clear_button_focus()

    def _sg_toggle_circle_state(self):
        """Toggle circle creation mode"""
        if self.sg_obstacle_mode == 'circle':
            # Disable circle mode
            self._sg_disable_all_obstacle_modes()
        else:
            # Enable circle mode
            self._sg_disable_all_obstacle_modes()
            self.sg_obstacle_mode = 'circle'
            self.sg_circle_button.config(text="Stop Circle Creation")
            self.sg_circle_center = None
            self.sg_circle_status.set("Click on canvas to set center")
            self._sg_update_circle_params_display()

            # Disable robot control if active
            if self.sg_robot_control_enabled:
                self.sg_robot_control_enabled = False
                self.sg_robot_control_button.config(text="Enable Robot Control")

        self._sg_clear_button_focus()

    def _sg_toggle_move_state(self):
        """Toggle obstacle move mode"""
        if self.sg_obstacle_mode == 'move':
            # Disable move mode
            self._sg_disable_all_obstacle_modes()
        else:
            # Enable move mode
            self._sg_disable_all_obstacle_modes()
            self.sg_obstacle_mode = 'move'
            self.sg_move_button.config(text="Disable Move Mode")
            self.sg_move_status.set("Click and drag an obstacle")

            # Disable robot control if active
            if self.sg_robot_control_enabled:
                self.sg_robot_control_enabled = False
                self.sg_robot_control_button.config(text="Enable Robot Control")

        self._sg_clear_button_focus()

    # === Scenario File Operations ===

    def _sg_load_default_scenario(self):
        """Load a default scenario for the scenario generator"""
        try:
            # Import load_json_with_defaults from gui_utilities
            load_json = import_load_json()
            if load_json is None:
                messagebox.showerror("Error", "Failed to import load_json_with_defaults")
                return

            # Create a basic default scenario
            self.sg_basefile = load_json()
            self.sg_current_scenario_path = None  # No file path for default scenario
            MP_class = import_motion_planner()
            if MP_class:
                self.sg_motion_planner = MP_class(self.sg_basefile, usefullrobot=True)
            else:
                messagebox.showerror("Import Error", "Could not import MotionPlanningManager")
                return
            self.sg_robot = self.sg_motion_planner.robot.copy()
            self.sg_initial_robot = self.sg_robot.copy()

            # Extract obstacles from the motion planner's environment
            self.sg_obstacles = copy.deepcopy(self.sg_motion_planner.environment.obstacles)
        except Exception as e:
            print(f"Error loading default scenario: {e}")
            # Ensure obstacles list is initialized even on error
            if not hasattr(self, 'sg_obstacles'):
                self.sg_obstacles = []

    def _sg_load_scenario_from_file(self):
        """Load scenario from file"""
        # Get initial directory from gui_state
        initial_dir = getattr(self.gui_state, 'last_sg_directory', self.scenarios_folder)
        if not initial_dir or not os.path.exists(initial_dir):
            initial_dir = self.scenarios_folder

        file_path = filedialog.askopenfilename(
            title="Select Scenario File",
            filetypes=[("JSON files", "*.json"), ("All files", "*.*")],
            initialdir=initial_dir
        )
        if file_path:
            # Save directory to gui_state
            self.gui_state.last_sg_directory = os.path.dirname(file_path)
            if hasattr(self.gui_state, 'save_gui_config'):
                self.gui_state.save_gui_config()

            try:
                load_json = import_load_json()
                if load_json:
                    content = load_json(file_path=file_path)
                else:
                    with open(file_path, 'r') as f:
                        content = json.load(f)

                self.sg_current_scenario_path = file_path  # Track the loaded file path
                self._sg_load_scenario(content)
                messagebox.showinfo("Load Scenario", "Scenario loaded successfully!")
            except Exception as e:
                messagebox.showerror("Load Error", f"Could not load scenario: {e}")

        self._sg_clear_button_focus()

    def _sg_edit_scenario(self):
        """Open scenario editing window for current scenario state (including unsaved changes)"""
        if not self.sg_basefile:
            messagebox.showwarning(
                "No Scenario",
                "No scenario is currently loaded.\n\n"
                "Load a scenario first or make changes in the GUI."
            )
            self._sg_clear_button_focus()
            return

        # Create a temporary file with the current scenario state (including all GUI changes)
        try:
            # Create temp file
            temp_fd, temp_path = tempfile.mkstemp(suffix='.json', prefix='scenario_edit_')

            # Write current scenario state to temp file
            with os.fdopen(temp_fd, 'w') as f:
                json.dump(self.sg_basefile, f, indent=2, default=lambda o: o.tolist() if isinstance(o, np.ndarray) else o)

            # Store temp path for cleanup
            self.sg_temp_edit_path = temp_path

            # Open editor with temp file - ScenarioEditorWindow is in gui_utilities
            from .gui_utilities import ScenarioEditorWindow
            ScenarioEditorWindow(self.master, temp_path, self._sg_on_scenario_edited)

        except Exception as e:
            messagebox.showerror("Error", f"Could not create editor: {e}")

        self._sg_clear_button_focus()

    def _sg_on_scenario_edited(self):
        """Callback when scenario is edited - reload the scenario in generator"""
        try:
            # Check if we're using a temp file
            if hasattr(self, 'sg_temp_edit_path') and os.path.exists(self.sg_temp_edit_path):
                # Load from temp file
                load_json = import_load_json()
                if load_json:
                    content = load_json(file_path=self.sg_temp_edit_path)
                else:
                    with open(self.sg_temp_edit_path, 'r') as f:
                        content = json.load(f)

                # Clean up temp file
                try:
                    os.remove(self.sg_temp_edit_path)
                except:
                    pass
                delattr(self, 'sg_temp_edit_path')

                # Reload with edited content
                self._sg_load_scenario(content)
                messagebox.showinfo("Scenario Updated", "Your edited scenario has been loaded!\n\nUse 'Save Scenario' to save these changes to a file.")

            elif hasattr(self, 'sg_current_scenario_path') and self.sg_current_scenario_path:
                # Load from original file path (old behavior)
                load_json = import_load_json()
                if load_json:
                    content = load_json(file_path=self.sg_current_scenario_path)
                else:
                    with open(self.sg_current_scenario_path, 'r') as f:
                        content = json.load(f)

                self._sg_load_scenario(content)
                messagebox.showinfo("Scenario Reloaded", "Edited scenario has been reloaded successfully!")

        except Exception as e:
            messagebox.showerror("Reload Error", f"Could not reload edited scenario: {e}\n{traceback.format_exc()}")

    def _sg_load_scenario(self, content=None):
        """Load scenario content"""
        load_json = import_load_json()
        if content is None:
            if load_json:
                content = load_json()
            else:
                return

        self.sg_basefile = content
        MP_class = import_motion_planner()
        if MP_class:
            self.sg_motion_planner = MP_class(self.sg_basefile, usefullrobot=True)
        else:
            messagebox.showerror("Import Error", "Could not import MotionPlanningManager")
            return
        self.sg_robot = self.sg_motion_planner.robot.copy()
        self.sg_initial_robot = self.sg_robot.copy()

        # Extract obstacles from the motion planner's environment
        self.sg_obstacles = copy.deepcopy(self.sg_motion_planner.environment.obstacles)

        # Update robot control state
        if hasattr(self.sg_robot, 'number_of_links'):
            self.sg_max_links = self.sg_robot.number_of_links
        elif 'robot' in self.sg_basefile and 'number_of_links' in self.sg_basefile['robot']:
            self.sg_max_links = self.sg_basefile['robot']['number_of_links']

        # Reset selected link if it's out of range
        if self.sg_selected_link >= self.sg_max_links:
            self.sg_selected_link = 0

        self._sg_update_plot()

    def _sg_save_scenario(self):
        """Save current scenario to file"""
        if not self.sg_basefile:
            messagebox.showwarning("Save Error", "No scenario to save")
            return

        initial_dir = getattr(self.gui_state, 'last_sg_directory', self.scenarios_folder)
        if not initial_dir or not os.path.exists(initial_dir):
            initial_dir = self.scenarios_folder

        file_path = filedialog.asksaveasfilename(
            title="Save Scenario",
            defaultextension=".json",
            filetypes=[("JSON files", "*.json"), ("All files", "*.*")],
            initialdir=initial_dir
        )
        if file_path:
            self.gui_state.last_sg_directory = os.path.dirname(file_path)
            if hasattr(self.gui_state, 'save_gui_config'):
                self.gui_state.save_gui_config()

            try:
                # Create a copy of the basefile to modify
                scenario = copy.deepcopy(self.sg_basefile)

                # Set results_folder based on scenario filename
                scenario_name = os.path.splitext(os.path.basename(file_path))[0]
                if "run_parameters" not in scenario:
                    scenario["run_parameters"] = {}
                scenario["run_parameters"]["results_folder"] = f"Scenarios/results/{scenario_name}"

                # Handle waypoints
                waypoints_updated = False
                use_waypoints = False
                if hasattr(self, 'sg_waypoints') and self.sg_waypoints:
                    # We have waypoints - last one becomes the goal, rest go to waypoints array
                    try:
                        # Ensure run_parameters section exists
                        if "run_parameters" not in scenario:
                            scenario["run_parameters"] = {}

                        # Format waypoints as [[position, orientation], ...]
                        # Last waypoint becomes the goal
                        if len(self.sg_waypoints) == 1:
                            # Only one waypoint - it becomes the goal, no intermediate waypoints
                            # So use_custom_waypoints should be FALSE
                            scenario["run_parameters"]["use_custom_waypoints"] = False
                            use_waypoints = False

                            wp = self.sg_waypoints[0]
                            scenario["waypoints"] = []

                            # Set goal
                            if "goal" not in scenario:
                                scenario["goal"] = {}
                            scenario["goal"]["position"] = wp['position']
                            scenario["goal"]["orientation"] = wp['orientation']
                        else:
                            # Multiple waypoints - set use_custom_waypoints to TRUE
                            scenario["run_parameters"]["use_custom_waypoints"] = True
                            use_waypoints = True
                            # Multiple waypoints - all but last go to waypoints array, last becomes goal
                            waypoints_array = []
                            for wp in self.sg_waypoints[:-1]:  # All except last
                                waypoints_array.append([wp['position'], wp['orientation']])

                            scenario["waypoints"] = waypoints_array

                            # Last waypoint becomes the goal
                            last_wp = self.sg_waypoints[-1]
                            if "goal" not in scenario:
                                scenario["goal"] = {}
                            scenario["goal"]["position"] = last_wp['position']
                            scenario["goal"]["orientation"] = last_wp['orientation']

                        waypoints_updated = True
                        print(f"Waypoints: {len(self.sg_waypoints)} total, {len(self.sg_waypoints)-1} intermediate, 1 goal")

                    except Exception as e:
                        print(f"Warning: Could not save waypoints: {e}")
                        waypoints_updated = False
                else:
                    # No waypoints - clear waypoints and set flag to false
                    scenario["waypoints"] = []
                    if "run_parameters" not in scenario:
                        scenario["run_parameters"] = {}
                    scenario["run_parameters"]["use_custom_waypoints"] = False

                # Update obstacles with current obstacles list
                if hasattr(self, 'sg_obstacles') and self.sg_obstacles:
                    # Ensure environment section exists
                    if "environment" not in scenario:
                        scenario["environment"] = {"obstacles": []}
                    else:
                        scenario["environment"]["obstacles"] = []  # Override existing obstacles

                    # Add all current obstacles
                    for obs in self.sg_obstacles:
                        try:
                            # Check if it's a CircleObstacle
                            if hasattr(obs, 'radius') and hasattr(obs, 'shape'):
                                # Circle obstacle - extract center from the buffered point
                                # The centroid of the circular polygon is the center
                                centroid = obs.shape.centroid
                                center_x = float(centroid.x)
                                center_y = float(centroid.y)
                                radius = float(obs.radius)

                                # Validate numeric values
                                if not (np.isfinite(center_x) and np.isfinite(center_y) and np.isfinite(radius)):
                                    print(f"Warning: Skipping circle obstacle with invalid coordinates: center=({center_x}, {center_y}), radius={radius}")
                                    continue

                                obstacle_data = {
                                    "type": "Circle",
                                    "center": [center_x, center_y],
                                    "radius": radius
                                }
                                scenario["environment"]["obstacles"].append(obstacle_data)
                            elif hasattr(obs, 'shape') and hasattr(obs.shape, 'exterior'):
                                # Polygon obstacle - ensure vertices are properly formatted as [[x, y], ...]
                                vertices = []
                                for coord in obs.shape.exterior.coords:
                                    # coord is a tuple (x, y) or (x, y, z)
                                    x = float(coord[0])
                                    y = float(coord[1])

                                    # Validate coordinates
                                    if not (np.isfinite(x) and np.isfinite(y)):
                                        print(f"Warning: Skipping invalid vertex: ({x}, {y})")
                                        continue

                                    vertices.append([x, y])

                                # Only add obstacle if it has at least 3 vertices (minimum for polygon)
                                if len(vertices) >= 3:
                                    obstacle_data = {
                                        "type": "Polygon",
                                        "vertices": vertices
                                    }
                                    scenario["environment"]["obstacles"].append(obstacle_data)
                                else:
                                    print(f"Warning: Skipping polygon with insufficient vertices: {len(vertices)} < 3")
                            else:
                                print(f"Warning: Unsupported obstacle type: {type(obs)}")
                        except Exception as e:
                            print(f"Warning: Could not serialize obstacle: {e}")

                def make_json_serializable(obj):
                    """Recursively convert numpy arrays and other non-serializable objects to JSON-compatible format"""
                    if hasattr(obj, 'tolist'):
                        return obj.tolist()
                    elif isinstance(obj, np.ndarray):
                        return obj.tolist()
                    elif isinstance(obj, dict):
                        return {k: make_json_serializable(v) for k, v in obj.items()}
                    elif isinstance(obj, (list, tuple)):
                        return [make_json_serializable(item) for item in obj]
                    elif isinstance(obj, bool):
                        # Handle booleans BEFORE int/float check (since bool is a subclass of int)
                        return bool(obj)
                    elif isinstance(obj, (int, float)):
                        # Validate numeric values - must be finite
                        if not np.isfinite(obj):
                            raise ValueError(f"Invalid numeric value: {obj} (must be finite)")
                        # Check for excessively large values that might cause issues
                        if abs(obj) > 1e10:
                            raise ValueError(f"Numeric value too large: {obj}")
                        return float(obj) if isinstance(obj, float) else int(obj)
                    else:
                        return obj

                serializable_scenario = make_json_serializable(scenario)

                # Try to dump to JSON - this will catch any serialization issues
                try:
                    json_str = json.dumps(serializable_scenario, indent=4, default=str)
                except (TypeError, ValueError) as e:
                    raise ValueError(f"Failed to serialize scenario to JSON: {e}")

                # Write to file
                with open(file_path, 'w') as f:
                    f.write(json_str)

                # Track the saved file path for future editing
                self.sg_current_scenario_path = file_path

                # Refresh the scenarios list in the Single Run tab
                if hasattr(self.gui_state, 'refresh_scenarios'):
                    self.gui_state.refresh_scenarios()

                # Show updated visualization after save
                if file_path.startswith(self.scenarios_folder):
                    self._sg_update_plot()

                # Prepare save message
                msg_parts = ["Scenario saved successfully!"]
                if waypoints_updated:
                    num_waypoints = len(self.sg_waypoints) if hasattr(self, 'sg_waypoints') else 0
                    msg_parts.append(f"• {num_waypoints} waypoint(s): {num_waypoints-1} intermediate + 1 goal")
                    msg_parts.append(f"• use_custom_waypoints: {use_waypoints}")
                else:
                    msg_parts.append("• No waypoints (use_custom_waypoints: false)")
                msg_parts.append(f"• {len(self.sg_obstacles) if hasattr(self, 'sg_obstacles') else 0} obstacles saved")
                messagebox.showinfo("Save Scenario", "\n".join(msg_parts))
            except Exception as e:
                messagebox.showerror("Save Error", f"Could not save scenario: {e}")

        self._sg_clear_button_focus()

    def _sg_reset_scenario(self):
        """Reset scenario to initial state (removes polygons and resets robot)"""
        if self.sg_basefile:
            # Remove all created obstacles
            if 'environment' in self.sg_basefile and 'obstacles' in self.sg_basefile['environment']:
                self.sg_basefile['environment']['obstacles'] = []

            # Reload scenario to remove obstacles from visualization
            self._sg_load_scenario(self.sg_basefile)

        # Reset robot and actions
        self._sg_reset_robot(show_message=False)

        # Clear any current polygon being created
        self.sg_current_polygon = []
        self._sg_update_polygon_display()

        # Clear waypoints
        if hasattr(self, 'sg_waypoints'):
            self.sg_waypoints = []
            self._sg_update_waypoints_table()

        messagebox.showinfo("Reset Complete", "Scenario reset to initial state - all obstacles and waypoints removed")
        self._sg_clear_button_focus()

    def _sg_reset_robot(self, show_message=True):
        """Reset only the robot to initial state (keeps obstacles)"""
        if self.sg_initial_robot:
            self.sg_robot = self.sg_initial_robot.copy()
            self.sg_actions_performed = []
            self.sg_current_action = 0
            self.sg_selected_link = 0
            self._sg_update_table()
            self._sg_update_plot()
            if show_message:
                messagebox.showinfo("Robot Reset", "Robot reset to initial position")

        self._sg_clear_button_focus()

    # === Visualization ===

    def _sg_update_plot(self):
        """Update the scenario visualization"""
        if not self.sg_motion_planner:
            return

        try:
            self.ax.clear()
            self.sg_motion_planner.visualizer.visualize_environment(
                axes=self.ax,
                visualize_start_and_goal=True,
                env=self.sg_motion_planner.environment
            )
            self.sg_motion_planner.visualizer.visualize_robot(
                self.sg_robot,
                axes=self.ax
            )
            self.sg_motion_planner.visualizer.visualize_goal_radius(
                self.sg_robot,
                axes=self.ax,
                angular_tolerence=self.sg_motion_planner.building_blocks.goal_orientation_tolerance_angle,
                goal_radius=self.sg_motion_planner.building_blocks.goal_tolerance_radius
            )

            # Draw loaded obstacles from scenario
            if hasattr(self, 'sg_obstacles') and self.sg_obstacles:
                for i, obs in enumerate(self.sg_obstacles):
                    try:
                        # Check if obs is a dict (shouldn't happen, but defensive programming)
                        if isinstance(obs, dict):
                            print(f"Warning: Found dict in sg_obstacles[{i}], skipping: {obs.get('type', 'Unknown')}")
                            continue
                        # Check if obs has shape attribute
                        if not hasattr(obs, 'shape'):
                            print(f"Warning: Obstacle[{i}] (type: {type(obs).__name__}) missing 'shape' attribute, skipping")
                            continue
                        self.sg_motion_planner.visualizer.plot_obstacle(obs, self.ax)
                    except AttributeError as e:
                        print(f"Error plotting obstacle[{i}]: {e} (type: {type(obs).__name__})")
                    except Exception as e:
                        print(f"Error plotting obstacle[{i}]: {e}")

            # Draw current polygon being created
            if len(self.sg_current_polygon) > 0:
                polygon_x = [v[0] for v in self.sg_current_polygon]
                polygon_y = [v[1] for v in self.sg_current_polygon]

                # Draw vertices
                self.ax.scatter(polygon_x, polygon_y, c='red', s=50, alpha=0.7, zorder=10)

                # Draw lines between vertices
                if len(self.sg_current_polygon) > 1:
                    self.ax.plot(polygon_x, polygon_y, 'r--', alpha=0.7, linewidth=2)

                # Draw line from last vertex to first if we have 3+ vertices
                if len(self.sg_current_polygon) >= 3:
                    self.ax.plot([polygon_x[-1], polygon_x[0]], [polygon_y[-1], polygon_y[0]], 'r--', alpha=0.5, linewidth=1)

            # Draw waypoints manually (not using visualizer to avoid duplicate start/goal markers)
            if hasattr(self, 'sg_waypoints') and self.sg_waypoints:
                # Draw waypoint positions as small circles
                waypoint_x = [wp['position'][0] for wp in self.sg_waypoints]
                waypoint_y = [wp['position'][1] for wp in self.sg_waypoints]

                # Draw path connecting waypoints
                if len(self.sg_waypoints) > 1:
                    self.ax.plot(waypoint_x, waypoint_y, 'b--', alpha=0.5, linewidth=1.5,
                                label='Waypoint path', zorder=9)

                # Draw waypoint nodes
                self.ax.scatter(waypoint_x, waypoint_y, c='blue', s=50, alpha=0.7,
                               marker='o', edgecolors='darkblue', linewidths=1.5,
                               label='Waypoints', zorder=10)

                # Add waypoint numbers as text annotations
                for i, wp in enumerate(self.sg_waypoints):
                    self.ax.annotate(
                        f"{i+1}",
                        (wp['position'][0], wp['position'][1]),
                        xytext=(0, 0),
                        textcoords='offset points',
                        fontsize=8,
                        color='white',
                        fontweight='bold',
                        ha='center',
                        va='center',
                        zorder=11
                    )

            title = f"Scenario Generator - Selected Link: {self.sg_selected_link}"
            if len(self.sg_current_polygon) > 0:
                title += f" | Polygon: {len(self.sg_current_polygon)} vertices"
            if hasattr(self, 'sg_waypoints') and self.sg_waypoints:
                title += f" | Waypoints: {len(self.sg_waypoints)}"

            self.ax.set_title(title)
            self.ax.grid(True, alpha=0.3)
            self.canvas.draw()
        except Exception as e:
            print(f"Error updating plot: {e}")

    def _sg_update_table(self):
        """Update the actions listbox (deprecated - actions replaced by waypoints)"""
        # Actions listbox was removed when waypoints were added
        # This method is kept for backward compatibility with robot control code
        # Robot actions are still tracked in sg_actions_performed for internal use
        pass

    # === Event Handlers ===

    def _sg_on_click(self, event):
        """Handle mouse clicks on the canvas"""
        if event.inaxes != self.ax:
            return

        # Only handle clicks when we're in scenario generator mode
        # (Check if parent notebook has scenario generator tab selected)
        # This is handled by the main GUI, so we can process all clicks here

        if event.button == 1:  # Left click
            if self.sg_obstacle_mode == 'polygon' and event.xdata is not None and event.ydata is not None:
                self._sg_handle_polygon_click(event.xdata, event.ydata)

            elif self.sg_obstacle_mode == 'circle' and event.xdata is not None and event.ydata is not None:
                self._sg_handle_circle_click(event.xdata, event.ydata)

            elif self.sg_obstacle_mode == 'move' and event.xdata is not None and event.ydata is not None:
                self._sg_handle_move_press(event.xdata, event.ydata)

        elif event.button == 3:  # Right click
            if event.xdata is not None and event.ydata is not None:
                self._sg_handle_right_click(event.xdata, event.ydata, event)

    def _sg_handle_polygon_click(self, x, y):
        """Handle click for polygon creation"""
        if self.sg_rectangle_mode.get():
            # Rectangle mode: need exactly 2 points
            self.sg_current_polygon.append([x, y])

            if len(self.sg_current_polygon) == 2:
                # Create rectangle from two opposite corners
                x1, y1 = self.sg_current_polygon[0]
                x2, y2 = self.sg_current_polygon[1]

                # Create 4 corners of rectangle
                self.sg_current_polygon = [
                    [x1, y1],
                    [x2, y1],
                    [x2, y2],
                    [x1, y2]
                ]

                self._sg_update_polygon_display()
                self._sg_update_plot()

                # Auto-complete the rectangle
                self._sg_complete_polygon()
            else:
                self._sg_update_polygon_display()
                self._sg_update_plot()
        else:
            # Normal polygon mode: add vertex
            self._sg_add_polygon_vertex(x, y)

    def _sg_handle_circle_click(self, x, y):
        """Handle click for circle creation"""
        if self.sg_circle_center is None:
            # First click: set center
            self.sg_circle_center = (x, y)
            self.sg_circle_status.set("Move mouse to set radius, click to confirm")
            self._sg_update_circle_params_display()

            # Connect motion event for preview
            self.sg_circle_motion_cid = self.canvas.mpl_connect('motion_notify_event', self._sg_handle_circle_motion)
        else:
            # Second click: set radius and complete
            radius = np.sqrt((x - self.sg_circle_center[0])**2 + (y - self.sg_circle_center[1])**2)

            # Disconnect motion event
            if hasattr(self, 'sg_circle_motion_cid'):
                self.canvas.mpl_disconnect(self.sg_circle_motion_cid)

            # Complete the circle
            self._sg_complete_circle()

    def _sg_handle_circle_motion(self, event):
        """Handle mouse motion during circle creation to show preview"""
        if event.inaxes != self.ax or event.xdata is None or event.ydata is None:
            return

        if self.sg_circle_center is None:
            return

        # Calculate current radius
        radius = np.sqrt((event.xdata - self.sg_circle_center[0])**2 +
                        (event.ydata - self.sg_circle_center[1])**2)

        # Remove old preview
        if self.sg_circle_preview:
            self.sg_circle_preview.remove()

        # Draw new preview
        circle = plt.Circle(self.sg_circle_center, radius, color='red', fill=False,
                           linestyle='--', linewidth=2, alpha=0.7)
        self.sg_circle_preview = self.ax.add_patch(circle)

        # Update parameters display
        self._sg_update_circle_params_display()

        self.canvas.draw()

    def _sg_handle_move_press(self, x, y):
        """Handle mouse press for moving obstacle"""
        # Find which obstacle was clicked
        obstacle_index = self._sg_find_obstacle_at_point(x, y)

        if obstacle_index is not None:
            self.sg_move_obstacle_index = obstacle_index
            self.sg_move_start_pos = (x, y)
            self.sg_move_status.set(f"Moving obstacle {obstacle_index + 1}, drag to new position")

            # Connect motion and release events
            self.sg_move_motion_cid = self.canvas.mpl_connect('motion_notify_event', self._sg_handle_move_motion)
            self.sg_move_release_cid = self.canvas.mpl_connect('button_release_event', self._sg_handle_move_release)
        else:
            self.sg_move_status.set("No obstacle found at click position")

    def _sg_handle_move_motion(self, event):
        """Handle mouse motion during obstacle move"""
        if event.inaxes != self.ax or event.xdata is None or event.ydata is None:
            return

        if self.sg_move_obstacle_index is None or self.sg_move_start_pos is None:
            return

        # Calculate offset
        dx = event.xdata - self.sg_move_start_pos[0]
        dy = event.ydata - self.sg_move_start_pos[1]

        # Update plot with preview
        self._sg_update_plot_with_move_preview(self.sg_move_obstacle_index, dx, dy)

    def _sg_handle_move_release(self, event):
        """Handle mouse release after moving obstacle"""
        if event.inaxes != self.ax or event.xdata is None or event.ydata is None:
            return

        # Disconnect motion events
        if hasattr(self, 'sg_move_motion_cid'):
            self.canvas.mpl_disconnect(self.sg_move_motion_cid)
        if hasattr(self, 'sg_move_release_cid'):
            self.canvas.mpl_disconnect(self.sg_move_release_cid)

        # Calculate final offset
        dx = event.xdata - self.sg_move_start_pos[0]
        dy = event.ydata - self.sg_move_start_pos[1]

        # Show confirmation frame at bottom of tab
        self.sg_move_confirm_frame.pack(side=tk.BOTTOM, fill=tk.X, padx=5, pady=5)
        self.sg_move_status.set(f"Obstacle moved by ({dx:.2f}, {dy:.2f}). Confirm or cancel below.")

        # Keep the preview visible until user confirms or cancels
        # The offset is stored for later use
        self.sg_pending_move_offset = (dx, dy)

    def _sg_handle_right_click(self, x, y, event):
        """Handle right-click to show context menu for obstacle operations"""
        # Create context menu
        menu = tk.Menu(self.master, tearoff=0)

        # Check if move mode is currently active
        if self.sg_obstacle_mode == 'move':
            # Show move mode specific options (available anywhere)
            menu.add_command(
                label="Confirm Move",
                command=self._sg_confirm_move
            )
            menu.add_command(
                label="Cancel Move",
                command=self._sg_cancel_move
            )
            menu.add_separator()
            menu.add_command(
                label="Disable Move Mode",
                command=self._sg_toggle_move_state
            )
        else:
            # Find obstacle at click position for normal operations
            obstacle_index = self._sg_find_obstacle_at_point(x, y)

            if obstacle_index is not None:
                # Show normal obstacle operation options
                menu.add_command(
                    label="Move Obstacle",
                    command=lambda: self._sg_switch_to_move_mode(obstacle_index)
                )
                menu.add_separator()
                menu.add_command(
                    label="Remove Obstacle",
                    command=lambda: self._sg_remove_obstacle(obstacle_index)
                )
                menu.add_command(
                    label="Duplicate Obstacle",
                    command=lambda: self._sg_duplicate_obstacle(obstacle_index)
                )
                menu.add_separator()
                menu.add_command(
                    label="Rotate 45° Clockwise",
                    command=lambda: self._sg_rotate_obstacle(obstacle_index, 45)
                )
                menu.add_command(
                    label="Rotate 90° Clockwise",
                    command=lambda: self._sg_rotate_obstacle(obstacle_index, 90)
                )
                menu.add_command(
                    label="Rotate 180°",
                    command=lambda: self._sg_rotate_obstacle(obstacle_index, 180)
                )
            else:
                # No obstacle at click position and not in move mode - don't show menu
                return

        # Convert matplotlib event coordinates to screen coordinates
        # We need to post the menu at the actual mouse position
        try:
            # Get the canvas widget position
            canvas_widget = self.canvas.get_tk_widget()
            x_screen = canvas_widget.winfo_rootx() + int(event.x)
            y_screen = canvas_widget.winfo_rooty() + int(event.y)
            menu.tk_popup(x_screen, y_screen)
        finally:
            menu.grab_release()

    def _sg_switch_to_move_mode(self, obstacle_index):
        """Switch to move obstacle tab and enable move mode for the selected obstacle"""
        # Switch to the Move Obstacle tab (index 2)
        # This will trigger _sg_obstacle_tab_changed which disables all modes
        self.sg_obstacle_notebook.select(2)

        # Now enable move mode AFTER the tab change event has fired
        # Use after_idle to ensure the tab change event completes first
        def enable_move_mode():
            self._sg_disable_all_obstacle_modes()
            self.sg_obstacle_mode = 'move'
            self.sg_move_button.config(text="Disable Move Mode")

            # Disable robot control if active
            if hasattr(self, 'sg_robot_control_enabled') and self.sg_robot_control_enabled:
                self.sg_robot_control_enabled = False
                self.sg_robot_control_button.config(text="Enable Robot Control")

            # Update status to indicate which obstacle is selected
            self.sg_move_status.set(f"Ready to move obstacle {obstacle_index + 1}. Click and drag to move it.")

        # Schedule the mode activation after the tab change event completes
        self.master.after_idle(enable_move_mode)

        # Store the selected obstacle index for reference
        self.sg_selected_obstacle_for_move = obstacle_index

    def _sg_on_scroll(self, event):
        """Handle mouse scroll for zooming"""
        if event.inaxes != self.ax:
            return

        # Only handle scroll when we're in scenario generator mode
        # (Check is handled by main GUI)

        scale_factor = 1.1
        if event.button == 'up':
            scale_factor = 1 / scale_factor

        xlim = self.ax.get_xlim()
        ylim = self.ax.get_ylim()

        xdata = event.xdata
        ydata = event.ydata

        new_xlim = [xdata - (xdata - xlim[0]) * scale_factor,
                   xdata - (xdata - xlim[1]) * scale_factor]
        new_ylim = [ydata - (ydata - ylim[0]) * scale_factor,
                   ydata - (ydata - ylim[1]) * scale_factor]

        self.ax.set_xlim(new_xlim)
        self.ax.set_ylim(new_ylim)
        self.canvas.draw()

    # === Obstacle Operations ===

    def _sg_remove_obstacle(self, index):
        """Remove an obstacle by index"""
        try:
            if not self.sg_basefile or 'environment' not in self.sg_basefile:
                return

            obstacles = self.sg_basefile['environment'].get('obstacles', [])

            if 0 <= index < len(obstacles):
                # Remove from basefile
                removed_obs = obstacles.pop(index)

                # Reload scenario to update visualization
                self._sg_load_scenario(self.sg_basefile)

                # Show confirmation
                obs_type = removed_obs.get('type', 'Unknown')
                print(f"Removed {obs_type} obstacle at index {index}")
        except Exception as e:
            messagebox.showerror("Error", f"Failed to remove obstacle: {e}")

    def _sg_duplicate_obstacle(self, index):
        """Duplicate an obstacle by index, placing it slightly to the right"""
        try:
            if not self.sg_basefile or 'environment' not in self.sg_basefile:
                return

            obstacles = self.sg_basefile['environment'].get('obstacles', [])

            if 0 <= index < len(obstacles):
                # Create a deep copy of the obstacle
                original_obs = obstacles[index]
                duplicated_obs = copy.deepcopy(original_obs)

                # Offset value (shift right)
                offset_x = 20.0

                # Apply offset based on obstacle type
                if duplicated_obs['type'] == 'Polygon':
                    # Shift all vertices to the right
                    for vertex in duplicated_obs['vertices']:
                        vertex[0] += offset_x

                elif duplicated_obs['type'] == 'Circle':
                    # Shift center to the right
                    duplicated_obs['center'][0] += offset_x

                # Add the duplicated obstacle after the original
                obstacles.insert(index + 1, duplicated_obs)

                # Reload scenario to update visualization
                self._sg_load_scenario(self.sg_basefile)

                # Show confirmation
                obs_type = duplicated_obs.get('type', 'Unknown')
                print(f"Duplicated {obs_type} obstacle at index {index}")
        except Exception as e:
            messagebox.showerror("Error", f"Failed to duplicate obstacle: {e}")

    def _sg_rotate_obstacle(self, index, angle_degrees):
        """Rotate an obstacle by the specified angle (clockwise) about its centroid"""
        try:
            if not self.sg_basefile or 'environment' not in self.sg_basefile:
                return

            obstacles = self.sg_basefile['environment'].get('obstacles', [])

            if 0 <= index < len(obstacles):
                obstacle = obstacles[index]

                # Convert angle to radians (negative for clockwise)
                angle_rad = -np.deg2rad(angle_degrees)

                if obstacle['type'] == 'Polygon':
                    # Calculate centroid of polygon
                    vertices = np.array(obstacle['vertices'])
                    centroid_x = np.mean(vertices[:, 0])
                    centroid_y = np.mean(vertices[:, 1])

                    # Rotation matrix
                    cos_angle = np.cos(angle_rad)
                    sin_angle = np.sin(angle_rad)

                    # Rotate each vertex about the centroid
                    for vertex in obstacle['vertices']:
                        # Translate to origin
                        x = vertex[0] - centroid_x
                        y = vertex[1] - centroid_y

                        # Apply rotation
                        new_x = x * cos_angle - y * sin_angle
                        new_y = x * sin_angle + y * cos_angle

                        # Translate back
                        vertex[0] = new_x + centroid_x
                        vertex[1] = new_y + centroid_y

                elif obstacle['type'] == 'Circle':
                    # Circles are rotationally symmetric, so rotation has no effect
                    print(f"Circle obstacles are rotationally symmetric - no change needed")
                    return

                # Reload scenario to update visualization
                self._sg_load_scenario(self.sg_basefile)

                # Show confirmation
                obs_type = obstacle.get('type', 'Unknown')
                print(f"Rotated {obs_type} obstacle at index {index} by {angle_degrees}° clockwise")
        except Exception as e:
            messagebox.showerror("Error", f"Failed to rotate obstacle: {e}")

    def _sg_find_obstacle_at_point(self, x, y):
        """Find which obstacle contains the given point"""
        if not self.sg_basefile or 'environment' not in self.sg_basefile:
            return None

        obstacles = self.sg_basefile['environment'].get('obstacles', [])

        for i, obs in enumerate(obstacles):
            if self._sg_point_in_obstacle(obs, x, y):
                return i

        return None

    def _sg_point_in_obstacle(self, obstacle, x, y):
        """Check if point (x, y) is inside the obstacle"""
        try:
            if obstacle['type'] == 'Polygon':
                # Use matplotlib path to check if point is in polygon
                from matplotlib.path import Path
                vertices = [(v[0], v[1]) for v in obstacle['vertices']]
                path = Path(vertices)
                return path.contains_point((x, y))

            elif obstacle['type'] == 'Circle':
                # Check if point is within circle
                cx, cy = obstacle['center']
                radius = obstacle['radius']
                distance = np.sqrt((x - cx)**2 + (y - cy)**2)
                return distance <= radius

        except Exception as e:
            print(f"Error checking point in obstacle: {e}")
            return False

        return False

    def _sg_update_plot_with_move_preview(self, obstacle_index, dx, dy):
        """Update plot showing obstacle move preview"""
        if not self.sg_motion_planner:
            return

        try:
            self.ax.clear()

            # Draw environment and robot
            self.sg_motion_planner.visualizer.visualize_environment(
                axes=self.ax,
                visualize_start_and_goal=True,
                env=self.sg_motion_planner.environment
            )
            self.sg_motion_planner.visualizer.visualize_robot(
                self.sg_robot,
                axes=self.ax
            )
            self.sg_motion_planner.visualizer.visualize_goal_radius(
                self.sg_robot,
                axes=self.ax,
                angular_tolerence=self.sg_motion_planner.building_blocks.goal_orientation_tolerance_angle,
                goal_radius=self.sg_motion_planner.building_blocks.goal_tolerance_radius
            )

            # Draw obstacles (use sg_obstacles which are proper obstacle objects, not dicts)
            if hasattr(self, 'sg_obstacles') and self.sg_obstacles:
                for i, obs in enumerate(self.sg_obstacles):
                    if i == obstacle_index:
                        # Get corresponding dict from basefile to create preview
                        obs_dict = self.sg_basefile['environment']['obstacles'][i]
                        moved_obs = self._sg_create_moved_obstacle(obs_dict, dx, dy)
                        self._sg_plot_obstacle_preview(moved_obs, 'red', '--')
                    else:
                        # Draw normal obstacle using obstacle object
                        try:
                            if isinstance(obs, dict):
                                print(f"Warning: Found dict in sg_obstacles[{i}], skipping in move preview")
                                continue
                            if not hasattr(obs, 'shape'):
                                print(f"Warning: Obstacle[{i}] missing 'shape' attribute in move preview")
                                continue
                            self.sg_motion_planner.visualizer.plot_obstacle(obs, self.ax)
                        except AttributeError as e:
                            print(f"Error plotting obstacle[{i}] in move preview: {e} (type: {type(obs).__name__})")
                        except Exception as e:
                            print(f"Error plotting obstacle[{i}] in move preview: {e}")

            self.ax.set_title(f"Moving Obstacle {obstacle_index + 1} - Preview")
            self.ax.grid(True, alpha=0.3)
            self.canvas.draw()

        except Exception as e:
            print(f"Error updating plot with move preview: {e}")

    def _sg_create_moved_obstacle(self, obstacle, dx, dy):
        """Create a copy of obstacle with offset applied"""
        moved = copy.deepcopy(obstacle)

        if moved['type'] == 'Polygon':
            # Handle vertices that might be numpy arrays or lists
            new_vertices = []
            for v in moved['vertices']:
                v_array = np.array(v).flatten()
                if len(v_array) >= 2:
                    new_vertices.append([float(v_array[0] + dx), float(v_array[1] + dy)])
            moved['vertices'] = new_vertices

        elif moved['type'] == 'Circle':
            # Handle center that might be numpy array or list
            center = np.array(moved['center']).flatten()
            if len(center) >= 2:
                moved['center'] = [float(center[0] + dx), float(center[1] + dy)]

        return moved

    def _sg_plot_obstacle_preview(self, obstacle, color, linestyle):
        """Plot an obstacle in preview style"""
        if obstacle['type'] == 'Polygon':
            vertices = obstacle['vertices']
            xs = [v[0] for v in vertices] + [vertices[0][0]]
            ys = [v[1] for v in vertices] + [vertices[0][1]]
            self.ax.plot(xs, ys, color=color, linestyle=linestyle, linewidth=2, alpha=0.7)
            self.ax.fill(xs, ys, color=color, alpha=0.2)

        elif obstacle['type'] == 'Circle':
            circle = plt.Circle(obstacle['center'], obstacle['radius'],
                              color=color, fill=False, linestyle=linestyle,
                              linewidth=2, alpha=0.7)
            self.ax.add_patch(circle)

    def _sg_confirm_move(self):
        """Confirm the obstacle move"""
        if self.sg_move_obstacle_index is None or not hasattr(self, 'sg_pending_move_offset'):
            return

        try:
            # Apply the move to the obstacle
            obstacles = self.sg_basefile['environment']['obstacles']
            dx, dy = self.sg_pending_move_offset

            # Save obstacle index before clearing (for the success message)
            moved_index = self.sg_move_obstacle_index

            obstacle = obstacles[self.sg_move_obstacle_index]
            if obstacle['type'] == 'Polygon':
                # Handle vertices that might be numpy arrays or lists
                new_vertices = []
                for v in obstacle['vertices']:
                    # Convert to numpy array if needed
                    v_array = np.array(v).flatten()
                    if len(v_array) >= 2:
                        new_vertices.append([float(v_array[0] + dx), float(v_array[1] + dy)])
                    else:
                        print(f"Warning: Invalid vertex {v}, skipping")
                obstacle['vertices'] = new_vertices

            elif obstacle['type'] == 'Circle':
                # Handle center that might be numpy array or list
                center = np.array(obstacle['center']).flatten()
                if len(center) >= 2:
                    obstacle['center'] = [float(center[0] + dx), float(center[1] + dy)]
                else:
                    raise ValueError(f"Invalid center: {obstacle['center']}")

            # Reload scenario
            self._sg_load_scenario(self.sg_basefile)

            # Reset move state
            self._sg_clear_move_preview()
            self.sg_move_confirm_frame.pack_forget()
            self.sg_move_status.set("Move confirmed! Click and drag another obstacle")

            messagebox.showinfo("Move Confirmed", f"Obstacle {moved_index + 1} moved successfully")

        except Exception as e:
            messagebox.showerror("Error", f"Could not move obstacle: {e}\n{traceback.format_exc()}")

        self._sg_clear_button_focus()

    def _sg_cancel_move(self):
        """Cancel the obstacle move"""
        self._sg_clear_move_preview()
        self.sg_move_confirm_frame.pack_forget()
        self.sg_move_status.set("Move canceled. Click and drag an obstacle")
        self._sg_update_plot()
        self._sg_clear_button_focus()

    def _sg_clear_move_preview(self):
        """Clear move preview state"""
        self.sg_move_obstacle_index = None
        self.sg_move_start_pos = None
        if hasattr(self, 'sg_pending_move_offset'):
            delattr(self, 'sg_pending_move_offset')

        # Disconnect any active motion events
        if hasattr(self, 'sg_move_motion_cid'):
            try:
                self.canvas.mpl_disconnect(self.sg_move_motion_cid)
            except:
                pass
        if hasattr(self, 'sg_move_release_cid'):
            try:
                self.canvas.mpl_disconnect(self.sg_move_release_cid)
            except:
                pass

    def _sg_complete_circle(self):
        """Complete circle creation and add it as an obstacle"""
        if self.sg_circle_center is None:
            messagebox.showwarning("Invalid Circle", "No center point set")
            return

        # Calculate radius from preview circle if it exists
        if self.sg_circle_preview:
            radius = self.sg_circle_preview.radius
        else:
            messagebox.showwarning("Invalid Circle", "No radius set")
            return

        try:
            # Add circle to environment
            if self.sg_basefile and 'environment' in self.sg_basefile:
                if 'obstacles' not in self.sg_basefile['environment']:
                    self.sg_basefile['environment']['obstacles'] = []

                obstacle = {
                    "type": "Circle",
                    "center": list(self.sg_circle_center),
                    "radius": float(radius)
                }

                self.sg_basefile['environment']['obstacles'].append(obstacle)

                # Reset circle state BEFORE reloading (to avoid issues with artist removal)
                self.sg_circle_center = None
                self.sg_circle_preview = None  # Just set to None, don't try to remove (reload will clear it)

                # Disconnect motion event if connected
                if hasattr(self, 'sg_circle_motion_cid'):
                    try:
                        self.canvas.mpl_disconnect(self.sg_circle_motion_cid)
                    except:
                        pass

                # Reload scenario with new obstacle (this will redraw and clear all previews)
                self._sg_load_scenario(self.sg_basefile)

                self.sg_circle_status.set("Circle added! Click to start another")
                self._sg_update_circle_params_display()

                messagebox.showinfo("Circle Added", f"Circle with radius {radius:.2f} added to environment")

        except Exception as e:
            messagebox.showerror("Error", f"Could not add circle: {e}\n{traceback.format_exc()}")

        self._sg_clear_button_focus()

    def _sg_cancel_circle(self):
        """Cancel circle creation"""
        self.sg_circle_center = None

        # Try to remove preview circle safely
        if self.sg_circle_preview:
            try:
                self.sg_circle_preview.remove()
            except:
                pass  # Ignore errors if artist was already removed
            self.sg_circle_preview = None

        # Disconnect motion event if connected
        if hasattr(self, 'sg_circle_motion_cid'):
            try:
                self.canvas.mpl_disconnect(self.sg_circle_motion_cid)
            except:
                pass

        self.sg_circle_status.set("Circle canceled. Click 'Start' to begin")
        self._sg_update_circle_params_display()
        self._sg_update_plot()
        self._sg_clear_button_focus()

    # === Random Obstacle Generation ===

    def _sg_generate_random_obstacles(self):
        """Generate random obstacles based on parameters"""
        # Validate parameters
        if not self.sg_random_gen_circles.get() and not self.sg_random_gen_polygons.get():
            messagebox.showwarning("No Types Selected", "Please select at least one obstacle type (circles or polygons)")
            return

        min_radius = self.sg_random_min_radius.get()
        max_radius = self.sg_random_max_radius.get()
        min_sides = self.sg_random_min_sides.get()
        max_sides = self.sg_random_max_sides.get()

        if min_radius >= max_radius:
            messagebox.showwarning("Invalid Radius", "Min radius must be less than max radius")
            return

        if min_sides >= max_sides:
            messagebox.showwarning("Invalid Sides", "Min sides must be less than max sides")
            return

        # Reset stop flag
        self.sg_random_generation_stop = False

        # Disable generate button, enable stop button
        self.sg_random_generate_button.config(state='disabled')
        self.sg_random_stop_button.config(state='normal')

        # Run generation in thread to keep UI responsive
        thread = threading.Thread(target=self._sg_random_generation_thread, daemon=True)
        thread.start()

    def _sg_random_generation_thread(self):
        """Thread function for random obstacle generation

        For each generated obstacle, tests it using the C++ path_test binary:
        - Tests initial configuration only (if no actions exist)
        - Tests initial + action sequence (if actions exist)
        """
        try:
            # Ensure path_test binary is compiled
            try:
                from tests.utilities.utils import find_and_compile_cpp_binary
                binary_path = find_and_compile_cpp_binary('path_test', 'path_test.cpp', verbose=False)
            except Exception as e:
                self.master.after(0, lambda: self.sg_random_status.set("Error: Failed to compile C++ test"))
                self.master.after(0, lambda: messagebox.showerror("Compilation Error",
                    f"Failed to compile C++ path test:\n{e}\n\nCannot generate obstacles safely."))
                return

            # Get generation parameters
            density = self.sg_random_density.get()
            margin = self.sg_random_margin.get()
            min_radius = self.sg_random_min_radius.get()
            max_radius = self.sg_random_max_radius.get()
            min_sides = self.sg_random_min_sides.get()
            max_sides = self.sg_random_max_sides.get()
            gen_circles = self.sg_random_gen_circles.get()
            gen_polygons = self.sg_random_gen_polygons.get()

            # Get environment borders
            borders = self.sg_basefile['environment']['borders']
            x_min, x_max, y_min, y_max = borders
            total_area = (x_max - x_min) * (y_max - y_min)
            target_obstacle_area = total_area * density

            print(f"[Generation Started]")
            print(f"  Density: {density}")
            print(f"  Margin: {margin}")
            print(f"  Radius range: {min_radius} - {max_radius}")
            print(f"  Environment: [{x_min}, {x_max}] x [{y_min}, {y_max}]")
            print(f"  Total area: {total_area}")
            print(f"  Target obstacle area: {target_obstacle_area}")
            print(f"  Circles: {gen_circles}, Polygons: {gen_polygons}")
            print(f"  Actions performed: {len(self.sg_actions_performed) if hasattr(self, 'sg_actions_performed') else 0}")

            # Calculate current obstacles area
            current_area = 0
            if hasattr(self, 'sg_obstacles') and self.sg_obstacles:
                for obs in self.sg_obstacles:
                    current_area += obs.shape.area

            # Generation loop
            generated_count = 0
            max_attempts = 10000
            attempts = 0

            self.master.after(0, lambda: self.sg_random_status.set(f"Generating... {generated_count} obstacles"))

            while current_area < target_obstacle_area and attempts < max_attempts:
                if self.sg_random_generation_stop:
                    self.master.after(0, lambda c=generated_count: self.sg_random_status.set(f"Stopped. Generated {c} obstacles"))
                    break

                attempts += 1

                # Randomly choose obstacle type
                if gen_circles and gen_polygons:
                    is_circle = np.random.random() < 0.5
                elif gen_circles:
                    is_circle = True
                else:
                    is_circle = False

                # Generate random radius
                radius = np.random.uniform(min_radius, max_radius)

                # Generate random center within borders (with margin)
                center_x = np.random.uniform(x_min + margin, x_max - margin)
                center_y = np.random.uniform(y_min + margin, y_max - margin)

                # Create obstacle geometry
                if is_circle:
                    obstacle_data = {
                        "type": "Circle",
                        "center": [float(center_x), float(center_y)],
                        "radius": float(radius)
                    }
                else:
                    # Generate random polygon
                    num_sides = np.random.randint(min_sides, max_sides + 1)
                    angles = np.linspace(0, 2 * np.pi, num_sides, endpoint=False)
                    angles += np.random.uniform(-0.2, 0.2, num_sides)
                    radii = radius + np.random.uniform(-radius * 0.3, radius * 0.3, num_sides)
                    vertices = [(center_x + r * np.cos(a), center_y + r * np.sin(a))
                               for a, r in zip(angles, radii)]
                    obstacle_data = {
                        "type": "Polygon",
                        "vertices": [[float(x), float(y)] for x, y in vertices]
                    }

                # Check if new obstacle intersects with existing obstacles
                from shapely.geometry import Point, Polygon as ShapelyPolygon

                # Create Shapely geometry for the new obstacle
                if obstacle_data["type"] == "Circle":
                    new_shape = Point(obstacle_data["center"]).buffer(obstacle_data["radius"])
                else:
                    new_shape = ShapelyPolygon(obstacle_data["vertices"])

                # Check intersection with existing obstacles
                intersects_existing = False
                if hasattr(self, 'sg_obstacles') and self.sg_obstacles:
                    for existing_obs in self.sg_obstacles:
                        if hasattr(existing_obs, 'shape') and new_shape.intersects(existing_obs.shape):
                            intersects_existing = True
                            break

                # Skip this obstacle if it intersects with existing ones
                if intersects_existing:
                    continue

                # Test obstacle using C++ path_test
                # Create temporary scenario with EMPTY obstacles list, then add only the new obstacle
                # This ensures we're testing if the robot + path collides with JUST this new obstacle
                clean_scenario = self._sg_clean_scenario_for_json(self.sg_basefile)
                clean_scenario['environment']['obstacles'] = [obstacle_data]  # Only test new obstacle

                # Save to temporary file
                with tempfile.NamedTemporaryFile(mode='w', suffix='.json', delete=False) as f:
                    json.dump(clean_scenario, f, indent=4, default=str)
                    temp_scenario_file = f.name

                try:
                    # Build command: path_test <scenario_file> [action1 action2 ...]
                    cmd = [binary_path, temp_scenario_file]

                    # Add actions if any exist
                    # Convert action strings from "extend_0" format to "E" format for C++
                    if hasattr(self, 'sg_actions_performed') and self.sg_actions_performed:
                        action_map = {
                            'extend': 'E',
                            'retract': 'C',
                            'bend_positive': 'B',
                            'bend_negative': 'MB',
                        }
                        for action in self.sg_actions_performed:
                            # Extract action type from strings like "extend_0" or just "E"
                            action_str = action.name if hasattr(action, 'name') else str(action)
                            # If it contains underscore, extract the action part before underscore
                            if '_' in action_str:
                                action_type = action_str.split('_')[0]
                                # Convert to short form if needed
                                if action_type in action_map:
                                    action_str = action_map[action_type]
                            cmd.append(action_str)

                    # Run C++ path test
                    result = subprocess.run(
                        cmd,
                        capture_output=True,
                        text=True,
                        timeout=5
                    )

                    # Check result
                    is_valid = (result.returncode == 0)

                except subprocess.TimeoutExpired:
                    is_valid = False
                except Exception as e:
                    print(f"Error testing obstacle: {e}")
                    is_valid = False

                finally:
                    try:
                        os.unlink(temp_scenario_file)
                    except:
                        pass

                # If valid, keep the obstacle
                if is_valid:
                    if 'obstacles' not in self.sg_basefile['environment']:
                        self.sg_basefile['environment']['obstacles'] = []

                    self.sg_basefile['environment']['obstacles'].append(obstacle_data)
                    current_area += (np.pi * radius**2) if is_circle else 0  # Approximate area
                    generated_count += 1

                    # Update status
                    self.master.after(0, lambda c=generated_count, a=attempts:
                        self.sg_random_status.set(f"Generating... {c} obstacles ({a} attempts)"))

                    # Reload scenario to show new obstacle
                    self.master.after(0, lambda: self._sg_load_scenario(self.sg_basefile))

            # Show completion message
            if self.sg_random_generation_stop:
                message = f"Generation stopped. Added {generated_count} obstacles."
            elif attempts >= max_attempts:
                message = f"Reached max attempts. Added {generated_count} obstacles."
            else:
                message = f"Generation complete. Added {generated_count} obstacles."

            self.master.after(0, lambda m=message: self.sg_random_status.set(m))
            self.master.after(0, lambda m=message, c=generated_count: messagebox.showinfo("Generation Complete", m))

        except Exception as e:
            error_msg = f"Error during generation: {e}\n{traceback.format_exc()}"
            self.master.after(0, lambda: self.sg_random_status.set("Error during generation"))
            self.master.after(0, lambda: messagebox.showerror("Generation Error", error_msg))

        finally:
            # Re-enable generate button, disable stop button
            self.master.after(0, lambda: self.sg_random_generate_button.config(state='normal'))
            self.master.after(0, lambda: self.sg_random_stop_button.config(state='disabled'))

    def _sg_stop_random_generation(self):
        """Stop random obstacle generation"""
        self.sg_random_generation_stop = True
        self.sg_random_status.set("Stopping generation...")

    def _sg_update_circle_params_display(self):
        """Update the circle parameters text display"""
        if not hasattr(self, 'sg_circle_params_text'):
            return

        self.sg_circle_params_text.delete(1.0, tk.END)

        if self.sg_circle_center:
            text = f"Center: ({self.sg_circle_center[0]:.2f}, {self.sg_circle_center[1]:.2f})\n"

            if self.sg_circle_preview:
                radius = self.sg_circle_preview.radius
                text += f"Radius: {radius:.2f}\n"
                text += f"Area: {np.pi * radius**2:.2f}"
            else:
                text += "Radius: (move mouse to set)"
        else:
            text = "No circle in progress"

        self.sg_circle_params_text.insert(1.0, text)

    def _sg_update_polygon_display(self):
        """Update the polygon vertices display"""
        vertices_text = ""
        for i, vertex in enumerate(self.sg_current_polygon):
            vertices_text += f"Vertex {i+1}: ({vertex[0]:.2f}, {vertex[1]:.2f})\n"

        self.sg_polygon_text.delete(1.0, tk.END)
        self.sg_polygon_text.insert(1.0, vertices_text)

    # === Robot Actions (deprecated, kept for compatibility) ===

    def _sg_add_action(self):
        """Add a robot action"""
        # This method is deprecated - actions are now tracked internally
        # and waypoints are used for path planning
        pass

    def _sg_navigate_step(self, direction):
        """Navigate through robot action steps (deprecated)"""
        # Deprecated - actions replaced by waypoints
        pass

    def _sg_update_robot_to_current_action(self):
        """Update robot state to match the current action (deprecated)"""
        # Deprecated - actions replaced by waypoints
        pass

    def _sg_update_current_action(self, event=None):
        """Update current action based on listbox selection (deprecated)"""
        # Deprecated - actions replaced by waypoints
        pass

    def _sg_clean_scenario_for_json(self, scenario):
        """Recursively clean a scenario dictionary to ensure all numeric values are valid JSON"""
        scenario = copy.deepcopy(scenario)

        def clean_value(val):
            """Clean a single value"""
            if isinstance(val, dict):
                return {k: clean_value(v) for k, v in val.items()}
            elif isinstance(val, (list, tuple)):
                return [clean_value(v) for v in val]
            elif isinstance(val, np.ndarray):
                # Convert numpy array to list
                return [clean_value(v) for v in val.tolist()]
            elif isinstance(val, (bool, np.bool_)):
                # Keep booleans as-is (they're JSON-serializable)
                return bool(val)
            elif isinstance(val, (int, np.integer)):
                # Convert to Python int
                return int(val)
            elif isinstance(val, (float, np.floating)):
                # Convert to Python float
                val = float(val)
                # Check for non-finite values
                if not np.isfinite(val):
                    return 0.0  # Replace NaN/inf with 0
                return val
            else:
                return val

        return clean_value(scenario)

    # === Waypoint Management ===

    def _sg_add_waypoint(self):
        """Add current robot pose as a waypoint"""
        if not self.sg_robot:
            messagebox.showwarning("No Robot", "No robot loaded. Load a scenario first.")
            return

        try:
            # Get link number from spinbox (-1 means end-effector)
            link_num = self.sg_waypoint_link_var.get()

            # Get position and orientation for the specified link
            if link_num == -1:
                # End-effector
                position, orientation = self.sg_robot.get_end_effector_position_orientation()
            else:
                # Specific link (1-indexed: 1 means first link, etc.)
                link_idx = link_num - 1
                if link_idx < 0 or link_idx >= len(self.sg_robot.links):
                    messagebox.showerror("Invalid Link", f"Link {link_num} does not exist. Robot has {len(self.sg_robot.links)} links (1-{len(self.sg_robot.links)}).")
                    return

                # Get link pose
                link = self.sg_robot.links[link_idx]
                position = link.position
                orientation = link.orientation

            # Convert to lists and validate
            position = [float(x) for x in position]
            orientation = [float(x) for x in orientation]

            # Validate all values are finite
            if not all(np.isfinite(x) for x in position):
                messagebox.showerror("Invalid Position", f"Position contains invalid values: {position}")
                return
            if not all(np.isfinite(x) for x in orientation):
                messagebox.showerror("Invalid Orientation", f"Orientation contains invalid values: {orientation}")
                return

            # Create waypoint dictionary
            waypoint = {
                'position': position,
                'orientation': orientation,
                'link': link_num
            }

            # Add to waypoints list
            self.sg_waypoints.append(waypoint)

            # Update waypoints listbox
            self._sg_update_waypoints_table()

            # Update visualization
            self._sg_update_plot()

            print(f"Added waypoint {len(self.sg_waypoints)}: pos={position}, orient={orientation}, link={link_num}")

        except Exception as e:
            messagebox.showerror("Error", f"Failed to add waypoint: {e}")
            print(f"Error adding waypoint: {e}")

        self._sg_clear_button_focus()

    def _sg_remove_waypoint(self):
        """Remove selected waypoint from the list"""
        selection = self.sg_waypoints_listbox.curselection()
        if not selection:
            messagebox.showwarning("No Selection", "Please select a waypoint to remove.")
            return

        try:
            # Get selected index
            idx = selection[0]

            # Remove waypoint
            removed = self.sg_waypoints.pop(idx)

            # Update waypoints listbox
            self._sg_update_waypoints_table()

            # Update visualization
            self._sg_update_plot()

            print(f"Removed waypoint {idx + 1}: {removed}")

        except Exception as e:
            messagebox.showerror("Error", f"Failed to remove waypoint: {e}")
            print(f"Error removing waypoint: {e}")

        self._sg_clear_button_focus()

    def _sg_update_waypoints_table(self):
        """Update the waypoints listbox display"""
        self.sg_waypoints_listbox.delete(0, tk.END)
        for i, wp in enumerate(self.sg_waypoints):
            link_str = f"link {wp['link']}" if wp['link'] != -1 else "end-eff"
            pos = wp['position']
            self.sg_waypoints_listbox.insert(
                tk.END,
                f"WP {i+1} ({link_str}): ({pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f})"
            )

    # === Testing (deprecated - kept for reference) ===

    def _sg_test_path(self):
        """Test the current robot path using C++ collision detection (deprecated)"""
        # This method is kept for reference but is no longer used
        # Random generation now uses integrated collision testing
        pass

    def _sg_test_path_python(self):
        """Test the current robot path using Python collision detection (deprecated)"""
        # This method is kept for reference but is no longer used
        pass

    def _sg_execute_robot_action(self, action):
        """Execute a robot action (deprecated)"""
        # Deprecated - robot actions replaced by waypoints
        pass

    # === Keyboard Control ===

    def _sg_setup_key_bindings(self):
        """Setup initial key bindings for panning/zooming"""
        # Initial state: panning and zooming
        self.master.bind("<Up>", lambda _: self._sg_pan_view("up"))
        self.master.bind("<Down>", lambda _: self._sg_pan_view("down"))
        self.master.bind("<Left>", lambda _: self._sg_pan_view("left"))
        self.master.bind("<Right>", lambda _: self._sg_pan_view("right"))

    def _sg_toggle_robot_control(self):
        """Toggle between robot control and panning/zooming"""
        if self.sg_robot_control_enabled:
            # Disable robot control
            self.sg_robot_control_enabled = False
            self.sg_robot_control_button.config(text="Enable Robot Control")
            # Rebind to panning
            self.master.bind("<Up>", lambda _: self._sg_pan_view("up"))
            self.master.bind("<Down>", lambda _: self._sg_pan_view("down"))
            self.master.bind("<Left>", lambda _: self._sg_pan_view("left"))
            self.master.bind("<Right>", lambda _: self._sg_pan_view("right"))
            self.master.bind("<space>", lambda _: None)  # Disable space key

        else:
            # Enable robot control
            self.sg_robot_control_enabled = True
            self.sg_robot_control_button.config(text="Disable Robot Control")
            # Disable any obstacle creation mode if it's active
            if self.sg_obstacle_mode is not None:
                self._sg_disable_all_obstacle_modes()
            # Rebind to robot control
            self.master.bind("<Up>", lambda _: self._sg_perform_action_from_user_input("up"))
            self.master.bind("<Down>", lambda _: self._sg_perform_action_from_user_input("down"))
            self.master.bind("<Left>", lambda _: self._sg_perform_action_from_user_input("left"))
            self.master.bind("<Right>", lambda _: self._sg_perform_action_from_user_input("right"))
            self.master.bind("<space>", lambda _: self._sg_perform_action_from_user_input("space"))

        self._sg_clear_button_focus()

    def _sg_pan_view(self, direction):
        """Pan the view in the given direction"""
        if not self.ax:
            return

        xlim = self.ax.get_xlim()
        ylim = self.ax.get_ylim()
        pan_distance = (xlim[1] - xlim[0]) * 0.1  # 10% of current view

        if direction == "up":
            self.ax.set_ylim(ylim[0] + pan_distance, ylim[1] + pan_distance)
        elif direction == "down":
            self.ax.set_ylim(ylim[0] - pan_distance, ylim[1] - pan_distance)
        elif direction == "left":
            self.ax.set_xlim(xlim[0] - pan_distance, xlim[1] - pan_distance)
        elif direction == "right":
            self.ax.set_xlim(xlim[0] + pan_distance, xlim[1] + pan_distance)

        self.canvas.draw()

    def _sg_perform_action_from_user_input(self, direction):
        """Handle robot actions from keyboard input"""
        if not self.sg_robot_control_enabled:
            messagebox.showwarning("Control Disabled", "Robot control is currently disabled.")
            return

        try:
            Actions_MSR = import_actions_msr()
            if not Actions_MSR:
                messagebox.showerror("Import Error", "Actions_MSR not available")
                return

            if direction == "up":
                self._sg_execute_robot_action_enum(Actions_MSR.MF)
            elif direction == "down":
                self._sg_execute_robot_action_enum(Actions_MSR.MB)
            elif direction == "left":
                # Check if actuator orientation needs to be changed first
                if hasattr(self.sg_robot, 'actuator') and hasattr(self.sg_robot.actuator, 'is_oriented_right'):
                    if self.sg_robot.actuator.is_oriented_right:
                        self._sg_execute_robot_action_enum(Actions_MSR.O)
                self._sg_execute_robot_action_enum(Actions_MSR.B)
            elif direction == "right":
                # Check if actuator orientation needs to be changed first
                if hasattr(self.sg_robot, 'actuator') and hasattr(self.sg_robot.actuator, 'is_oriented_right'):
                    if not self.sg_robot.actuator.is_oriented_right:
                        self._sg_execute_robot_action_enum(Actions_MSR.O)
                self._sg_execute_robot_action_enum(Actions_MSR.B)
            elif direction == "space":
                # Check if current link is contracted - if not, contract it
                # Otherwise extend it
                current_link_index = self.sg_robot.actuator.current_link if hasattr(self.sg_robot, 'actuator') else 0
                if hasattr(self.sg_robot, 'links') and len(self.sg_robot.links) > current_link_index:
                    current_link = self.sg_robot.links[current_link_index]
                    if hasattr(current_link, 'state') and current_link.state != 'contracted':
                        # Link is not contracted, so contract it
                        self._sg_execute_robot_action_enum(Actions_MSR.C)
                    else:
                        # Link is contracted, so extend it
                        self._sg_execute_robot_action_enum(Actions_MSR.E)
                else:
                    # Default to extend if we can't determine state
                    self._sg_execute_robot_action_enum(Actions_MSR.E)
        except Exception as e:
            print(f"Error performing robot action {direction}: {e}")

    def _sg_execute_robot_action_enum(self, action_enum):
        """Execute a robot action using Actions_MSR enum"""
        try:
            if not self.sg_robot:
                return

            # Use the robot's do_action method
            success = self.sg_robot.do_action(action_enum)

            if success:
                # Add to actions performed list
                if self.sg_current_action < len(self.sg_actions_performed):
                    self.sg_actions_performed[self.sg_current_action] = action_enum
                else:
                    self.sg_actions_performed.insert(self.sg_current_action, action_enum)
                self.sg_current_action += 1

                # Update visualization and table
                self._sg_update_table()
                self._sg_update_plot()

            return success

        except Exception as e:
            print(f"Error executing robot action {action_enum}: {e}")
            return False

    def _sg_on_right_click(self, event):
        """Handle right-click for polygon menu (deprecated)"""
        # Replaced by _sg_handle_right_click
        pass

    def _sg_show_polygon_menu(self, event):
        """Show context menu for polygon operations (deprecated)"""
        # Replaced by integrated context menu in _sg_handle_right_click
        pass

    def _sg_add_polygon_vertex(self, x, y):
        """Add a vertex to the current polygon"""
        self.sg_current_polygon.append([x, y])
        self._sg_update_polygon_display()
        self._sg_update_plot()

    def _sg_complete_polygon(self):
        """Complete the current polygon and add it as an obstacle"""
        if len(self.sg_current_polygon) < 3:
            messagebox.showwarning("Invalid Polygon", "A polygon must have at least 3 vertices")
            return

        try:
            # Add polygon to environment
            if self.sg_basefile and 'environment' in self.sg_basefile:
                if 'obstacles' not in self.sg_basefile['environment']:
                    self.sg_basefile['environment']['obstacles'] = []

                # Create polygon obstacle - store vertices as simple lists
                vertices = []
                for vertex in self.sg_current_polygon:
                    # Convert to list of floats
                    vertices.append([float(vertex[0]), float(vertex[1])])

                obstacle = {
                    "type": "Polygon",
                    "vertices": vertices
                }

                self.sg_basefile['environment']['obstacles'].append(obstacle)

                # Clear current polygon before reloading
                num_vertices = len(vertices)
                self.sg_current_polygon = []
                self._sg_update_polygon_display()

                # Reload scenario with new obstacle
                self._sg_load_scenario(self.sg_basefile)

                messagebox.showinfo("Polygon Added", f"Polygon with {num_vertices} vertices added to environment")

        except Exception as e:
            messagebox.showerror("Error", f"Could not add polygon: {e}\n{traceback.format_exc()}")

        self._sg_clear_button_focus()

    def _sg_cancel_polygon(self):
        """Cancel the current polygon creation"""
        self.sg_current_polygon = []
        self._sg_update_polygon_display()
        self._sg_update_plot()
        messagebox.showinfo("Polygon Canceled", "Current polygon creation canceled")
        self._sg_clear_button_focus()
