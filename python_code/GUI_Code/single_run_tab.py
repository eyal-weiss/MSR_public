"""
Single Run Tab for MSR Motion Planning GUI

This module contains the SingleRunTab class which provides the main interface
for running single motion planning scenarios with live configuration editing.

Features:
- Scenario selection from file browser
- Dynamic configuration tabs generated from Motion_Planning_Parameters.json
- Live preview with debounced updates
- Configuration editing with dropdown, checkbox, number, text, and array fields
- Collision grid and results folder selection
- Run and Debug buttons for motion planning execution

EXTRACTION STATUS: COMPLETE ✓
All methods extracted from MotionPlanning_GUI.py (lines 820-5409)
"""

import tkinter as tk
from tkinter import ttk, filedialog, messagebox, scrolledtext
import os
import json
import copy
import sys
import shlex
import threading
import traceback

from .gui_utilities import (
    FONT_SIZE_SMALL, FONT_SIZE_NORMAL, FONT_SIZE_MEDIUM, FONT_FAMILY_DEFAULT,
    import_load_json, import_motion_planner, ScenarioEditorWindow
)


class SingleRunTab:
    """
    Single Run tab for the Motion Planning GUI

    Features:
    - Scenario selection and browsing
    - Dynamic configuration based on Motion_Planning_Parameters.json
    - Live preview with automatic updates
    - Support for multiple field types (dropdown, checkbox, number, text, array)
    - Collision grid and results folder configuration
    - Run and Debug execution modes
    """

    def __init__(self, parent, gui_state):
        """
        Initialize the Single Run tab

        Args:
            parent: Parent widget (typically a ttk.Notebook)
            gui_state: Shared GUI state object containing:
                - master: Root Tk window
                - canvas: Matplotlib canvas
                - ax: Matplotlib axes
                - scenarios_folder: Path to scenarios folder
                - config_options: Configuration options from JSON
                - current_scenario_path: Currently loaded scenario path
                - current_scenario_data: Currently loaded scenario data
                - current_motion_planner: Current motion planner instance
                - config_vars: Configuration variables dictionary
                - config_array_widgets: Array widget references
                - scenario_listbox: Scenario listbox reference
                - output_text: Output text widget reference
        """
        self.parent = parent
        self.gui_state = gui_state

        # Tab-specific state variables
        self._init_state()

    def _init_state(self):
        """Initialize tab-specific state variables"""
        # UI references
        self.folder_var = None
        self.collision_grid_var = None
        self.results_folder_var = None
        self.config_notebook = None
        self.output_text = None

        # State flags
        self._config_tabs_built = False
        self._loading_scenario = False
        self._preview_reload_timer = None

        # Last directories for file dialogs
        self.last_batch_scenarios_directory = None
        self.last_batch_collision_grid_file = None
        self.last_batch_results_directory = None

    def setup(self):
        """
        Create and configure the tab UI

        Returns:
            ttk.Frame: The configured tab frame
        """
        self.frame = ttk.Frame(self.parent)

        # Build UI components
        self._setup_single_run_tab()

        return self.frame

    def _setup_single_run_tab(self):
        """Setup the single run tab with scenario selection and dynamic configuration"""
        # Scenario Selection Section
        scenario_frame = ttk.LabelFrame(self.frame, text="Scenario Selection", padding=10)
        scenario_frame.pack(fill=tk.X, padx=5, pady=5)

        # Folder selection
        folder_frame = ttk.Frame(scenario_frame)
        folder_frame.pack(fill=tk.X, pady=(0, 5))

        ttk.Label(folder_frame, text="Scenarios Folder:").pack(side=tk.LEFT)
        self.folder_var = tk.StringVar(value=self.gui_state.scenarios_folder)
        folder_entry = ttk.Entry(folder_frame, textvariable=self.folder_var, state="readonly")
        folder_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(5, 5))

        ttk.Button(folder_frame, text="Browse", command=self._browse_scenarios_folder).pack(side=tk.RIGHT)

        # Scenario listbox
        listbox_frame = ttk.Frame(scenario_frame)
        listbox_frame.pack(fill=tk.BOTH, expand=True, pady=(5, 0))

        self.gui_state.scenario_listbox = tk.Listbox(listbox_frame, height=8, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        self.gui_state.scenario_listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.gui_state.scenario_listbox.bind('<<ListboxSelect>>', self._on_scenario_select)

        scenario_scrollbar = ttk.Scrollbar(listbox_frame, orient=tk.VERTICAL, command=self.gui_state.scenario_listbox.yview)
        scenario_scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.gui_state.scenario_listbox.config(yscrollcommand=scenario_scrollbar.set)

        # Scenario editing buttons
        button_frame = ttk.Frame(scenario_frame)
        button_frame.pack(fill=tk.X, pady=(5, 0))

        ttk.Button(button_frame, text="Edit Scenario", command=self._edit_scenario).pack(side=tk.LEFT, padx=(0, 5))
        ttk.Button(button_frame, text="Refresh List", command=self._refresh_scenarios).pack(side=tk.LEFT)

        # Dynamic Configuration Section with Tabs
        config_outer_frame = ttk.LabelFrame(self.frame, text="Run Configuration", padding=10)
        config_outer_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Create scrollable notebook for configuration tabs
        self.config_notebook = ttk.Notebook(config_outer_frame)
        self.config_notebook.pack(fill=tk.BOTH, expand=True)

        # Dictionary to store all dynamic field variables
        # Structure: {section_name: {field_name: tk.Variable}}
        self.gui_state.config_vars = {}

        # Dictionary to store field widgets for array types
        # Structure: {section_name: {field_name: {'widgets': [...], 'frame': Frame}}}
        self.gui_state.config_array_widgets = {}

        # Flag to track if config tabs have been built (lazy loading)
        self._config_tabs_built = False

        # Build dynamic configuration tabs lazily when tab is first shown
        # This improves startup time significantly
        # self._build_dynamic_config_tabs()  # Commented out - will be called lazily

        # Add special fields for collision grid and results folder
        special_frame = ttk.Frame(config_outer_frame)
        special_frame.pack(fill=tk.X, pady=(10, 0))

        # Row 1: Collision Detection Grid Location
        row1 = ttk.Frame(special_frame)
        row1.pack(fill=tk.X, pady=(0, 5))

        ttk.Label(row1, text="Collision Grid:").grid(row=0, column=0, sticky=tk.W, padx=(0, 5))
        self.collision_grid_var = tk.StringVar(value="")
        collision_entry = ttk.Entry(row1, textvariable=self.collision_grid_var, width=30)
        collision_entry.grid(row=0, column=1, columnspan=2, sticky=tk.W+tk.E, padx=(0, 5))
        ttk.Button(row1, text="Browse", command=self._browse_collision_grid).grid(row=0, column=3)
        row1.columnconfigure(1, weight=1)

        # Row 2: Results Folder
        row2 = ttk.Frame(special_frame)
        row2.pack(fill=tk.X, pady=(0, 5))

        ttk.Label(row2, text="Results Folder:").grid(row=0, column=0, sticky=tk.W, padx=(0, 5))
        # Set default results folder relative to GUI location
        default_results = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
        self.results_folder_var = tk.StringVar(value=default_results)
        results_entry = ttk.Entry(row2, textvariable=self.results_folder_var, width=30)
        results_entry.grid(row=0, column=1, columnspan=2, sticky=tk.W+tk.E, padx=(0, 5))
        ttk.Button(row2, text="Browse", command=self._browse_results_folder).grid(row=0, column=3)
        row2.columnconfigure(1, weight=1)

        # Run buttons frame
        buttons_frame = ttk.Frame(config_outer_frame)
        buttons_frame.pack(pady=10)

        # Run button
        run_button = ttk.Button(buttons_frame, text="Run Motion Planning", command=self._run_single_scenario, style="Accent.TButton")
        run_button.pack(side=tk.LEFT, padx=(0, 5))

        # Debug button
        debug_button = ttk.Button(buttons_frame, text="Debug Motion Planning", command=self._debug_single_scenario)
        debug_button.pack(side=tk.LEFT, padx=(5, 0))

        # Status and Output Section
        output_frame = ttk.LabelFrame(self.frame, text="Output & Status", padding=10)
        output_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        self.output_text = scrolledtext.ScrolledText(output_frame, height=8, wrap=tk.WORD, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_MEDIUM))
        self.output_text.pack(fill=tk.BOTH, expand=True)
        self.gui_state.output_text = self.output_text

    def _get_dynamic_section_map(self):
        """Get section map dynamically from config_options

        Maps GUI config section names to JSON scenario section names.
        Special handling for sections ending with _parameters:
        - run_parameters and parallel_parameters: Keep suffix in JSON (C++ expects it)
        - Other *_parameters sections: Strip suffix for JSON (e.g., "robot" not "robot_parameters")
        """
        section_map = {}

        if not hasattr(self.gui_state, 'config_options') or not self.gui_state.config_options:
            return section_map

        for key in self.gui_state.config_options.keys():
            if key == "run_configuration":
                section_map["run_parameters"] = "run_parameters"
            elif key.endswith("_parameters"):
                section_name = key[:-len("_parameters")]
                # Special case: run_parameters and parallel_parameters keep the suffix in JSON
                if key in ["run_parameters", "parallel_parameters"]:
                    section_map[section_name] = key
                else:
                    # Other sections strip the suffix (e.g., "robot_parameters" -> "robot")
                    section_map[section_name] = section_name
            elif key in ["description", "version", "default_values"]:
                continue

        return section_map

    def _build_dynamic_config_tabs(self):
        """Build configuration tabs dynamically from Motion_Planning_Parameters.json"""
        if not hasattr(self.gui_state, 'config_options') or not self.gui_state.config_options:
            # No config loaded, skip dynamic generation
            return

        # Dynamically discover all parameter sections from the JSON
        # Look for keys ending with "_parameters" or named "run_configuration"
        param_definitions = {}
        section_map = {}

        for key in self.gui_state.config_options.keys():
            if key == "run_configuration":
                # Special case: run_configuration maps to run_parameters
                param_definitions["run_parameters"] = self.gui_state.config_options[key]
                section_map["run_parameters"] = "Run Parameters"
            elif key.endswith("_parameters"):
                # Extract section name by removing "_parameters" suffix
                section_name = key[:-len("_parameters")]
                param_definitions[section_name] = self.gui_state.config_options[key]
                # Generate display name: convert snake_case to Title Case
                display_name = " ".join(word.capitalize() for word in section_name.split("_"))
                section_map[section_name] = display_name
            elif key in ["description", "version", "default_values"]:
                # Skip metadata keys
                continue

        # Get default values
        default_values = self.gui_state.config_options.get("default_values", {})

        # Build each section as a tab
        for section_key, section_title in section_map.items():
            param_defs = param_definitions.get(section_key, {})
            section_defaults = default_values.get(section_key, {})

            if not param_defs:
                continue

            # Create tab with scrollable content
            tab_frame = ttk.Frame(self.config_notebook)
            self.config_notebook.add(tab_frame, text=section_title)

            # Create canvas for scrolling
            canvas = tk.Canvas(tab_frame, highlightthickness=0)
            scrollbar = ttk.Scrollbar(tab_frame, orient="vertical", command=canvas.yview)
            scrollable_frame = ttk.Frame(canvas)

            scrollable_frame.bind(
                "<Configure>",
                lambda e, c=canvas: c.configure(scrollregion=c.bbox("all"))
            )

            canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
            canvas.configure(yscrollcommand=scrollbar.set)

            canvas.pack(side="left", fill="both", expand=True)
            scrollbar.pack(side="right", fill="y")

            # Enable mouse wheel scrolling
            def _on_mousewheel(event, c=canvas):
                c.yview_scroll(int(-1 * (event.delta / 120)), "units")
            canvas.bind_all("<MouseWheel>", _on_mousewheel)  # Windows
            canvas.bind_all("<Button-4>", lambda e, c=canvas: c.yview_scroll(-1, "units"))  # Linux scroll up
            canvas.bind_all("<Button-5>", lambda e, c=canvas: c.yview_scroll(1, "units"))  # Linux scroll down

            # Initialize section in config_vars
            self.gui_state.config_vars[section_key] = {}
            self.gui_state.config_array_widgets[section_key] = {}

            # Build fields for this section
            row = 0
            for field_name, field_config in param_defs.items():
                field_type = field_config.get("type", "unknown")
                label_text = field_config.get("label", field_name)
                description = field_config.get("description", "")
                # Get default value - handle case where section_defaults might not be a dict
                if isinstance(section_defaults, dict):
                    default_value = section_defaults.get(field_name, field_config.get("default"))
                else:
                    default_value = field_config.get("default")

                # Create field based on type
                if field_type == "dropdown":
                    self._create_dropdown_field(scrollable_frame, row, section_key, field_name,
                                               label_text, description, default_value, field_config)
                elif field_type == "checkbox":
                    self._create_checkbox_field(scrollable_frame, row, section_key, field_name,
                                                label_text, description, default_value)
                elif field_type == "number":
                    self._create_number_field(scrollable_frame, row, section_key, field_name,
                                              label_text, description, default_value, field_config)
                elif field_type == "array":
                    self._create_array_field(scrollable_frame, row, section_key, field_name,
                                             label_text, description, default_value, field_config)
                else:
                    # Unknown type - create as text entry
                    self._create_text_field(scrollable_frame, row, section_key, field_name,
                                           label_text, description, default_value)

                row += 1

    def _create_dropdown_field(self, parent, row, section, field_name, label, description, default, config):
        """Create a dropdown field"""
        # Label
        lbl = ttk.Label(parent, text=f"{label}:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        lbl.grid(row=row, column=0, sticky=tk.W, padx=5, pady=5)

        # Dropdown
        options = config.get("options", [])
        var = tk.StringVar(value=str(default) if default is not None else "")
        combo = ttk.Combobox(parent, textvariable=var, values=options, state="readonly",
                            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), width=25)
        combo.grid(row=row, column=1, sticky=tk.W+tk.E, padx=5, pady=5)

        # Description
        if description:
            desc_lbl = ttk.Label(parent, text=description, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL),
                                foreground="gray", wraplength=350)
            desc_lbl.grid(row=row, column=2, sticky=tk.W, padx=5, pady=5)

        self.gui_state.config_vars[section][field_name] = var

        # Add trace to reload preview on change
        var.trace_add('write', lambda *args: self._schedule_preview_reload())

        parent.columnconfigure(1, weight=1)

    def _create_checkbox_field(self, parent, row, section, field_name, label, description, default):
        """Create a checkbox field"""
        var = tk.BooleanVar(value=bool(default) if default is not None else False)
        cb = ttk.Checkbutton(parent, text=label, variable=var)
        cb.grid(row=row, column=0, columnspan=2, sticky=tk.W, padx=5, pady=5)

        # Description
        if description:
            desc_lbl = ttk.Label(parent, text=description, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL),
                                foreground="gray", wraplength=350)
            desc_lbl.grid(row=row, column=2, sticky=tk.W, padx=5, pady=5)

        self.gui_state.config_vars[section][field_name] = var

        # Add trace to reload preview on change
        var.trace_add('write', lambda *args: self._schedule_preview_reload())

    def _create_number_field(self, parent, row, section, field_name, label, description, default, config):
        """Create a number input field"""
        # Label
        lbl = ttk.Label(parent, text=f"{label}:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        lbl.grid(row=row, column=0, sticky=tk.W, padx=5, pady=5)

        # Entry
        var = tk.StringVar(value=str(default) if default is not None else "0")
        entry = ttk.Entry(parent, textvariable=var, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), width=25)
        entry.grid(row=row, column=1, sticky=tk.W+tk.E, padx=5, pady=5)

        # Description (include min/max/step info if available)
        desc_parts = []
        if description:
            desc_parts.append(description)
        min_val = config.get("min")
        max_val = config.get("max")
        step = config.get("step")
        if min_val is not None or max_val is not None:
            range_str = f"Range: [{min_val if min_val is not None else '-∞'}, {max_val if max_val is not None else '∞'}]"
            desc_parts.append(range_str)
        if step is not None:
            desc_parts.append(f"Step: {step}")

        if desc_parts:
            desc_lbl = ttk.Label(parent, text=" | ".join(desc_parts),
                                font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL),
                                foreground="gray", wraplength=350)
            desc_lbl.grid(row=row, column=2, sticky=tk.W, padx=5, pady=5)

        self.gui_state.config_vars[section][field_name] = var

        # Add trace to reload preview on change
        var.trace_add('write', lambda *args: self._schedule_preview_reload())

        parent.columnconfigure(1, weight=1)

    def _create_text_field(self, parent, row, section, field_name, label, description, default):
        """Create a text input field"""
        # Label
        lbl = ttk.Label(parent, text=f"{label}:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        lbl.grid(row=row, column=0, sticky=tk.W, padx=5, pady=5)

        # Entry
        var = tk.StringVar(value=str(default) if default is not None else "")
        entry = ttk.Entry(parent, textvariable=var, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), width=25)
        entry.grid(row=row, column=1, sticky=tk.W+tk.E, padx=5, pady=5)

        # Description
        if description:
            desc_lbl = ttk.Label(parent, text=description, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL),
                                foreground="gray", wraplength=350)
            desc_lbl.grid(row=row, column=2, sticky=tk.W, padx=5, pady=5)

        self.gui_state.config_vars[section][field_name] = var

        # Add trace to reload preview on change
        var.trace_add('write', lambda *args: self._schedule_preview_reload())

        parent.columnconfigure(1, weight=1)

    def _create_array_field(self, parent, row, section, field_name, label, description, default, config):
        """Create an array input field with add/remove buttons"""
        # Main frame for array field
        array_frame = ttk.LabelFrame(parent, text=label, padding=5)
        array_frame.grid(row=row, column=0, columnspan=3, sticky=tk.W+tk.E, padx=5, pady=10)

        # Description at top
        if description:
            desc_lbl = ttk.Label(array_frame, text=description, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL),
                                foreground="gray", wraplength=500)
            desc_lbl.pack(fill=tk.X, padx=5, pady=(0, 5))

        # Scrollable list of items
        list_frame = ttk.Frame(array_frame)
        list_frame.pack(fill=tk.BOTH, expand=True)

        items_container = ttk.Frame(list_frame)
        items_container.pack(fill=tk.BOTH, expand=True)

        # Store array data
        self.gui_state.config_array_widgets[section][field_name] = {
            'container': items_container,
            'items': [],  # Will store list of item data
            'config': config
        }

        # Initialize with default values if provided
        if default and isinstance(default, list):
            for item_value in default:
                self._add_array_item(section, field_name, item_value)

        # Buttons frame
        btn_frame = ttk.Frame(array_frame)
        btn_frame.pack(fill=tk.X, pady=(5, 0))

        ttk.Button(btn_frame, text="Add Item",
                  command=lambda: self._add_array_item(section, field_name)).pack(side=tk.LEFT, padx=2)

        parent.columnconfigure(0, weight=1)
        parent.columnconfigure(1, weight=1)
        parent.columnconfigure(2, weight=1)

    def _add_array_item(self, section, field_name, value=None):
        """Add an item to an array field"""
        array_data = self.gui_state.config_array_widgets[section][field_name]
        container = array_data['container']

        # Create frame for this item
        item_frame = ttk.Frame(container)
        item_frame.pack(fill=tk.X, pady=2)

        # Text entry for the item
        var = tk.StringVar(value=str(value) if value is not None else "")
        entry = ttk.Entry(item_frame, textvariable=var, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 5))

        # Remove button
        remove_btn = ttk.Button(item_frame, text="Remove", width=8,
                               command=lambda: self._remove_array_item(section, field_name, item_frame, var))
        remove_btn.pack(side=tk.RIGHT)

        # Add trace to reload preview on change
        var.trace_add('write', lambda *args: self._schedule_preview_reload())

        # Store the item
        array_data['items'].append({'frame': item_frame, 'var': var})

    def _remove_array_item(self, section, field_name, item_frame, var):
        """Remove an item from an array field"""
        array_data = self.gui_state.config_array_widgets[section][field_name]

        # Remove from items list
        array_data['items'] = [item for item in array_data['items'] if item['var'] != var]

        # Destroy the frame
        item_frame.destroy()

        # Reload preview after removing item
        self._schedule_preview_reload()

    def _refresh_scenarios(self):
        """Refresh the scenarios list from the current folder"""
        self.gui_state.scenario_listbox.delete(0, tk.END)

        if not os.path.exists(self.gui_state.scenarios_folder):
            self.gui_state.scenario_listbox.insert(tk.END, "Scenarios folder not found")
            return

        try:
            files = [f for f in os.listdir(self.gui_state.scenarios_folder) if f.endswith('.json')]
            files.sort()

            if not files:
                self.gui_state.scenario_listbox.insert(tk.END, "No JSON scenario files found")
            else:
                for file in files:
                    self.gui_state.scenario_listbox.insert(tk.END, file)
        except Exception as e:
            self.gui_state.scenario_listbox.insert(tk.END, f"Error loading scenarios: {e}")

    def _browse_scenarios_folder(self):
        """Browse for a different scenarios folder"""
        initial_dir = self.last_batch_scenarios_directory if self.last_batch_scenarios_directory and os.path.exists(self.last_batch_scenarios_directory) else self.gui_state.scenarios_folder

        folder = filedialog.askdirectory(
            initialdir=initial_dir,
            title="Select Scenarios Folder"
        )
        if folder:
            self.gui_state.scenarios_folder = folder
            self.folder_var.set(folder)
            self.last_batch_scenarios_directory = folder
            self._save_gui_config()
            self._refresh_scenarios()

    def _browse_collision_grid(self):
        """Browse for collision detection grid file"""
        # Determine initial directory from last collision grid file or fall back to defaults
        initial_dir = None
        if self.last_batch_collision_grid_file and os.path.exists(os.path.dirname(self.last_batch_collision_grid_file)):
            initial_dir = os.path.dirname(self.last_batch_collision_grid_file)

        filename = filedialog.askopenfilename(
            title="Select Collision Detection Grid File",
            initialdir=initial_dir,
            filetypes=[("Pickle files", "*.pkl"), ("Grid files", "*.grid"), ("Data files", "*.dat"), ("All files", "*.*")]
        )
        if filename:
            self.collision_grid_var.set(filename)
            self.last_batch_collision_grid_file = filename
            self._save_gui_config()

    def _browse_results_folder(self):
        """Browse for results output folder"""
        initial_dir = self.last_batch_results_directory if self.last_batch_results_directory and os.path.exists(self.last_batch_results_directory) else (self.results_folder_var.get() if self.results_folder_var.get() else os.path.dirname(os.path.abspath(__file__)))

        folder = filedialog.askdirectory(
            title="Select Results Output Folder",
            initialdir=initial_dir
        )
        if folder:
            self.results_folder_var.set(folder)
            self.last_batch_results_directory = folder
            self._save_gui_config()

    def _on_scenario_select(self, _=None):
        """Handle scenario selection from listbox"""
        selection = self.gui_state.scenario_listbox.curselection()
        if not selection:
            return

        filename = self.gui_state.scenario_listbox.get(selection[0])
        if filename in ["Scenarios folder not found", "No JSON scenario files found"] or filename.startswith("Error"):
            return

        self.gui_state.current_scenario_path = os.path.join(self.gui_state.scenarios_folder, filename)

        # Build config tabs on first scenario selection for faster tab switching
        if not self._config_tabs_built:
            self._build_dynamic_config_tabs()
            self._config_tabs_built = True

        self._load_and_preview_scenario()

    def _schedule_preview_reload(self):
        """Schedule a preview reload with debouncing to avoid excessive updates"""
        # Don't reload if we're currently loading a scenario
        if self._loading_scenario:
            return

        # Cancel any pending reload
        if self._preview_reload_timer:
            self.gui_state.master.after_cancel(self._preview_reload_timer)

        # Schedule new reload after 500ms delay (debouncing)
        self._preview_reload_timer = self.gui_state.master.after(500, self._reload_preview_from_current_config)

    def _reload_preview_from_current_config(self):
        """Reload preview visualization using current GUI configuration values"""
        if not self.gui_state.current_scenario_data:
            return

        try:
            # Update scenario data with current GUI settings
            self._update_scenario_config()

            # Create motion planner for visualization with updated config
            MP_class = import_motion_planner()
            if MP_class:
                self.gui_state.current_motion_planner = MP_class(self.gui_state.current_scenario_data, usefullrobot=True)
            else:
                return

            # Clear and update preview
            self.gui_state.ax.clear()
            self.gui_state.current_motion_planner.visualize_scenario(self.gui_state.ax)

            # Draw waypoints if they exist in the scenario
            waypoints_data = self.gui_state.current_scenario_data.get("waypoints", [])
            if waypoints_data and len(waypoints_data) > 0:
                waypoints = []
                for wp in waypoints_data:
                    if len(wp) == 2:  # [position, orientation]
                        waypoints.append({
                            'position': wp[0],
                            'orientation': wp[1]
                        })

                if waypoints:
                    for i, wp in enumerate(waypoints):
                        pos = wp['position']
                        self.gui_state.ax.plot(pos[0], pos[1], 'go', markersize=8, label=f'Waypoint {i+1}' if i == 0 else '')

            self.gui_state.ax.set_title(f"Live Preview: {os.path.basename(self.gui_state.current_scenario_path)}")
            self.gui_state.canvas.draw()

        except Exception as e:
            # Silently fail during live preview updates to avoid annoying error popups
            print(f"[DEBUG] Preview update error: {e}")

    def _load_and_preview_scenario(self):
        """Load the selected scenario and display its preview"""
        if not self.gui_state.current_scenario_path or not os.path.exists(self.gui_state.current_scenario_path):
            return

        # Set flag to prevent preview reload during load
        self._loading_scenario = True

        try:
            # Load scenario data
            load_json_func = import_load_json()
            if load_json_func:
                self.gui_state.current_scenario_data = load_json_func(self.gui_state.current_scenario_path)
            else:
                messagebox.showerror("Import Error", "Could not import load_json_with_defaults")
                self._loading_scenario = False
                return

            # Update dynamic configuration fields from scenario file
            self._populate_config_from_scenario()

            # Load collision grid and results folder if specified
            run_params = self.gui_state.current_scenario_data.get("run_parameters", {})
            self.collision_grid_var.set(run_params.get("collision_grid_file", ""))

            # Get scenario name (without extension) to append to results folder
            scenario_name = os.path.splitext(os.path.basename(self.gui_state.current_scenario_path))[0]

            # Set results folder with scenario name appended
            base_results_folder = run_params.get("results_folder", os.path.join(os.path.dirname(os.path.abspath(__file__)), "results"))
            # If the base folder already ends with this scenario name, don't add it again
            if not base_results_folder.endswith(scenario_name):
                results_folder = os.path.join(base_results_folder, scenario_name)
            else:
                results_folder = base_results_folder
            self.results_folder_var.set(results_folder)

            # Create motion planner for visualization
            MP_class = import_motion_planner()
            if MP_class:
                self.gui_state.current_motion_planner = MP_class(self.gui_state.current_scenario_data, usefullrobot=True)
            else:
                # messagebox.showerror("Import Error", "Could not import MotionPlanningManager")
                return

            # Clear and update preview
            self.gui_state.ax.clear()
            self.gui_state.current_motion_planner.visualize_scenario(self.gui_state.ax)

            # Draw waypoints if they exist in the scenario
            waypoints_data = self.gui_state.current_scenario_data.get("waypoints", [])
            if waypoints_data and len(waypoints_data) > 0:
                # Convert waypoints to the format expected by visualization
                # waypoints_data is [[position, orientation], ...]
                waypoints = []
                for wp in waypoints_data:
                    if len(wp) == 2:  # [position, orientation]
                        waypoints.append({
                            'position': wp[0],
                            'orientation': wp[1]
                        })

                if waypoints:
                    # Draw waypoint positions as small circles
                    waypoint_x = [wp['position'][0] for wp in waypoints]
                    waypoint_y = [wp['position'][1] for wp in waypoints]

                    # Draw path connecting waypoints
                    if len(waypoints) > 1:
                        self.gui_state.ax.plot(waypoint_x, waypoint_y, 'b--', alpha=0.5, linewidth=1.5,
                                    label='Waypoint path', zorder=9)

                    # Draw waypoint nodes
                    self.gui_state.ax.scatter(waypoint_x, waypoint_y, c='blue', s=50, alpha=0.7,
                                   marker='o', edgecolors='darkblue', linewidths=1.5,
                                   label='Waypoints', zorder=10)

                    # Add waypoint numbers as text annotations
                    for i, wp in enumerate(waypoints):
                        self.gui_state.ax.annotate(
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

                    # Update legend to show waypoints
                    self.gui_state.ax.legend()

            self.gui_state.ax.set_title(f"Scenario: {os.path.basename(self.gui_state.current_scenario_path)}")
            self.gui_state.ax.grid(True, alpha=0.3)
            self.gui_state.canvas.draw()

            self._log_output(f"Loaded scenario: {os.path.basename(self.gui_state.current_scenario_path)}")

        except Exception as e:
            self._log_output(f"Error loading scenario: {e}")
            self.gui_state.ax.clear()
            self.gui_state.ax.set_title("Error loading scenario")
            self.gui_state.ax.text(0.5, 0.5, str(e), ha='center', va='center', transform=self.gui_state.ax.transAxes)
            self.gui_state.canvas.draw()
        finally:
            # Reset flag after loading
            self._loading_scenario = False

    def _get_config_value(self, section, field_name, default=""):
        """Helper method to get a value from dynamic config fields"""
        if not hasattr(self.gui_state, 'config_vars'):
            return default

        if section in self.gui_state.config_vars and field_name in self.gui_state.config_vars[section]:
            var = self.gui_state.config_vars[section][field_name]
            try:
                return var.get()
            except:
                return default
        return default

    def _populate_config_from_scenario(self):
        """Populate dynamic configuration fields from loaded scenario data"""
        if not self.gui_state.current_scenario_data or not hasattr(self.gui_state, 'config_vars'):
            return

        # Get dynamic section map from config
        section_map = self._get_dynamic_section_map()

        # Map field names from GUI config to scenario JSON
        # (GUI config field name -> scenario JSON field name)
        field_name_map = {
            "run_parameters": {
                "heuristic": "Astar_heuristic",
                "weight": "Astar_weight",
                "log_level": "logging_level",
                "save_results": "save_path"
            }
        }

        # Special cross-section mapping: fields in one GUI section that map to different JSON sections
        # Format: {config_section: {field_name: (scenario_section, scenario_field_name)}}
        cross_section_map = {
            "robot": {
                "type": ("robot", "type")
            },
            "roadmap": {
                "use_roadmap": ("run_parameters", "use_roadmap"),
                "visualize_roadmap": ("run_parameters", "visualize_roadmap")
            },
            "waypoints": {
                "use_custom_waypoints": ("run_parameters", "use_custom_waypoints")
            }
        }

        for config_section, scenario_section in section_map.items():
            # Special handling for waypoints - it's a top-level array, not a dict
            if scenario_section == "waypoints":
                # Handle waypoints array field directly
                if config_section in self.gui_state.config_array_widgets and "waypoints" in self.gui_state.config_array_widgets[config_section]:
                    array_data = self.gui_state.config_array_widgets[config_section]["waypoints"]
                    value = self.gui_state.current_scenario_data.get("waypoints")

                    if value is not None:
                        try:
                            # Clear existing items
                            for item in array_data['items'][:]:
                                self._remove_array_item(config_section, "waypoints", item['frame'], item['var'])

                            # Add new items
                            if isinstance(value, list):
                                for item_value in value:
                                    if isinstance(item_value, (list, dict)):
                                        item_str = json.dumps(item_value)
                                    else:
                                        item_str = str(item_value)
                                    self._add_array_item(config_section, "waypoints", item_str)
                        except Exception as e:
                            print(f"Warning: Could not populate waypoints array: {e}")
                # Don't continue - we still need to process other fields in waypoints section
                # like use_custom_waypoints via cross-section mapping

            scenario_data = self.gui_state.current_scenario_data.get(scenario_section, {})

            if config_section not in self.gui_state.config_vars:
                continue

            # Get field name mappings for this section
            section_field_map = field_name_map.get(config_section, {})
            section_cross_map = cross_section_map.get(config_section, {})

            # Update each field in this section
            for field_name, var in self.gui_state.config_vars[config_section].items():
                value = None

                # Check if this field has a cross-section mapping
                if field_name in section_cross_map:
                    source_section, source_field = section_cross_map[field_name]
                    source_data = self.gui_state.current_scenario_data.get(source_section, {})
                    if source_field in source_data:
                        value = source_data[source_field]
                else:
                    # Map GUI field name to scenario field name
                    scenario_field_name = section_field_map.get(field_name, field_name)

                    # Try to get value from scenario data
                    if scenario_field_name in scenario_data:
                        value = scenario_data[scenario_field_name]
                    else:
                        # Field not in scenario - use default from config_options
                        default_values = self.gui_state.config_options.get("default_values", {})
                        section_defaults = default_values.get(scenario_section, {})
                        if isinstance(section_defaults, dict) and field_name in section_defaults:
                            value = section_defaults[field_name]

                # Set the variable based on its type
                try:
                    if isinstance(var, tk.BooleanVar):
                        var.set(bool(value) if value is not None else False)
                    elif isinstance(var, (tk.StringVar, tk.IntVar, tk.DoubleVar)):
                        # For None values, set empty string (will be converted back to None on save)
                        if value is None:
                            var.set("")
                        else:
                            var.set(str(value))
                except Exception as e:
                    print(f"Warning: Could not set {config_section}.{field_name} to {value}: {e}")

            # Handle array fields separately
            if config_section in self.gui_state.config_array_widgets:
                for field_name, array_data in self.gui_state.config_array_widgets[config_section].items():
                    value = None

                    # Try to get value from scenario data
                    if field_name in scenario_data:
                        value = scenario_data[field_name]
                    else:
                        # Field not in scenario - use default
                        default_values = self.gui_state.config_options.get("default_values", {})
                        section_defaults = default_values.get(scenario_section, {})
                        if isinstance(section_defaults, dict) and field_name in section_defaults:
                            value = section_defaults[field_name]

                    if value is not None:
                        try:
                            # Clear existing items
                            for item in array_data['items'][:]:  # Copy list to avoid modification during iteration
                                self._remove_array_item(config_section, field_name, item['frame'], item['var'])

                            # Add new items
                            if isinstance(value, list):
                                for item_value in value:
                                    # Convert to JSON string for complex types
                                    if isinstance(item_value, (list, dict)):
                                        item_str = json.dumps(item_value)
                                    else:
                                        item_str = str(item_value)
                                    self._add_array_item(config_section, field_name, item_str)
                        except Exception as e:
                            print(f"Warning: Could not populate array {config_section}.{field_name}: {e}")

    def _edit_scenario(self):
        """Open scenario editing window"""
        if not self.gui_state.current_scenario_path:
            messagebox.showwarning("No Scenario", "Please select a scenario first.")
            return

        ScenarioEditorWindow(self.gui_state.master, self.gui_state.current_scenario_path, self._on_scenario_edited)

    def _on_scenario_edited(self):
        """Callback when scenario is edited - refresh the preview"""
        self._load_and_preview_scenario()

    def _debug_single_scenario(self):
        """Run motion planning using run.py in current process for debugging"""
        self._log_output("=== Debug Motion Planning Button Clicked ===")

        if not self.gui_state.current_scenario_path:
            self._log_output("ERROR: No scenario selected")
            messagebox.showwarning("No Scenario", "Please select a scenario first.")
            return

        # Attach Python debugger automatically
        try:
            import debugpy
            import subprocess
            import time

            # Check if debugger is already attached
            if not debugpy.is_client_connected():
                # Start debug server on port 5678 (default VS Code Python debug port)
                debugpy.listen(("localhost", 5678))
                self._log_output("=" * 60)
                self._log_output("DEBUG MODE: Debugger server started on localhost:5678")
                self._log_output("=" * 60)

                # Try to trigger VS Code attachment automatically
                trigger_script = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                             '.vscode', 'trigger_debug.py')

                triggered = False
                if os.path.exists(trigger_script):
                    try:
                        subprocess.Popen([sys.executable, trigger_script],
                                       stdout=subprocess.DEVNULL,
                                       stderr=subprocess.DEVNULL)
                        triggered = True
                        self._log_output("Attempting automatic VS Code debugger attachment...")
                    except Exception as e:
                        self._log_output(f"Could not trigger automatic attachment: {e}")

                if not triggered:
                    self._log_output("Please attach debugger manually:")
                    self._log_output("  1. In VS Code, press F5")
                    self._log_output("  2. Select 'Attach to Motion Planning GUI'")

                # Show a dialog asking if user wants to wait for debugger
                response = messagebox.askyesnocancel(
                    "Debugger Ready",
                    "Debug server is running on localhost:5678\n\n"
                    "Click YES to wait for debugger attachment (recommended)\n"
                    "Click NO to continue without waiting\n"
                    "Click CANCEL to abort",
                    icon='question'
                )

                if response is None:  # User clicked CANCEL
                    self._log_output("Debug operation canceled by user")
                    return
                elif response:  # User clicked YES - wait for debugger
                    self._log_output("Waiting for debugger to attach...")
                    self._log_output("Press F5 in VS Code and select 'Attach to Motion Planning GUI'")

                    # Wait for debugger with periodic updates
                    max_wait = 30  # 30 seconds max
                    elapsed = 0
                    while not debugpy.is_client_connected() and elapsed < max_wait:
                        time.sleep(0.5)
                        elapsed += 0.5
                        if int(elapsed) % 5 == 0:  # Log every 5 seconds
                            self._log_output(f"Still waiting... ({int(elapsed)}s elapsed)")

                    if debugpy.is_client_connected():
                        self._log_output("✓ Debugger attached successfully!")
                        self._log_output("Your breakpoints will now be hit")
                    else:
                        self._log_output("⚠ Debugger did not attach within timeout")
                        self._log_output("Continuing anyway - debugger can still attach later")
                else:  # User clicked NO - continue immediately
                    self._log_output("Continuing without waiting for debugger")
                    self._log_output("(Debugger can still attach at any time)")

                self._log_output("=" * 60)
            else:
                self._log_output("Debugger already attached")
        except ImportError:
            self._log_output("WARNING: debugpy not installed. Install with: pip install debugpy")
            self._log_output("Continuing without debugger attachment...")
        except Exception as e:
            self._log_output(f"WARNING: Could not attach debugger: {e}")
            self._log_output(f"Traceback: {traceback.format_exc()}")
            self._log_output("Continuing without debugger attachment...")

        self._log_output(f"Selected scenario: {self.gui_state.current_scenario_path}")
        self._log_output(f"Scenario exists: {os.path.exists(self.gui_state.current_scenario_path) if self.gui_state.current_scenario_path else 'N/A'}")

        # Update scenario data with current configuration
        self._update_scenario_config()
        # Overwrite the original scenario config file with the updated scenario config
        try:
            with open(self.gui_state.current_scenario_path, 'w') as f:
                json.dump(self.gui_state.current_scenario_data, f, indent=4, default=str)

            self._log_output(f"Updated scenario file with current configuration: {self.gui_state.current_scenario_path}")
        except Exception as e:
            self._log_output(f"Error updating scenario file: {e}")
            messagebox.showerror("Error", f"Failed to update scenario file: {e}")
            return

        try:
            self._log_output(f"Running motion planning in debug mode using run.py...")
            self._log_output(f"Scenario: {os.path.basename(self.gui_state.current_scenario_path)}")
            planner = self._get_config_value("run_parameters", "planner", "Astar")
            heuristic = self._get_config_value("run_parameters", "heuristic", "Euclidean")
            self._log_output(f"Planner: {planner}, Heuristic: {heuristic}")

            # Handle matplotlib backend gracefully for debug mode
            import matplotlib
            original_backend = matplotlib.get_backend()
            self._log_output(f"Current matplotlib backend: {original_backend}")

            # Only change backend if it's not already a GUI backend
            # This prevents conflicts when Tkinter is already running (debug mode)
            backend_changed = False
            if original_backend not in ['TkAgg', 'Qt5Agg', 'Qt4Agg', 'GTKAgg']:
                try:
                    matplotlib.use('TkAgg')  # Use TkAgg backend for interactive plots
                    backend_changed = True
                    self._log_output(f"Matplotlib backend changed to: {matplotlib.get_backend()}")
                except Exception as e:
                    self._log_output(f"Warning: Could not change matplotlib backend to TkAgg: {e}")
                    self._log_output("Continuing with current backend")
            else:
                self._log_output("Using existing GUI backend for debug mode")

            import matplotlib.pyplot as plt
            plt.ion()  # Turn on interactive mode

            # Prepare arguments for run.py (same as the external terminal version)
            scenario_dir = os.path.dirname(self.gui_state.current_scenario_path)
            scenario_filename = os.path.basename(self.gui_state.current_scenario_path)

            # Import run module directly
            from .. import run

            # Prepare arguments list for run.py
            run_args = [scenario_dir, scenario_filename]

            # Add --debug flag for debug mode
            debug_flag = ["--debug"]

            # Add collision grid if specified
            collision_grid = self.collision_grid_var.get().strip()
            if collision_grid and os.path.exists(collision_grid):
                run_args.append(collision_grid)
                self._log_output(f"Using collision grid: {collision_grid}")

                # Add results folder if collision grid is specified
                results_folder = self.results_folder_var.get().strip()
                if results_folder:
                    run_args.append(results_folder)
                    self._log_output(f"Results will be saved to: {results_folder}")
            elif collision_grid and not os.path.exists(collision_grid):
                self._log_output(f"Warning: Collision grid file not found: {collision_grid}")
                self._log_output("Proceeding without collision grid")

                # Still add results folder if specified, but skip collision grid
                results_folder = self.results_folder_var.get().strip()
                if results_folder:
                    # Need to add empty collision grid to maintain argument positions
                    run_args.extend(["", results_folder])
                    self._log_output(f"Results will be saved to: {results_folder}")
            else:
                # No collision grid specified, but check if results folder is specified
                results_folder = self.results_folder_var.get().strip()
                if results_folder:
                    # Need to add empty collision grid to maintain argument positions
                    run_args.extend(["", results_folder])
                    self._log_output(f"Results will be saved to: {results_folder}")

            # Temporarily modify sys.argv to pass arguments to run.py
            original_argv = sys.argv.copy()
            sys.argv = ['run.py'] + run_args + debug_flag

            try:
                # Call run.main() directly for debug mode
                self._log_output(f"Calling run.main() with args: {run_args + debug_flag}")
                self._log_output("Debug mode enabled - IDE breakpoints in run.py will be triggered")
                self._log_output("Set breakpoints in run.py using your IDE debugger")
                motion_planner = run.main()

                # Update the GUI visualization with results
                if motion_planner:
                    self.gui_state.master.after(0, self._update_debug_visualization, motion_planner)

                self._log_output("Debug motion planning completed successfully!")

            except SystemExit as e:
                if e.code == 0:
                    self._log_output("Motion planning completed successfully!")
                else:
                    self._log_output(f"Motion planning failed with exit code: {e.code}")
            finally:
                # Restore original sys.argv
                sys.argv = original_argv

            # Restore original matplotlib backend only if we changed it
            if backend_changed:
                try:
                    matplotlib.use(original_backend)
                    self._log_output(f"Matplotlib backend restored to: {original_backend}")
                except Exception as e:
                    self._log_output(f"Warning: Could not restore matplotlib backend: {e}")

        except Exception as e:
            self._log_output(f"Error in debug motion planning: {str(e)}")
            self._log_output(f"Traceback: {traceback.format_exc()}")
            messagebox.showerror("Error", f"Failed to run debug motion planning: {str(e)}")

            # Restore matplotlib backend even on error (only if we changed it)
            if 'backend_changed' in locals() and backend_changed:
                try:
                    matplotlib.use(original_backend)
                except:
                    pass

    def _update_debug_visualization(self, motion_planner):
        """Update the GUI visualization with debug results"""
        try:
            self.gui_state.ax.clear()
            if hasattr(motion_planner, 'visualize_path'):
                motion_planner.visualize_path(self.gui_state.ax)
            else:
                motion_planner.visualize_scenario(self.gui_state.ax)
            self.gui_state.ax.set_title(f"Debug Results: {os.path.basename(self.gui_state.current_scenario_path)}")
            self.gui_state.ax.grid(True, alpha=0.3)
            self.gui_state.canvas.draw()
            self._log_output("GUI visualization updated with debug results")
        except Exception as e:
            self._log_output(f"Error updating debug visualization: {e}")

    def _run_single_scenario(self):
        """Run motion planning on the selected scenario in external terminal"""
        self._log_output("=== Run Motion Planning Button Clicked ===")

        if not self.gui_state.current_scenario_path:
            self._log_output("ERROR: No scenario selected")
            messagebox.showwarning("No Scenario", "Please select a scenario first.")
            return

        self._log_output(f"Selected scenario: {self.gui_state.current_scenario_path}")
        self._log_output(f"Scenario exists: {os.path.exists(self.gui_state.current_scenario_path) if self.gui_state.current_scenario_path else 'N/A'}")

        # Update scenario data with current configuration
        self._update_scenario_config()

        try:
            import subprocess
            with open(self.gui_state.current_scenario_path, 'w') as f:
                json.dump(self.gui_state.current_scenario_data, f, indent=4, default=str)

            self._log_output(f"Updated scenario file with current configuration: {self.gui_state.current_scenario_path}")
            self._log_output(f"Running motion planning in external terminal...")
            self._log_output(f"Scenario: {os.path.basename(self.gui_state.current_scenario_path)}")
            planner = self._get_config_value("run_parameters", "planner", "Astar")
            heuristic = self._get_config_value("run_parameters", "heuristic", "Euclidean")
            self._log_output(f"Planner: {planner}, Heuristic: {heuristic}")

            # Get the directory containing the GUI_Code module
            gui_code_dir = os.path.dirname(os.path.abspath(__file__))
            python_code_dir = os.path.dirname(gui_code_dir)

            # Always use Python module execution - it handles use_cpp flag internally
            # Need to run from parent directory to use python_code.run module
            parent_dir = os.path.dirname(python_code_dir)  # Get parent directory
            scenario_dir = os.path.dirname(self.gui_state.current_scenario_path)
            scenario_filename = os.path.basename(self.gui_state.current_scenario_path)

            # Construct the command as a single string for bash execution
            # run.py expects: scenario_folder, scenario_file, collision_grid_dir, output_file_dir
            # Use sys.executable to ensure we use the same Python interpreter
            # From here on the command is kept as an argument list and no shell command string is
            # built from it, so no path or folder name taken from the GUI or from a scenario file
            # can be read as shell syntax.
            cmd_parts = [sys.executable, "-m", "python_code.run", scenario_dir, scenario_filename]

            # Add collision grid directory if specified (skip if empty)
            collision_grid = self.collision_grid_var.get().strip()
            if collision_grid and os.path.exists(collision_grid):
                cmd_parts.append(collision_grid)

                # Add results folder if collision grid is specified
                results_folder = self.results_folder_var.get().strip()
                if results_folder:
                    cmd_parts.append(results_folder)
            elif collision_grid and not os.path.exists(collision_grid):
                self._log_output(f"Warning: Collision grid file not found: {collision_grid}")
                self._log_output("Proceeding without collision grid")

                # Still add results folder if specified, but skip collision grid
                results_folder = self.results_folder_var.get().strip()
                if results_folder:
                    # Need to add empty collision grid to maintain argument positions
                    cmd_parts.extend(["", results_folder])
            else:
                # No collision grid specified, but check if results folder is specified
                results_folder = self.results_folder_var.get().strip()
                if results_folder:
                    # Need to add empty collision grid to maintain argument positions
                    cmd_parts.extend(["", results_folder])

            # Quoted form of the command, used only for the log output below
            cmd_str = " ".join(shlex.quote(part) for part in cmd_parts)
            use_cpp = self._get_config_value("run_parameters", "use_cpp", False)
            terminal_title = f"MSR Motion Planning - {os.path.basename(self.gui_state.current_scenario_path)} ({'C++' if use_cpp else 'Python'})"
            # Change working directory to parent of python_code for module execution
            work_dir = parent_dir

            # Launch in external terminal based on platform
            if os.name == 'nt':  # Windows
                # Start Python directly in a new console, with the argument list. The command
                # does not pass through cmd.exe, so nothing in it is parsed as a command line.
                subprocess.Popen(cmd_parts, cwd=work_dir, creationflags=subprocess.CREATE_NEW_CONSOLE)
            else:  # Linux/Unix
                # Import terminal finder utility
                from .gui_utilities import find_available_terminal

                # Find available terminal emulator
                terminal_cmd_name, terminal_display_name = find_available_terminal()

                if terminal_cmd_name is None:
                    self._log_output("No terminal emulator found")
                    messagebox.showerror("No Terminal Found",
                        "Could not find a suitable terminal emulator.\n\n"
                        "On Linux, please install one of: gnome-terminal, xterm, konsole, or xfce4-terminal\n"
                        "Example: sudo apt install gnome-terminal")
                    return

                self._log_output(f"Using terminal: {terminal_display_name}")
                self._log_output(f"Terminal command: {terminal_cmd_name}")
                self._log_output(f"Launching command: {cmd_str}")
                self._log_output(f"Working directory: {work_dir}")

                # Launch external terminal
                try:
                    import tempfile

                    # Create a temporary script file
                    with tempfile.NamedTemporaryFile(mode='w', suffix='.sh', delete=False) as f:
                        f.write('#!/bin/bash\n')
                        f.write('# Arguments: the working directory, then the command and its arguments\n')
                        f.write('cd "$1" || exit 1\n')
                        f.write('shift\n')
                        f.write("echo 'Starting motion planning...'\n")
                        f.write('"$@"\n')
                        f.write("echo ''\n")
                        f.write("echo 'Motion planning completed!'\n")
                        f.write("read -p 'Press Enter to close...'\n")
                        script_path = f.name

                    # Make script executable
                    os.chmod(script_path, 0o755)

                    # Arguments passed to the script: the working directory first, then the command parts
                    script_args = ['bash', script_path, work_dir] + cmd_parts

                    # Build terminal command based on type
                    if terminal_cmd_name == 'gnome-terminal':
                        term_cmd = ['gnome-terminal', '--geometry=120x40', '--'] + script_args
                    elif terminal_cmd_name == 'xterm':
                        term_cmd = ['xterm', '-geometry', '120x40', '-fa', 'Monospace', '-fs', '14', '-e'] + script_args
                    elif terminal_cmd_name == 'konsole':
                        term_cmd = ['konsole', '--geometry', '1200x800+200+100', '-e'] + script_args
                    elif terminal_cmd_name == 'xfce4-terminal':
                        # xfce4-terminal takes the command as one string
                        term_cmd = ['xfce4-terminal', '--geometry=120x40', '--command', shlex.join(script_args)]
                    else:
                        term_cmd = [terminal_cmd_name, '-e'] + script_args

                    # Launch terminal
                    subprocess.Popen(
                        term_cmd,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        stdin=subprocess.DEVNULL,
                        start_new_session=True
                    )

                    self._log_output(f"Successfully launched {terminal_display_name}")

                except FileNotFoundError:
                    self._log_output(f"{terminal_display_name} not found (unexpected)")
                    messagebox.showerror("Terminal Not Found",
                        f"{terminal_display_name} was detected but could not be launched.\n\n"
                        f"Please try installing a different terminal emulator.")
                    return
                except Exception as e:
                    self._log_output(f"Error launching {terminal_display_name}: {e}")
                    messagebox.showerror("Launch Error", f"Could not launch {terminal_display_name}: {e}")
                    return

            self._log_output("Motion planning launched in external terminal!")

        except Exception as e:
            self._log_output(f"Error launching external terminal: {e}")
            messagebox.showerror("Launch Error", f"Could not launch external terminal: {e}")

    def _update_scenario_config(self):
        """Update scenario configuration with current GUI settings from dynamic fields"""
        if not self.gui_state.current_scenario_data or not hasattr(self.gui_state, 'config_vars'):
            return

        # Get dynamic section map from config
        section_map = self._get_dynamic_section_map()

        # Map field names from GUI config to scenario JSON (reverse of populate map)
        # (GUI config field name -> scenario JSON field name)
        field_name_map = {
            "run_parameters": {
                "heuristic": "Astar_heuristic",
                "weight": "Astar_weight",
                "log_level": "logging_level",
                "save_results": "save_path"
            }
        }

        # Special cross-section mapping: fields that save to different sections
        # Format: {config_section: {field_name: (target_section, target_field_name)}}
        cross_section_map = {
            "roadmap": {
                "use_roadmap": ("run_parameters", "use_roadmap"),
                "visualize_roadmap": ("run_parameters", "visualize_roadmap")
            },
            "waypoints": {
                "use_custom_waypoints": ("run_parameters", "use_custom_waypoints")
            }
        }

        for config_section, scenario_section in section_map.items():
            # Special handling for waypoints - it's a top-level array, not a dict
            if scenario_section == "waypoints":
                # Handle waypoints array field directly
                if config_section in self.gui_state.config_array_widgets and "waypoints" in self.gui_state.config_array_widgets[config_section]:
                    array_data = self.gui_state.config_array_widgets[config_section]["waypoints"]
                    items = []
                    for item in array_data['items']:
                        value_str = item['var'].get().strip()
                        if value_str:
                            try:
                                parsed_value = json.loads(value_str)
                                items.append(parsed_value)
                            except json.JSONDecodeError:
                                items.append(value_str)

                    # Save waypoints as top-level array
                    if len(items) == 0:
                        # Check default - waypoints defaults to empty array
                        default_values = self.gui_state.config_options.get("default_values", {})
                        waypoints_default = default_values.get("waypoints", [])
                        self.gui_state.current_scenario_data["waypoints"] = waypoints_default
                    else:
                        self.gui_state.current_scenario_data["waypoints"] = items
                # Don't continue - we still need to process other fields in waypoints section
                # like use_custom_waypoints via cross-section mapping

            if config_section not in self.gui_state.config_vars:
                continue

            # Ensure section exists in scenario data
            section_data = self.gui_state.current_scenario_data.setdefault(scenario_section, {})

            # Get field name mappings for this section
            section_field_map = field_name_map.get(config_section, {})
            section_cross_map = cross_section_map.get(config_section, {})

            # Update each field in this section
            for field_name, var in self.gui_state.config_vars[config_section].items():
                try:
                    # Check if this field has a cross-section mapping
                    if field_name in section_cross_map:
                        target_section, target_field = section_cross_map[field_name]
                        target_data = self.gui_state.current_scenario_data.setdefault(target_section, {})

                        # Save to the target section instead
                        if isinstance(var, tk.BooleanVar):
                            value = var.get()
                            target_data[target_field] = value
                        elif isinstance(var, tk.StringVar):
                            value_str = var.get().strip()
                            target_data[target_field] = value_str
                        else:
                            value = var.get()
                            target_data[target_field] = value
                        # Skip normal field handling for cross-section mapped fields
                        continue

                    # Skip fields that are targets of cross-section mappings from other sections
                    # Check if any cross-section mapping targets this field in this section
                    skip_field = False
                    for other_section, other_cross_map in cross_section_map.items():
                        for other_field, (target_sec, target_field) in other_cross_map.items():
                            if target_sec == scenario_section and target_field == field_name:
                                skip_field = True
                                break
                        if skip_field:
                            break

                    if skip_field:
                        continue

                    # Map GUI field name to scenario field name
                    scenario_field_name = section_field_map.get(field_name, field_name)

                    if isinstance(var, tk.BooleanVar):
                        section_data[scenario_field_name] = var.get()
                    elif isinstance(var, tk.StringVar):
                        value_str = var.get().strip()
                        # Try to convert to appropriate type
                        if value_str:
                            # Check for special string values that should be None
                            if value_str.lower() in ['none', 'null']:
                                section_data[scenario_field_name] = None
                            else:
                                # Try to parse as number
                                try:
                                    # Try int first
                                    if '.' not in value_str:
                                        section_data[scenario_field_name] = int(value_str)
                                    else:
                                        section_data[scenario_field_name] = float(value_str)
                                except ValueError:
                                    # Keep as string
                                    section_data[scenario_field_name] = value_str
                        else:
                            # Empty string should be converted to None for fields like initial_state
                            # Check if the original value in scenario was None
                            original_value = self.gui_state.current_scenario_data.get(scenario_section, {}).get(scenario_field_name)
                            if original_value is None:
                                section_data[scenario_field_name] = None
                            else:
                                section_data[scenario_field_name] = value_str
                    else:
                        section_data[scenario_field_name] = var.get()
                except Exception as e:
                    print(f"Warning: Could not update {scenario_section}.{field_name}: {e}")

            # Handle array fields
            if config_section in self.gui_state.config_array_widgets:
                for field_name, array_data in self.gui_state.config_array_widgets[config_section].items():
                    try:
                        # Collect all items from the array
                        items = []
                        for item in array_data['items']:
                            value_str = item['var'].get().strip()
                            if value_str:
                                # Try to parse as JSON
                                try:
                                    parsed_value = json.loads(value_str)
                                    items.append(parsed_value)
                                except json.JSONDecodeError:
                                    # Not JSON, keep as string
                                    items.append(value_str)

                        # If items is empty and the field's default is None, save as None
                        # Otherwise save as array (even if empty)
                        if len(items) == 0:
                            # Check if the default for this field is None
                            default_values = self.gui_state.config_options.get("default_values", {})
                            section_defaults = default_values.get(scenario_section, {})
                            if isinstance(section_defaults, dict):
                                default_val = section_defaults.get(field_name)
                                if default_val is None:
                                    section_data[field_name] = None
                                else:
                                    section_data[field_name] = items
                            else:
                                section_data[field_name] = items
                        else:
                            section_data[field_name] = items
                    except Exception as e:
                        print(f"Warning: Could not update array {scenario_section}.{field_name}: {e}")

        # Add collision grid and results folder if specified (special fields)
        run_params = self.gui_state.current_scenario_data.setdefault("run_parameters", {})
        if self.collision_grid_var.get().strip():
            collision_grid_path = self.collision_grid_var.get().strip()
            # Convert to relative path if it's absolute
            if os.path.isabs(collision_grid_path):
                try:
                    collision_grid_path = os.path.relpath(collision_grid_path, os.path.dirname(os.path.abspath(__file__)))
                except ValueError:
                    # If on different drives (Windows), keep absolute
                    pass
            run_params["collision_grid_file"] = collision_grid_path
        if self.results_folder_var.get().strip():
            results_folder_path = self.results_folder_var.get().strip()
            # Convert to relative path if it's absolute
            if os.path.isabs(results_folder_path):
                try:
                    results_folder_path = os.path.relpath(results_folder_path, os.path.dirname(os.path.abspath(__file__)))
                except ValueError:
                    # If on different drives (Windows), keep absolute
                    pass
            run_params["results_folder"] = results_folder_path

    def _log_output(self, message):
        """Log a message to the output text widget"""
        if self.output_text:
            self.output_text.insert(tk.END, message + "\n")
            self.output_text.see(tk.END)
            self.output_text.update_idletasks()

    def _save_gui_config(self):
        """Save GUI configuration (placeholder - main GUI handles this)"""
        pass
