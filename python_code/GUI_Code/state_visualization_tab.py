"""
State Visualization Tab for MSR Motion Planning GUI

This module contains the StateVisualizationTab class which provides visualization
of multiple robot configurations in different states.

Features:
- Load scenarios from JSON files
- Add/remove/manage multiple robot configurations
- Support for both simple state strings (C, E, BR, BL) and tuples with delta values
- Quick preset buttons for common configurations
- Color-coded visualization with numbered configurations
- Interactive configuration editing
"""

import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import os
import json
import traceback

from .gui_utilities import (
    FONT_SIZE_SMALL, FONT_SIZE_NORMAL, FONT_FAMILY_DEFAULT,
    import_load_json, import_motion_planner
)


class StateVisualizationTab:
    """
    State Visualization tab for the Motion Planning GUI

    Features:
    - Visualize multiple robot configurations on the same canvas
    - Support for different link states (C, E, BR, BL)
    - Support for delta values (length and orientation adjustments)
    - Color-coded configurations with numbered display
    - Quick preset generation for common state patterns
    """

    def __init__(self, parent, gui_state):
        """
        Initialize the State Visualization tab

        Args:
            parent: Parent widget (typically a ttk.Notebook)
            gui_state: Shared GUI state object containing:
                - master: Root Tk window
                - canvas: Matplotlib canvas
                - ax: Matplotlib axes
                - scenarios_folder: Path to scenarios folder
                - current_scenario_path: Currently loaded scenario (from Single Run tab)
                - current_scenario_data: Currently loaded scenario data
        """
        self.parent = parent
        self.gui_state = gui_state

        # Tab-specific state variables
        self._init_state()

    def _init_state(self):
        """Initialize tab-specific state variables"""
        # Scenario state
        self.sv_scenario_path = None
        self.sv_config = None
        self.sv_states = []  # List of state configurations to visualize
        self.sv_colors = ['red', 'blue', 'green', 'orange', 'purple', 'brown', 'pink', 'gray', 'olive', 'cyan']

        # UI references
        self.sv_scenario_var = None
        self.sv_states_listbox = None
        self.sv_state_entry = None
        self.sv_status_var = None

        # Last directory for file dialogs
        self.sv_last_directory = None

        # MPL key event handler ID (for disabling matplotlib shortcuts)
        self._mpl_key_press_handler_id = None

    def setup(self):
        """
        Create and configure the tab UI

        Returns:
            ttk.Frame: The configured tab frame
        """
        self.frame = ttk.Frame(self.parent)

        # Build UI components
        self._setup_state_visualization_tab()

        return self.frame

    def _setup_state_visualization_tab(self):
        """Setup the state visualization tab for visualizing multiple robot configurations"""
        # Main container
        controls_container = ttk.Frame(self.frame)
        controls_container.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Info about visualization
        info_frame = ttk.LabelFrame(controls_container, text="Visualization", padding=5)
        info_frame.pack(fill=tk.X, padx=5, pady=5)

        info_label = ttk.Label(
            info_frame,
            text="Multiple robot configurations will be shown in the main preview panel on the left.\n"
                 "Each configuration is numbered and color-coded.",
            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL),
            foreground="blue"
        )
        info_label.pack(pady=5)

        # Scenario Selection
        scenario_frame = ttk.LabelFrame(controls_container, text="Scenario Selection", padding=5)
        scenario_frame.pack(fill=tk.X, padx=5, pady=5)

        # Scenario path
        path_frame = ttk.Frame(scenario_frame)
        path_frame.pack(fill=tk.X, pady=2)

        ttk.Label(path_frame, text="Scenario:").pack(side=tk.LEFT, padx=(0, 5))
        self.sv_scenario_var = tk.StringVar(value="No scenario selected")
        scenario_entry = ttk.Entry(path_frame, textvariable=self.sv_scenario_var, state="readonly")
        scenario_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 5))
        ttk.Button(path_frame, text="Browse", command=self._sv_browse_scenario).pack(side=tk.RIGHT)

        # Configuration Management
        config_frame = ttk.LabelFrame(controls_container, text="Robot Configurations", padding=5)
        config_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Listbox with configurations
        list_frame = ttk.Frame(config_frame)
        list_frame.pack(fill=tk.BOTH, expand=True, pady=(0, 5))

        self.sv_states_listbox = tk.Listbox(list_frame, height=10, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        self.sv_states_listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        scrollbar = ttk.Scrollbar(list_frame, orient=tk.VERTICAL, command=self.sv_states_listbox.yview)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.sv_states_listbox.config(yscrollcommand=scrollbar.set)

        # Bind selection event to populate edit box
        self.sv_states_listbox.bind('<<ListboxSelect>>', self._sv_on_config_select)

        # Configuration input frame
        input_frame = ttk.LabelFrame(config_frame, text="Add Configuration", padding=5)
        input_frame.pack(fill=tk.X, pady=5)

        ttk.Label(input_frame, text="Link States (comma-separated):").pack(anchor=tk.W, pady=(0, 2))
        ttk.Label(input_frame, text="Example: C,C,BR,C,E,BL,C,C,...", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL), foreground="gray").pack(anchor=tk.W, pady=(0, 5))

        self.sv_state_entry = ttk.Entry(input_frame, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        self.sv_state_entry.pack(fill=tk.X, pady=(0, 5))

        # Bind focus events to prevent matplotlib from capturing arrow keys
        self._bind_text_widget_focus(self.sv_state_entry)

        # Quick preset buttons
        preset_frame = ttk.Frame(input_frame)
        preset_frame.pack(fill=tk.X, pady=(0, 5))
        ttk.Label(preset_frame, text="Quick Presets:").pack(side=tk.LEFT, padx=(0, 5))
        ttk.Button(preset_frame, text="All C", command=lambda: self._sv_set_preset("C")).pack(side=tk.LEFT, padx=2)
        ttk.Button(preset_frame, text="All E", command=lambda: self._sv_set_preset("E")).pack(side=tk.LEFT, padx=2)
        ttk.Button(preset_frame, text="All BR", command=lambda: self._sv_set_preset("BR")).pack(side=tk.LEFT, padx=2)
        ttk.Button(preset_frame, text="All BL", command=lambda: self._sv_set_preset("BL")).pack(side=tk.LEFT, padx=2)

        # Action buttons
        buttons_frame = ttk.Frame(config_frame)
        buttons_frame.pack(fill=tk.X, pady=5)

        ttk.Button(buttons_frame, text="Add Configuration", command=self._sv_add_state).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))
        ttk.Button(buttons_frame, text="Remove Selected", command=self._sv_remove_state).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(2, 2))
        ttk.Button(buttons_frame, text="Clear All", command=self._sv_clear_all).pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(2, 0))

        # Visualize button
        ttk.Button(config_frame, text="Visualize All Configurations", command=self._sv_visualize, style="Accent.TButton").pack(fill=tk.X, pady=10)

        # Status
        self.sv_status_var = tk.StringVar(value="Select a scenario to begin")
        ttk.Label(config_frame, textvariable=self.sv_status_var, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), foreground="blue").pack(pady=5)

    def _sv_browse_scenario(self):
        """Browse for a scenario file"""
        # Get initial directory from saved config or use default
        initial_dir = self.gui_state.scenarios_folder
        if self.sv_last_directory and os.path.exists(self.sv_last_directory):
            initial_dir = self.sv_last_directory

        filename = filedialog.askopenfilename(
            title="Select Scenario File",
            initialdir=initial_dir,
            filetypes=[("JSON files", "*.json"), ("All files", "*.*")]
        )
        if filename:
            # Save the directory for next time
            self.sv_last_directory = os.path.dirname(filename)
            self._save_gui_config()
            self._sv_load_scenario(filename)

    def _sv_load_scenario(self, scenario_path):
        """Load a scenario file"""
        try:
            load_json = import_load_json()
            if load_json is None:
                messagebox.showerror("Error", "Failed to import load_json_with_defaults")
                return

            self.sv_config = load_json(scenario_path)
            self.sv_scenario_path = scenario_path
            self.sv_scenario_var.set(os.path.basename(scenario_path))
            self.sv_status_var.set(f"Scenario loaded: {os.path.basename(scenario_path)}")

            # Clear existing states
            self.sv_states = []
            self.sv_states_listbox.delete(0, tk.END)

            # Automatically preview the scenario
            self._sv_preview_scenario()

        except Exception as e:
            messagebox.showerror("Error", f"Failed to load scenario: {e}")

    def _sv_preview_scenario(self):
        """Preview the currently loaded scenario (obstacles, workspace, etc.)"""
        if self.sv_config is None:
            return

        try:
            # Create motion planner for visualization
            MP_class = import_motion_planner()
            if MP_class is None:
                return

            mp = MP_class(self.sv_config, usefullrobot=True)

            # Clear and update preview
            self.gui_state.ax.clear()
            mp.visualize_scenario(self.gui_state.ax)
            self.gui_state.ax.set_title(f"Scenario Preview: {os.path.basename(self.sv_scenario_path)}")
            self.gui_state.ax.grid(True, alpha=0.3)
            self.gui_state.canvas.draw()

        except Exception as e:
            print(f"[WARNING] Failed to preview scenario: {e}")

    def _sv_on_config_select(self, event):
        """Handle configuration selection - populate edit box with selected config"""
        selection = self.sv_states_listbox.curselection()
        if not selection:
            return

        idx = selection[0]
        if idx < len(self.sv_states):
            states = self.sv_states[idx]

            # Convert states list to comma-separated string
            # Handle both string and tuple formats
            display_parts = []
            for item in states:
                if isinstance(item, tuple):
                    # Tuple format: (state, delta_len, delta_orient)
                    state, delta_len, delta_orient = item
                    # Only show tuple format if deltas are non-zero
                    if delta_len != 0 or delta_orient != 0.0:
                        display_parts.append(f"({state},{delta_len},{delta_orient})")
                    else:
                        display_parts.append(state)
                else:
                    # String format
                    display_parts.append(item)

            state_str = ','.join(display_parts)

            # Populate the entry field
            self.sv_state_entry.delete(0, tk.END)
            self.sv_state_entry.insert(0, state_str)

    def _sv_set_preset(self, state):
        """Set a preset state pattern"""
        # Try to use a default scenario if none is selected
        if self.sv_config is None:
            # Try to use the scenario from the Single Run tab
            if self.gui_state.current_scenario_data is not None:
                self.sv_config = self.gui_state.current_scenario_data
                if self.gui_state.current_scenario_path:
                    self.sv_scenario_path = self.gui_state.current_scenario_path
                    self.sv_scenario_var.set(f"{os.path.basename(self.gui_state.current_scenario_path)} (from Single Run)")
                else:
                    self.sv_scenario_var.set("Default Scenario (from Single Run)")
                self.sv_status_var.set("Using scenario from Single Run tab")
            else:
                messagebox.showwarning("No Scenario",
                    "Please select a scenario or load one in the Single Run tab first")
                return

        # Calculate actual number of links accounting for scale
        base_num_links = self.sv_config.get('robot', {}).get('number_of_links', 30)
        scale = self.sv_config.get('robot', {}).get('scale', 1.0)
        num_links = int(base_num_links * scale)

        preset = ','.join([state] * num_links)
        self.sv_state_entry.delete(0, tk.END)
        self.sv_state_entry.insert(0, preset)

    def _sv_add_state(self):
        """Add a new state configuration"""
        # Try to use a default scenario if none is selected
        if self.sv_config is None:
            # Try to use the scenario from the Single Run tab
            if self.gui_state.current_scenario_data is not None:
                self.sv_config = self.gui_state.current_scenario_data
                if self.gui_state.current_scenario_path:
                    self.sv_scenario_path = self.gui_state.current_scenario_path
                    self.sv_scenario_var.set(f"{os.path.basename(self.gui_state.current_scenario_path)} (from Single Run)")
                else:
                    self.sv_scenario_var.set("Default Scenario (from Single Run)")
                self.sv_status_var.set("Using scenario from Single Run tab")
            else:
                messagebox.showwarning("No Scenario",
                    "Please select a scenario or load one in the Single Run tab first")
                return

        state_str = self.sv_state_entry.get().strip()
        if not state_str:
            messagebox.showwarning("Empty State", "Please enter a state configuration")
            return

        # Try to parse different formats
        states_to_add = []

        try:
            # Try JSON format first
            if state_str.startswith('{') or state_str.startswith('"state'):
                # Handle partial JSON (missing outer braces)
                if state_str.startswith('"state'):
                    state_str = '{' + state_str + '}'

                data = json.loads(state_str)

                # Check if it's a state pair (state1, state2, action)
                if 'state1' in data and 'state2' in data:
                    # Add both states
                    if isinstance(data['state1'], list):
                        states_to_add.append([s.strip().upper() for s in data['state1']])
                    if isinstance(data['state2'], list):
                        states_to_add.append([s.strip().upper() for s in data['state2']])
                # Single state with "state" key
                elif 'state' in data:
                    if isinstance(data['state'], list):
                        states_to_add.append([s.strip().upper() for s in data['state']])
                else:
                    messagebox.showerror("Invalid Format", "JSON must contain 'state' or 'state1'/'state2' keys")
                    return

            # Try array format: ["C", "BR", "C", ...] or [("E", 5, 0.1), ("BR", 0, 0.05), ...]
            elif state_str.startswith('['):
                data = json.loads(state_str)
                if isinstance(data, list):
                    # Check if it's a list of tuples (with delta values) or strings
                    parsed_states = []
                    for item in data:
                        if isinstance(item, str):
                            # Simple string state
                            parsed_states.append(item.strip().upper())
                        elif isinstance(item, (list, tuple)) and len(item) == 3:
                            # Tuple format: (state, delta_length, delta_orientation)
                            state, delta_len, delta_orient = item
                            parsed_states.append((state.strip().upper(), delta_len, delta_orient))
                        else:
                            messagebox.showerror("Invalid Format",
                                f"Invalid state format: {item}\n"
                                "Use either strings or 3-tuples (state, delta_length, delta_orientation)")
                            return
                    states_to_add.append(parsed_states)
                else:
                    messagebox.showerror("Invalid Format", "Array format must be a list of states")
                    return

            # Comma-separated format: C,BR,C,... or (C,2,0.2),(E,5,0.1),... or mixed
            else:
                # Check if we have tuple format with parentheses (including mixed format)
                if '(' in state_str:
                    # Parse mixed format: can have both simple states and tuples
                    # Example: C,C,C,(C,10,0.2),C,C,C
                    import re

                    # Match tuples like (STATE, delta_len, delta_orient)
                    tuple_pattern = r'\(([A-Za-z]+)\s*,\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\)'

                    # Find all tuples and their positions
                    tuple_matches = []
                    for match in re.finditer(tuple_pattern, state_str):
                        state, delta_len, delta_orient = match.groups()
                        # Convert to proper types
                        state = state.strip().upper()
                        try:
                            delta_len = int(delta_len)
                        except ValueError:
                            delta_len = float(delta_len)
                        delta_orient = float(delta_orient)
                        tuple_matches.append((match.start(), match.end(), (state, delta_len, delta_orient)))

                    if not tuple_matches:
                        messagebox.showerror("Parse Error",
                            "Could not parse tuple format.\n"
                            "Expected format: (STATE,delta_len,delta_orient),(STATE,delta_len,delta_orient),...\n"
                            "Example: (E,5,0.1),(BR,0,0.05),(C,-3,0.0)")
                        return

                    # Now parse the entire string, replacing tuples with placeholders
                    states = []
                    placeholders = []

                    # Replace tuples with placeholders (in reverse to preserve positions)
                    modified_str = state_str
                    for i in range(len(tuple_matches) - 1, -1, -1):
                        start, end, tuple_data = tuple_matches[i]
                        placeholder = f"__TUPLE_{i}__"
                        placeholders.append((placeholder, tuple_data))
                        modified_str = modified_str[:start] + placeholder + modified_str[end:]

                    # Now split by comma
                    parts = modified_str.split(',')

                    # Restore tuples and parse simple states
                    for part in parts:
                        part = part.strip()
                        if not part:
                            continue

                        # Check if this is a placeholder
                        if part.startswith('__TUPLE_'):
                            # Find the corresponding tuple
                            for placeholder, tuple_data in placeholders:
                                if placeholder == part:
                                    states.append(tuple_data)
                                    break
                        else:
                            # Simple state string
                            states.append(part.upper())

                    states_to_add.append(states)
                else:
                    # Simple comma-separated strings
                    states = [s.strip().upper() for s in state_str.split(',')]
                    states_to_add.append(states)

        except json.JSONDecodeError as e:
            messagebox.showerror("Parse Error", f"Could not parse input:\n{e}\n\nPlease use one of these formats:\n"
                                "1. C,BR,C,E,...\n"
                                "2. (C,2,0.2),(E,5,0.1),(BR,0,0.05),... (with delta values)\n"
                                "3. C,C,(C,10,0.2),C,C,... (mixed: simple states + tuples)\n"
                                "4. [\"C\", \"BR\", \"C\", ...]\n"
                                "5. [(\"E\", 5, 0.1), (\"BR\", 0, 0.05), ...] (with delta values)\n"
                                "6. {\"state\": [\"C\", \"BR\", ...]}\n"
                                "7. {\"state1\": [...], \"state2\": [...]}")
            return
        except Exception as e:
            messagebox.showerror("Error", f"Unexpected error: {e}")
            return

        # Validate and add each state configuration
        valid_states = {'C', 'E', 'BR', 'BL'}

        # Calculate actual number of links accounting for scale
        base_num_links = self.sv_config.get('robot', {}).get('number_of_links', 30)
        scale = self.sv_config.get('robot', {}).get('scale', 1.0)
        num_links = int(base_num_links * scale)

        for states in states_to_add:
            # Validate states (handle both strings and tuples)
            for state in states:
                # Extract discrete state from string or tuple
                discrete_state = state if isinstance(state, str) else state[0]
                if discrete_state not in valid_states:
                    messagebox.showerror("Invalid State",
                        f"Invalid state: {discrete_state}\nValid states: C, E, BR, BL")
                    return

            # Check number of links
            if len(states) != num_links:
                response = messagebox.askyesno(
                    "Link Count Mismatch",
                    f"Configuration has {len(states)} links but scenario expects {num_links}.\n"
                    f"Do you want to adjust it?\n\n"
                    f"Yes: Pad with 'C' (or ('C', 0, 0.0)) or truncate\n"
                    f"No: Cancel"
                )
                if response:
                    if len(states) < num_links:
                        # Pad with C - check if we're using tuples or strings
                        if states and isinstance(states[0], tuple):
                            # Using tuple format - make a copy to avoid modifying states_to_add
                            states = list(states) + [('C', 0, 0.0)] * (num_links - len(states))
                        else:
                            # Using string format - make a copy to avoid modifying states_to_add
                            states = list(states) + ['C'] * (num_links - len(states))
                    else:
                        # Truncate - create new list
                        states = states[:num_links]
                else:
                    return

            # Check if a configuration is selected for replacement
            selection = self.sv_states_listbox.curselection()
            replace_mode = bool(selection) and selection[0] < len(self.sv_states)

            # Debug: print actual length being added
            print(f"[DEBUG] {'Replacing' if replace_mode else 'Adding'} configuration with {len(states)} states")
            if len(states) != num_links:
                print(f"[WARNING] State count mismatch! Expected {num_links}, got {len(states)}")

            if replace_mode:
                # Replace the selected configuration
                replace_idx = selection[0]
                self.sv_states[replace_idx] = states
            else:
                # Add new configuration
                self.sv_states.append(states)

            # Rebuild the entire listbox to ensure correct numbering and coloring
            self.sv_states_listbox.delete(0, tk.END)
            for i, states_item in enumerate(self.sv_states):
                num = i + 1
                color = self.sv_colors[i % len(self.sv_colors)]

                # Create display string with full configuration
                # Handle string, tuple, and mixed formats
                display_parts = []
                for item in states_item:
                    if isinstance(item, tuple):
                        # Tuple format: show discrete state and deltas
                        state, delta_len, delta_orient = item
                        if delta_len == 0 and delta_orient == 0.0:
                            display_parts.append(state)
                        else:
                            display_parts.append(f"{state}({delta_len},{delta_orient:.3f})")
                    else:
                        # String format
                        display_parts.append(item)
                display_str = ','.join(display_parts)

                self.sv_states_listbox.insert(tk.END, f"{num}. [{display_str}]")
                self.sv_states_listbox.itemconfig(i, foreground=color)

        # Clear entry and deselect
        self.sv_state_entry.delete(0, tk.END)
        self.sv_states_listbox.selection_clear(0, tk.END)

        self.sv_status_var.set(f"{len(self.sv_states)} configuration(s) ready to visualize")

    def _sv_remove_state(self):
        """Remove selected state configuration"""
        selection = self.sv_states_listbox.curselection()
        if not selection:
            messagebox.showwarning("No Selection", "Please select a configuration to remove")
            return

        idx = selection[0]
        del self.sv_states[idx]

        # Rebuild listbox
        self.sv_states_listbox.delete(0, tk.END)
        for i, states in enumerate(self.sv_states):
            config_num = i + 1
            color = self.sv_colors[i % len(self.sv_colors)]

            # Handle mixed format (strings and tuples)
            display_parts = []
            for item in states:
                if isinstance(item, tuple):
                    state, delta_len, delta_orient = item
                    if delta_len == 0 and delta_orient == 0.0:
                        display_parts.append(state)
                    else:
                        display_parts.append(f"{state}({delta_len},{delta_orient:.3f})")
                else:
                    display_parts.append(item)
            display_str = ','.join(display_parts)

            self.sv_states_listbox.insert(tk.END, f"{config_num}. [{display_str}]")
            self.sv_states_listbox.itemconfig(i, foreground=color)

        self.sv_status_var.set(f"{len(self.sv_states)} configuration(s) ready to visualize")

    def _sv_clear_all(self):
        """Clear all state configurations"""
        if self.sv_states:
            response = messagebox.askyesno("Clear All", "Remove all configurations?")
            if response:
                self.sv_states = []
                self.sv_states_listbox.delete(0, tk.END)
                self.sv_status_var.set("All configurations cleared")

    def _sv_visualize(self):
        """Visualize all configurations"""
        # Try to use a default scenario if none is selected
        if self.sv_config is None:
            # Try to use the scenario from the Single Run tab
            if self.gui_state.current_scenario_data is not None:
                self.sv_config = self.gui_state.current_scenario_data
                if self.gui_state.current_scenario_path:
                    self.sv_scenario_path = self.gui_state.current_scenario_path
                    self.sv_scenario_var.set(f"{os.path.basename(self.gui_state.current_scenario_path)} (from Single Run)")
                else:
                    self.sv_scenario_var.set("Default Scenario (from Single Run)")
                self.sv_status_var.set("Using scenario from Single Run tab")
            else:
                messagebox.showwarning("No Scenario",
                    "Please select a scenario or load one in the Single Run tab first")
                return

        # Auto-add configuration if entry has text but no configs exist
        if not self.sv_states:
            state_str = self.sv_state_entry.get().strip()
            if state_str:
                # Auto-add the configuration from the entry field
                self._sv_add_state()
                # Check if it was added successfully
                if not self.sv_states:
                    # _sv_add_state showed an error, don't continue
                    return
            else:
                messagebox.showwarning("No Configurations", "Please add at least one configuration")
                return

        try:
            # Import required modules
            from python_code.Algorithms.Robots import MSR_Kinematic_Model
            import matplotlib.patches as patches

            # Clear the preview panel
            self.gui_state.ax.clear()

            # Create a motion planner to visualize the scenario (obstacles, etc.)
            MP_class = import_motion_planner()
            if MP_class:
                mp = MP_class(self.sv_config, usefullrobot=True)
                mp.visualize_scenario(self.gui_state.ax)

            # Visualize each configuration
            for idx, states in enumerate(self.sv_states):
                config_num = idx + 1
                color = self.sv_colors[idx % len(self.sv_colors)]

                # Debug: print what we're visualizing
                print(f"[DEBUG] Visualizing config #{config_num}: {len(states)} states")

                # Create robot with this configuration
                robot = MSR_Kinematic_Model(
                    initial_base_position=self.sv_config['robot']['base_position'],
                    number_of_links=self.sv_config['robot']['number_of_links'],
                    ldyn=self.sv_config['robot']['l_dyn'],
                    lstat=self.sv_config['robot']['l_stat'],
                    rmax=self.sv_config['robot']['r_max'],
                    rmin=self.sv_config['robot']['r_min'],
                    bent_link_angle=self.sv_config['robot']['bent_link_angle_rad'],
                    scale=self.sv_config['robot'].get('scale', 1.0)
                )

                # Set the link states
                robot.set_link_states(states)
                robot.update()

                # Draw the robot
                for link in robot.links:
                    vertices = link.get_vertices()
                    if len(vertices) > 0:
                        # Extract only x, y coordinates (ignore z)
                        vertices_2d = vertices[:, :2]
                        patch = patches.Polygon(vertices_2d, closed=True,
                                              edgecolor=color, facecolor=color,
                                              alpha=0.3, linewidth=1.5)
                        self.gui_state.ax.add_patch(patch)

            # Set axis properties
            self.gui_state.ax.set_aspect('equal')
            self.gui_state.ax.grid(True, alpha=0.3)
            self.gui_state.ax.set_xlabel('X [mm]')
            self.gui_state.ax.set_ylabel('Y [mm]')
            self.gui_state.ax.set_title(f'State Visualization - {len(self.sv_states)} Configuration(s)')

            # Auto-scale to fit all robots
            self.gui_state.ax.autoscale()

            # Add legend
            legend_elements = [patches.Patch(facecolor=self.sv_colors[i % len(self.sv_colors)],
                                            edgecolor=self.sv_colors[i % len(self.sv_colors)],
                                            label=f'Config {i+1}',
                                            alpha=0.5)
                             for i in range(len(self.sv_states))]
            self.gui_state.ax.legend(handles=legend_elements, loc='upper right', fontsize=9)

            self.gui_state.canvas.draw()
            self.sv_status_var.set(f"Visualized {len(self.sv_states)} configuration(s)")

        except Exception as e:
            messagebox.showerror("Visualization Error", f"Failed to visualize: {e}\n\n{traceback.format_exc()}")

    # Helper methods
    def _bind_text_widget_focus(self, widget):
        """Bind focus events to a text widget to disable/enable matplotlib keyboard shortcuts"""
        widget.bind('<FocusIn>', self._disable_mpl_key_events)
        widget.bind('<FocusOut>', self._enable_mpl_key_events)

    def _disable_mpl_key_events(self, event=None):
        """Disable matplotlib keyboard events when text widget has focus"""
        # Disable the default matplotlib key bindings
        canvas = self.gui_state.canvas
        if hasattr(canvas, 'toolbar') and canvas.toolbar:
            # Disable toolbar keyboard shortcuts
            canvas.toolbar._key_press_handler_id = None

        # Store and disconnect the figure's key press events
        if canvas.manager and hasattr(canvas.manager, 'key_press_handler_id'):
            if canvas.manager.key_press_handler_id is not None:
                canvas.mpl_disconnect(canvas.manager.key_press_handler_id)
                self._mpl_key_press_handler_id = canvas.manager.key_press_handler_id
                canvas.manager.key_press_handler_id = None

    def _enable_mpl_key_events(self, event=None):
        """Re-enable matplotlib keyboard events when text widget loses focus"""
        canvas = self.gui_state.canvas
        # Re-enable the toolbar keyboard shortcuts
        if hasattr(canvas, 'toolbar') and canvas.toolbar:
            if not hasattr(canvas.toolbar, '_key_press_handler_id') or canvas.toolbar._key_press_handler_id is None:
                # Reconnect if needed
                pass

        # Restore the figure's key press events
        if self._mpl_key_press_handler_id is not None:
            if canvas.manager and hasattr(canvas.manager, 'key_press_handler_id'):
                if canvas.manager.key_press_handler_id is None:
                    canvas.manager.key_press_handler_id = self._mpl_key_press_handler_id

    def _save_gui_config(self):
        """Save GUI configuration (last directories, etc.)"""
        # This would save configuration to a file
        # For now, just a placeholder as the main GUI handles this
        # The main GUI can access sv_last_directory if needed
        pass
