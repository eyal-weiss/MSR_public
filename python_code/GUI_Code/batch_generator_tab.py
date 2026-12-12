"""
Batch Generator Tab for MSR Motion Planning GUI

This module contains the BatchGeneratorTab class which provides scenario
generation through parameter permutations.

Features:
- Multi-file base scenario selection
- Parameter permutation specification
- Range and list value notation
- Recursive permutation generation
- Custom label support for parameters
- Progress tracking and logging
"""

import tkinter as tk
from tkinter import ttk, filedialog, messagebox, scrolledtext
import os
import json
import copy
import threading
import traceback

from .gui_utilities import (
    FONT_SIZE_SMALL, FONT_SIZE_NORMAL, FONT_FAMILY_DEFAULT
)


# Get workspace directory (parent of python_code)
workspace_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


class BatchGeneratorTab:
    """
    Batch Generator tab for the Motion Planning GUI

    Features:
    - Select base scenario files
    - Define parameter permutations
    - Generate all combinations
    - Custom labels for parameters
    - Range and list notation support
    """

    def __init__(self, parent, gui_state):
        """
        Initialize the Batch Generator tab

        Args:
            parent: Parent widget (typically a ttk.Notebook)
            gui_state: Shared GUI state object containing:
                - master: Root Tk window
                - bg_output_text: Output text widget (optional)
                - bg_status_label: Status label (optional)
                - bg_progress_bar: Progress bar (optional)
        """
        self.parent = parent
        self.gui_state = gui_state

        # Tab-specific state variables
        self._init_state()

    def _init_state(self):
        """Initialize tab-specific state variables"""
        # Batch generator state
        self.bg_base_files = []
        self.bg_parameters = []
        self.bg_fixed_values = []  # Fixed values that don't affect filename
        self.bg_scenario_folder = None
        self.bg_output_folder = None
        self.bg_params_data = {}

        # UI references
        self.bg_scenario_listbox = None
        self.bg_section_var = None
        self.bg_section_combo = None
        self.bg_param_var = None
        self.bg_param_combo = None
        self.bg_values_entry = None
        self.bg_label_entry = None
        self.bg_param_listbox = None
        self.bg_generate_button = None
        self.bg_status_label = None
        self.bg_log_text = None

        # Fixed values UI references
        self.bg_fixed_section_var = None
        self.bg_fixed_section_combo = None
        self.bg_fixed_param_var = None
        self.bg_fixed_param_combo = None
        self.bg_fixed_value_entry = None
        self.bg_fixed_listbox = None

    def setup(self):
        """
        Create and configure the tab UI

        Returns:
            ttk.Frame: The configured tab frame
        """
        self.frame = ttk.Frame(self.parent)

        # Build UI components
        self._setup_batch_generator_tab()

        return self.frame

    def _setup_batch_generator_tab(self):
        """Setup the batch scenario generator tab for creating scenario permutations"""
        # Initialize state variables
        self.bg_scenario_folder = tk.StringVar(value=os.path.join(workspace_dir, "Scenarios"))
        self.bg_output_folder = tk.StringVar(value=os.path.join(workspace_dir, "Scenarios", "batch"))

        # Main container with scrollbar
        main_container = ttk.Frame(self.frame)
        main_container.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Canvas and scrollbar for scrollable content
        canvas = tk.Canvas(main_container)
        scrollbar = ttk.Scrollbar(main_container, orient="vertical", command=canvas.yview)
        scrollable_frame = ttk.Frame(canvas)

        scrollable_frame.bind(
            "<Configure>",
            lambda e: canvas.configure(scrollregion=canvas.bbox("all"))
        )

        canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)

        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        # === Base Files Selection ===
        base_files_frame = ttk.LabelFrame(scrollable_frame, text="Base Scenario Files", padding=10)
        base_files_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Scenario folder selection
        folder_frame = ttk.Frame(base_files_frame)
        folder_frame.pack(fill=tk.X, pady=(0, 5))

        ttk.Label(folder_frame, text="Scenario Folder:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).pack(side=tk.LEFT, padx=(0, 5))
        ttk.Entry(folder_frame, textvariable=self.bg_scenario_folder, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), width=40).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 5))
        ttk.Button(folder_frame, text="Browse", command=self._bg_browse_scenario_folder).pack(side=tk.LEFT)
        ttk.Button(folder_frame, text="Refresh", command=self._bg_refresh_scenario_list).pack(side=tk.LEFT, padx=(5, 0))

        # Listbox for scenario files (multi-select)
        list_frame = ttk.Frame(base_files_frame)
        list_frame.pack(fill=tk.BOTH, expand=True, pady=(5, 0))

        ttk.Label(list_frame, text="Select Base Files (Ctrl+Click for multiple):", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).pack(anchor=tk.W)

        list_scroll = ttk.Scrollbar(list_frame)
        list_scroll.pack(side=tk.RIGHT, fill=tk.Y)

        self.bg_scenario_listbox = tk.Listbox(list_frame, selectmode=tk.EXTENDED,
                                               yscrollcommand=list_scroll.set,
                                               font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), height=6)
        self.bg_scenario_listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        list_scroll.config(command=self.bg_scenario_listbox.yview)

        # === Parameter Selection ===
        param_frame = ttk.LabelFrame(scrollable_frame, text="Parameter Permutations", padding=10)
        param_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Controls for adding parameters
        add_param_frame = ttk.Frame(param_frame)
        add_param_frame.pack(fill=tk.X, pady=(0, 5))

        ttk.Label(add_param_frame, text="Section:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).grid(row=0, column=0, sticky=tk.W, padx=(0, 5))
        self.bg_section_var = tk.StringVar()
        self.bg_section_combo = ttk.Combobox(add_param_frame, textvariable=self.bg_section_var,
                                              font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), width=20, state="readonly")
        self.bg_section_combo.grid(row=0, column=1, padx=(0, 10))
        self.bg_section_combo.bind("<<ComboboxSelected>>", self._bg_on_section_selected)

        ttk.Label(add_param_frame, text="Parameter:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).grid(row=0, column=2, sticky=tk.W, padx=(0, 5))
        self.bg_param_var = tk.StringVar()
        self.bg_param_combo = ttk.Combobox(add_param_frame, textvariable=self.bg_param_var,
                                            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), width=25, state="readonly")
        self.bg_param_combo.grid(row=0, column=3, padx=(0, 10))

        # Values specification
        values_frame = ttk.Frame(add_param_frame)
        values_frame.grid(row=1, column=0, columnspan=4, sticky=tk.W, pady=(5, 0))

        ttk.Label(values_frame, text="Values:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).pack(side=tk.LEFT, padx=(0, 5))
        self.bg_values_entry = ttk.Entry(values_frame, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), width=40)
        self.bg_values_entry.pack(side=tk.LEFT, padx=(0, 10))
        ttk.Label(values_frame, text="(e.g., [1,2,3] or [1:0.5:3])", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL), foreground="gray").pack(side=tk.LEFT)

        # Label customization
        label_frame = ttk.Frame(add_param_frame)
        label_frame.grid(row=2, column=0, columnspan=4, sticky=tk.W, pady=(5, 0))

        ttk.Label(label_frame, text="Label (optional):", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).pack(side=tk.LEFT, padx=(0, 5))
        self.bg_label_entry = ttk.Entry(label_frame, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), width=30)
        self.bg_label_entry.pack(side=tk.LEFT, padx=(0, 10))
        ttk.Label(label_frame, text="(default: parameter name)", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL), foreground="gray").pack(side=tk.LEFT)

        ttk.Button(add_param_frame, text="Add Parameter", command=self._bg_add_parameter).grid(row=2, column=3, sticky=tk.E, pady=(5, 0))

        # List of added parameters
        param_list_frame = ttk.Frame(param_frame)
        param_list_frame.pack(fill=tk.BOTH, expand=True, pady=(10, 0))

        ttk.Label(param_list_frame, text="Parameters to permute:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL, "bold")).pack(anchor=tk.W)

        param_scroll = ttk.Scrollbar(param_list_frame)
        param_scroll.pack(side=tk.RIGHT, fill=tk.Y)

        self.bg_param_listbox = tk.Listbox(param_list_frame, yscrollcommand=param_scroll.set,
                                            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), height=8)
        self.bg_param_listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        param_scroll.config(command=self.bg_param_listbox.yview)

        # Buttons for parameter list
        param_buttons = ttk.Frame(param_frame)
        param_buttons.pack(fill=tk.X, pady=(5, 0))

        ttk.Button(param_buttons, text="Remove Selected", command=self._bg_remove_parameter).pack(side=tk.LEFT, padx=(0, 5))
        ttk.Button(param_buttons, text="Clear All", command=self._bg_clear_parameters).pack(side=tk.LEFT)

        # === Fixed Values Section ===
        fixed_frame = ttk.LabelFrame(scrollable_frame, text="Fixed Values (applied to all, no filename change)", padding=10)
        fixed_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Controls for adding fixed values
        add_fixed_frame = ttk.Frame(fixed_frame)
        add_fixed_frame.pack(fill=tk.X, pady=(0, 5))

        ttk.Label(add_fixed_frame, text="Section:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).grid(row=0, column=0, sticky=tk.W, padx=(0, 5))
        self.bg_fixed_section_var = tk.StringVar()
        self.bg_fixed_section_combo = ttk.Combobox(add_fixed_frame, textvariable=self.bg_fixed_section_var,
                                                     font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), width=20, state="readonly")
        self.bg_fixed_section_combo.grid(row=0, column=1, padx=(0, 10))
        self.bg_fixed_section_combo.bind("<<ComboboxSelected>>", self._bg_on_fixed_section_selected)

        ttk.Label(add_fixed_frame, text="Parameter:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).grid(row=0, column=2, sticky=tk.W, padx=(0, 5))
        self.bg_fixed_param_var = tk.StringVar()
        self.bg_fixed_param_combo = ttk.Combobox(add_fixed_frame, textvariable=self.bg_fixed_param_var,
                                                   font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), width=25, state="readonly")
        self.bg_fixed_param_combo.grid(row=0, column=3, padx=(0, 10))

        # Value specification for fixed values
        fixed_values_frame = ttk.Frame(add_fixed_frame)
        fixed_values_frame.grid(row=1, column=0, columnspan=4, sticky=tk.W, pady=(5, 0))

        ttk.Label(fixed_values_frame, text="Value:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).pack(side=tk.LEFT, padx=(0, 5))
        self.bg_fixed_value_entry = ttk.Entry(fixed_values_frame, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), width=40)
        self.bg_fixed_value_entry.pack(side=tk.LEFT, padx=(0, 10))
        ttk.Label(fixed_values_frame, text="(e.g., 42, true, MSR_Kinematic_Model)", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL), foreground="gray").pack(side=tk.LEFT)

        ttk.Button(add_fixed_frame, text="Add Fixed Value", command=self._bg_add_fixed_value).grid(row=1, column=3, sticky=tk.E, pady=(5, 0))

        # List of added fixed values
        fixed_list_frame = ttk.Frame(fixed_frame)
        fixed_list_frame.pack(fill=tk.BOTH, expand=True, pady=(10, 0))

        ttk.Label(fixed_list_frame, text="Fixed values (applied to all generated files):", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL, "bold")).pack(anchor=tk.W)

        fixed_scroll = ttk.Scrollbar(fixed_list_frame)
        fixed_scroll.pack(side=tk.RIGHT, fill=tk.Y)

        self.bg_fixed_listbox = tk.Listbox(fixed_list_frame, yscrollcommand=fixed_scroll.set,
                                            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), height=5)
        self.bg_fixed_listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        fixed_scroll.config(command=self.bg_fixed_listbox.yview)

        # Buttons for fixed values list
        fixed_buttons = ttk.Frame(fixed_frame)
        fixed_buttons.pack(fill=tk.X, pady=(5, 0))

        ttk.Button(fixed_buttons, text="Remove Selected", command=self._bg_remove_fixed_value).pack(side=tk.LEFT, padx=(0, 5))
        ttk.Button(fixed_buttons, text="Clear All", command=self._bg_clear_fixed_values).pack(side=tk.LEFT)

        # === Output Settings ===
        output_frame = ttk.LabelFrame(scrollable_frame, text="Output Settings", padding=10)
        output_frame.pack(fill=tk.X, padx=5, pady=5)

        folder_output_frame = ttk.Frame(output_frame)
        folder_output_frame.pack(fill=tk.X, pady=(0, 5))

        ttk.Label(folder_output_frame, text="Output Folder:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).pack(side=tk.LEFT, padx=(0, 5))
        ttk.Entry(folder_output_frame, textvariable=self.bg_output_folder, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), width=40).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 5))
        ttk.Button(folder_output_frame, text="Browse", command=self._bg_browse_output_folder).pack(side=tk.LEFT)

        # === Generate Button ===
        generate_frame = ttk.Frame(scrollable_frame)
        generate_frame.pack(fill=tk.X, padx=5, pady=10)

        self.bg_generate_button = ttk.Button(generate_frame, text="Generate Scenarios",
                                              command=self._bg_generate_scenarios)
        self.bg_generate_button.pack(side=tk.LEFT, padx=(0, 10))

        self.bg_status_label = ttk.Label(generate_frame, text="Ready", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        self.bg_status_label.pack(side=tk.LEFT)

        # === Output Log ===
        log_frame = ttk.LabelFrame(scrollable_frame, text="Generation Log", padding=10)
        log_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        self.bg_log_text = scrolledtext.ScrolledText(log_frame, height=10, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), wrap=tk.WORD)
        self.bg_log_text.pack(fill=tk.BOTH, expand=True)

        # Initialize data
        self._bg_load_parameters()
        self._bg_refresh_scenario_list()

    def _bg_browse_scenario_folder(self):
        """Browse for scenario folder"""
        folder = filedialog.askdirectory(initialdir=self.bg_scenario_folder.get(),
                                          title="Select Scenario Folder")
        if folder:
            self.bg_scenario_folder.set(folder)
            self._bg_refresh_scenario_list()

    def _bg_browse_output_folder(self):
        """Browse for output folder"""
        folder = filedialog.askdirectory(initialdir=self.bg_output_folder.get(),
                                          title="Select Output Folder")
        if folder:
            self.bg_output_folder.set(folder)

    def _bg_refresh_scenario_list(self):
        """Refresh the list of scenario files"""
        folder = self.bg_scenario_folder.get()
        self.bg_scenario_listbox.delete(0, tk.END)

        if not os.path.isdir(folder):
            return

        # Get all JSON files
        try:
            files = [f for f in os.listdir(folder) if f.endswith('.json')]
            files.sort()

            for f in files:
                self.bg_scenario_listbox.insert(tk.END, f)
        except Exception as e:
            self._bg_log(f"Error loading scenario files: {e}")

    def _bg_load_parameters(self):
        """Load available parameters from Motion_Planning_Parameters.json"""
        try:
            params_file = os.path.join(workspace_dir, "Motion_Planning_Parameters.json")
            with open(params_file, 'r') as f:
                data = json.load(f)

            self.bg_params_data = data

            # Extract section names from default_values
            sections = list(data.get('default_values', {}).keys())
            self.bg_section_combo['values'] = sections
            self.bg_fixed_section_combo['values'] = sections

            if sections:
                self.bg_section_combo.current(0)
                self._bg_on_section_selected(None)
                self.bg_fixed_section_combo.current(0)
                self._bg_on_fixed_section_selected(None)
        except Exception as e:
            self._bg_log(f"Error loading parameters: {e}")
            self.bg_params_data = {}

    def _bg_on_section_selected(self, event):
        """Update parameter list when section is selected"""
        section = self.bg_section_var.get()
        if not section:
            return

        try:
            params = list(self.bg_params_data.get('default_values', {}).get(section, {}).keys())
            self.bg_param_combo['values'] = params

            if params:
                self.bg_param_combo.current(0)
        except Exception as e:
            self._bg_log(f"Error loading parameters for section: {e}")

    def _bg_add_parameter(self):
        """Add a parameter to the permutation list"""
        section = self.bg_section_var.get()
        param = self.bg_param_var.get()
        values_spec = self.bg_values_entry.get().strip()
        label = self.bg_label_entry.get().strip()

        if not section or not param or not values_spec:
            messagebox.showwarning("Missing Input", "Please select section, parameter, and specify values.")
            return

        # Use parameter name as label if not specified
        if not label:
            label = param

        # Validate values specification
        try:
            self._bg_parse_values(values_spec)
        except Exception as e:
            messagebox.showerror("Invalid Values", f"Error parsing values: {e}\n\nUse format [1,2,3] or [1:0.5:3]")
            return

        # Add to list
        self.bg_parameters.append((section, param, label, values_spec))
        self.bg_param_listbox.insert(tk.END, f"{section}.{param} ({label}): {values_spec}")

        # Clear inputs
        self.bg_values_entry.delete(0, tk.END)
        self.bg_label_entry.delete(0, tk.END)

        self._bg_log(f"Added parameter: {section}.{param} with values {values_spec}")

    def _bg_remove_parameter(self):
        """Remove selected parameter from the list"""
        selection = self.bg_param_listbox.curselection()
        if not selection:
            return

        index = selection[0]
        self.bg_param_listbox.delete(index)
        del self.bg_parameters[index]

        self._bg_log(f"Removed parameter at index {index}")

    def _bg_clear_parameters(self):
        """Clear all parameters"""
        self.bg_param_listbox.delete(0, tk.END)
        self.bg_parameters.clear()
        self._bg_log("Cleared all parameters")

    def _bg_on_fixed_section_selected(self, event):
        """Update parameter list when section is selected for fixed values"""
        section = self.bg_fixed_section_var.get()
        if not section:
            return

        try:
            params = list(self.bg_params_data.get('default_values', {}).get(section, {}).keys())
            self.bg_fixed_param_combo['values'] = params

            if params:
                self.bg_fixed_param_combo.current(0)
        except Exception as e:
            self._bg_log(f"Error loading parameters for fixed section: {e}")

    def _bg_add_fixed_value(self):
        """Add a fixed value to the list"""
        section = self.bg_fixed_section_var.get()
        param = self.bg_fixed_param_var.get()
        value_str = self.bg_fixed_value_entry.get().strip()

        if not section or not param or not value_str:
            messagebox.showwarning("Missing Input", "Please select section, parameter, and specify a value.")
            return

        # Parse the value
        try:
            value = self._bg_parse_single_value(value_str)
        except Exception as e:
            messagebox.showerror("Invalid Value", f"Error parsing value: {e}")
            return

        # Add to list
        self.bg_fixed_values.append((section, param, value))
        self.bg_fixed_listbox.insert(tk.END, f"{section}.{param} = {value_str}")

        # Clear input
        self.bg_fixed_value_entry.delete(0, tk.END)

        self._bg_log(f"Added fixed value: {section}.{param} = {value_str}")

    def _bg_parse_single_value(self, value_str):
        """Parse a single value string into the appropriate type"""
        value_str = value_str.strip()

        # Handle booleans
        if value_str.lower() == 'true':
            return True
        elif value_str.lower() == 'false':
            return False

        # Try to parse as number
        try:
            if '.' in value_str:
                return float(value_str)
            else:
                return int(value_str)
        except ValueError:
            # Return as string
            return value_str

    def _bg_remove_fixed_value(self):
        """Remove selected fixed value from the list"""
        selection = self.bg_fixed_listbox.curselection()
        if not selection:
            return

        index = selection[0]
        self.bg_fixed_listbox.delete(index)
        del self.bg_fixed_values[index]

        self._bg_log(f"Removed fixed value at index {index}")

    def _bg_clear_fixed_values(self):
        """Clear all fixed values"""
        self.bg_fixed_listbox.delete(0, tk.END)
        self.bg_fixed_values.clear()
        self._bg_log("Cleared all fixed values")

    def _bg_parse_values(self, values_spec):
        """Parse values specification into a list of values

        Supports:
        - List format: [1, 2, 3.5]
        - Range format: [1:0.5:5] (start:step:end)
        """
        values_spec = values_spec.strip()

        if not values_spec.startswith('[') or not values_spec.endswith(']'):
            raise ValueError("Values must be enclosed in brackets: [...]")

        inner = values_spec[1:-1].strip()

        # Check if it's a range format (contains ':')
        if ':' in inner:
            parts = inner.split(':')
            if len(parts) != 3:
                raise ValueError("Range format must be [start:step:end]")

            start = float(parts[0].strip())
            step = float(parts[1].strip())
            end = float(parts[2].strip())

            if step <= 0:
                raise ValueError("Step must be positive")

            values = []
            current = start
            while current <= end + 1e-9:  # Small epsilon for floating point comparison
                values.append(current)
                current += step

            return values
        else:
            # List format
            parts = inner.split(',')
            values = []

            for part in parts:
                part = part.strip()
                if not part:
                    continue

                # Try to parse as number
                try:
                    # Try int first
                    if '.' not in part:
                        values.append(int(part))
                    else:
                        values.append(float(part))
                except ValueError:
                    # If not a number, keep as string (for dropdowns, booleans)
                    if part.lower() == 'true':
                        values.append(True)
                    elif part.lower() == 'false':
                        values.append(False)
                    else:
                        values.append(part)

            return values

    def _bg_generate_scenarios(self):
        """Generate all permutations of scenarios"""
        # Validate inputs
        selected_indices = self.bg_scenario_listbox.curselection()
        if not selected_indices:
            messagebox.showwarning("No Base Files", "Please select at least one base scenario file.")
            return

        if not self.bg_parameters and not self.bg_fixed_values:
            messagebox.showwarning("No Parameters", "Please add at least one parameter to permute or fixed value to apply.")
            return

        # Get selected base files
        base_files = [self.bg_scenario_listbox.get(i) for i in selected_indices]

        # Create output folder if it doesn't exist
        output_folder = self.bg_output_folder.get()
        try:
            os.makedirs(output_folder, exist_ok=True)
        except Exception as e:
            messagebox.showerror("Error", f"Could not create output folder: {e}")
            return

        # Disable generate button during generation
        self.bg_generate_button.config(state=tk.DISABLED)
        self.bg_status_label.config(text="Generating...")

        # Clear log
        self.bg_log_text.delete('1.0', tk.END)

        # Run generation in a thread
        thread = threading.Thread(target=self._bg_generate_worker, args=(base_files, output_folder))
        thread.daemon = True
        thread.start()

    def _bg_generate_worker(self, base_files, output_folder):
        """Worker thread for generating scenarios"""
        try:
            total_count = 0
            scenario_folder = self.bg_scenario_folder.get()

            for base_file in base_files:
                base_path = os.path.join(scenario_folder, base_file)

                # Load base scenario
                try:
                    with open(base_path, 'r') as f:
                        base_scenario = json.load(f)
                except Exception as e:
                    self._bg_log(f"Error loading {base_file}: {e}")
                    continue

                # Get base filename without extension
                base_name = os.path.splitext(base_file)[0]

                # Parse all parameter values
                param_values_list = []
                for section, param, label, values_spec in self.bg_parameters:
                    try:
                        values = self._bg_parse_values(values_spec)
                        param_values_list.append((section, param, label, values))
                    except Exception as e:
                        self._bg_log(f"Error parsing values for {section}.{param}: {e}")
                        continue

                # Generate all permutations recursively
                # If no permutation parameters but we have fixed values, generate one file per base
                if not param_values_list and self.bg_fixed_values:
                    # Just apply fixed values to base scenario
                    count = self._bg_generate_permutations(base_scenario, base_name, param_values_list,
                                                            0, output_folder, {})
                else:
                    count = self._bg_generate_permutations(base_scenario, base_name, param_values_list,
                                                            0, output_folder, {})
                total_count += count

                self._bg_log(f"Generated {count} scenarios from {base_file}")

            # Update status
            self.gui_state.master.after(0, lambda: self.bg_status_label.config(text=f"Complete! Generated {total_count} scenarios"))
            self._bg_log(f"\n=== Generation Complete ===")
            self._bg_log(f"Total scenarios generated: {total_count}")
            self._bg_log(f"Output folder: {output_folder}")

        except Exception as e:
            self._bg_log(f"\nError during generation: {e}")
            self._bg_log(traceback.format_exc())
            self.gui_state.master.after(0, lambda: self.bg_status_label.config(text="Error occurred"))
        finally:
            # Re-enable button
            self.gui_state.master.after(0, lambda: self.bg_generate_button.config(state=tk.NORMAL))

    def _bg_generate_permutations(self, scenario, base_name, param_list, param_index,
                                   output_folder, current_values):
        """Recursively generate all permutations of parameter values

        Args:
            scenario: Current scenario dict
            base_name: Base filename
            param_list: List of (section, param, label, values) tuples
            param_index: Current parameter index
            output_folder: Output directory
            current_values: Dict tracking current values for filename generation

        Returns:
            Number of scenarios generated
        """
        # Base case: all parameters assigned, save the scenario
        if param_index >= len(param_list):
            # Apply fixed values (these don't affect the filename)
            scenario_with_fixed = copy.deepcopy(scenario)
            for section, param, value in self.bg_fixed_values:
                if section in scenario_with_fixed:
                    scenario_with_fixed[section][param] = value
                else:
                    # Create section if it doesn't exist
                    scenario_with_fixed[section] = {param: value}

            # Build filename from current values (only permuted parameters)
            # Use double underscore (__) to separate base name from permutations
            # This allows easy identification of the original file when grouping results
            filename_parts = [base_name, ""]  # Empty string creates __ when joined

            for section, param, label, values in param_list:
                value = current_values.get((section, param))
                # Format value for filename (replace decimal points with 'p' for filesystem compatibility)
                if isinstance(value, float):
                    # Format float, strip trailing zeros, replace '.' with 'p'
                    value_str = f"{value:.2f}".rstrip('0').rstrip('.')
                    value_str = value_str.replace('.', 'p')
                elif isinstance(value, bool):
                    value_str = str(value).lower()
                else:
                    value_str = str(value)
                    # Also replace decimal points in string values that might be numbers
                    value_str = value_str.replace('.', 'p')

                filename_parts.append(f"{label}_{value_str}")

            filename = "_".join(filename_parts) + ".json"
            filepath = os.path.join(output_folder, filename)

            # Save scenario
            try:
                with open(filepath, 'w') as f:
                    json.dump(scenario_with_fixed, f, indent=2)
                return 1
            except Exception as e:
                self._bg_log(f"Error saving {filename}: {e}")
                return 0

        # Recursive case: iterate over values for current parameter
        section, param, label, values = param_list[param_index]
        count = 0

        for value in values:
            # Create a copy of the scenario
            scenario_copy = copy.deepcopy(scenario)

            # Update the parameter value
            if section in scenario_copy and param in scenario_copy[section]:
                scenario_copy[section][param] = value
            else:
                self._bg_log(f"Warning: {section}.{param} not found in scenario, skipping")
                continue

            # Track current value for filename
            current_values[(section, param)] = value

            # Recurse to next parameter
            count += self._bg_generate_permutations(scenario_copy, base_name, param_list,
                                                     param_index + 1, output_folder, current_values)

        return count

    def _bg_log(self, message):
        """Add a message to the log"""
        def update_log():
            self.bg_log_text.insert(tk.END, message + "\n")
            self.bg_log_text.see(tk.END)

        # Check if we're on the main thread
        if threading.current_thread() == threading.main_thread():
            update_log()
        else:
            self.gui_state.master.after(0, update_log)
