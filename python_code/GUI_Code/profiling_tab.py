"""
Profiling Tab for MSR Motion Planning GUI

This module contains the ProfilingTab class which provides C++ code profiling
capabilities for motion planning scenarios.

Features:
- Scenario selection and profiling execution
- Support for multiple profiling tools (perf, callgrind, gprof)
- Configurable node expansion limits
- Function filtering and top-N display
- Bar chart visualization of profiling results
- Sortable table view of profiling data
- Results export and folder management
"""

import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import os
import subprocess
import platform
import traceback

from .gui_utilities import (
    FONT_SIZE_SMALL, FONT_SIZE_NORMAL, FONT_FAMILY_DEFAULT
)


# Get workspace directory (parent of python_code)
workspace_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


class ProfilingTab:
    """
    Profiling tab for the Motion Planning GUI

    Features:
    - C++ profiling with scenario selection
    - Multiple profiling tools (perf, callgrind, gprof)
    - Configurable max node expansion
    - Dynamic filtering of external functions
    - Top-N function display
    - Bar chart and table visualizations
    - Results management
    """

    def __init__(self, parent, gui_state):
        """
        Initialize the Profiling tab

        Args:
            parent: Parent widget (typically a ttk.Notebook)
            gui_state: Shared GUI state object containing:
                - master: Root Tk window
                - scenarios_folder: Path to scenarios folder
                - current_scenario_path: Currently selected scenario
                - prof_output_text: Output text widget (optional)
                - prof_results_data: Stored profiling results
        """
        self.parent = parent
        self.gui_state = gui_state

        # Tab-specific state variables
        self._init_state()

    def _init_state(self):
        """Initialize tab-specific state variables"""
        # Profiling configuration
        self.prof_folder_var = None
        self.prof_max_nodes_var = None
        self.prof_profiler_type_var = None
        self.prof_filter_external_var = None
        self.prof_min_calls_var = None
        self.prof_top_n_var = None

        # UI references
        self.prof_scenario_listbox = None
        self.prof_run_button = None
        self.prof_plot_button = None
        self.prof_table_button = None
        self.prof_table_from_file_button = None
        self.prof_open_folder_button = None
        self.prof_status_var = None

        # Matplotlib components (separate from main canvas)
        self.prof_fig = None
        self.prof_ax = None
        self.prof_canvas = None

        # Profiling state
        self.prof_current_scenario = None
        self.prof_current_csv_path = None
        self.prof_current_data = None

    def setup(self):
        """
        Create and configure the tab UI

        Returns:
            ttk.Frame: The configured tab frame
        """
        self.frame = ttk.Frame(self.parent)

        # Build UI components
        self._setup_profiling_tab()

        return self.frame

    def _setup_profiling_tab(self):
        """Setup the profiling tab - C++ only with scenario list selection"""

        # Scenario Selection Section (similar to Single Run)
        scenario_frame = ttk.LabelFrame(self.frame, text="Scenario Selection", padding=10)
        scenario_frame.pack(fill=tk.X, padx=5, pady=5)

        # Folder selection
        folder_frame = ttk.Frame(scenario_frame)
        folder_frame.pack(fill=tk.X, pady=(0, 5))

        ttk.Label(folder_frame, text="Scenarios Folder:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).pack(side=tk.LEFT)
        self.prof_folder_var = tk.StringVar(value=self.gui_state.scenarios_folder)
        folder_entry = ttk.Entry(folder_frame, textvariable=self.prof_folder_var, state="readonly", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        folder_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(5, 5))
        ttk.Button(folder_frame, text="Browse", command=self._prof_browse_scenarios_folder).pack(side=tk.RIGHT)

        # Scenario listbox
        listbox_frame = ttk.Frame(scenario_frame)
        listbox_frame.pack(fill=tk.BOTH, expand=True, pady=(5, 0))

        self.prof_scenario_listbox = tk.Listbox(listbox_frame, height=8, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), selectmode=tk.EXTENDED)
        self.prof_scenario_listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.prof_scenario_listbox.bind('<<ListboxSelect>>', self._prof_on_scenario_select)

        scenario_scrollbar = ttk.Scrollbar(listbox_frame, orient=tk.VERTICAL, command=self.prof_scenario_listbox.yview)
        scenario_scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.prof_scenario_listbox.config(yscrollcommand=scenario_scrollbar.set)

        # Refresh button
        button_frame = ttk.Frame(scenario_frame)
        button_frame.pack(fill=tk.X, pady=(5, 0))
        ttk.Button(button_frame, text="Refresh List", command=self._prof_refresh_scenarios).pack(side=tk.LEFT)

        # Profiler Configuration Section
        config_frame = ttk.LabelFrame(self.frame, text="Profiling Configuration (C++ Only)", padding=10)
        config_frame.pack(fill=tk.X, padx=5, pady=5)

        # Row 1: Max Nodes
        row1 = ttk.Frame(config_frame)
        row1.pack(fill=tk.X, pady=(0, 5))

        ttk.Label(row1, text="Max Node Expansion:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).grid(row=0, column=0, sticky=tk.W, padx=(0, 5))
        self.prof_max_nodes_var = tk.StringVar(value="-1")
        max_nodes_entry = ttk.Entry(row1, textvariable=self.prof_max_nodes_var, width=15, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        max_nodes_entry.grid(row=0, column=1, padx=(0, 5))
        ttk.Label(row1, text="(-1 = use JSON value)", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL), foreground="gray").grid(row=0, column=2, sticky=tk.W)

        # Row 2: Profiler Type and Filter Options
        row2 = ttk.Frame(config_frame)
        row2.pack(fill=tk.X, pady=(0, 5))

        ttk.Label(row2, text="Profiler:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).pack(side=tk.LEFT, padx=(0, 5))
        self.prof_profiler_type_var = tk.StringVar(value='perf')  # perf is fastest and most reliable
        profiler_combo = ttk.Combobox(row2, textvariable=self.prof_profiler_type_var,
                                       values=['perf', 'callgrind', 'gprof'],
                                       state='readonly', width=12,
                                       font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        profiler_combo.pack(side=tk.LEFT, padx=(0, 20))

        self.prof_filter_external_var = tk.BooleanVar(value=True)  # Default: filter external functions
        ttk.Checkbutton(row2, text="Filter External Repository Functions",
                       variable=self.prof_filter_external_var).pack(side=tk.LEFT, padx=(0, 20))

        # Row 3: Min Calls and Top N
        row3 = ttk.Frame(config_frame)
        row3.pack(fill=tk.X, pady=(0, 5))

        # Min Calls Filter removed - perf is a sampling profiler, doesn't track call counts
        self.prof_min_calls_var = tk.IntVar(value=0)  # Keep variable for backward compatibility

        ttk.Label(row3, text="Top N Functions:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).grid(row=0, column=0, sticky=tk.W, padx=(0, 5))
        self.prof_top_n_var = tk.IntVar(value=10)
        top_n_spinbox = ttk.Spinbox(row3, from_=1, to=50, textvariable=self.prof_top_n_var, width=10, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        top_n_spinbox.grid(row=0, column=1)

        # Bind filter controls to dynamic update
        self.prof_top_n_var.trace_add('write', lambda *args: self._prof_update_plot_filters())
        self.prof_filter_external_var.trace_add('write', lambda *args: self._prof_update_plot_filters())

        # Run Buttons Section
        button_frame = ttk.Frame(self.frame)
        button_frame.pack(fill=tk.X, padx=5, pady=5)

        self.prof_run_button = ttk.Button(button_frame, text="▶ Run Profiling (External Terminal)", command=self._prof_run_profiling, width=30)
        self.prof_run_button.pack(side=tk.LEFT, padx=5)

        self.prof_plot_button = ttk.Button(button_frame, text="📊 Plot CSV Results", command=self._prof_plot_results, width=20)
        self.prof_plot_button.pack(side=tk.LEFT, padx=5)

        self.prof_table_button = ttk.Button(button_frame, text="📋 View CSV Table", command=self._prof_show_table_from_csv, width=20)
        self.prof_table_button.pack(side=tk.LEFT, padx=5)

        self.prof_open_folder_button = ttk.Button(button_frame, text="📁 Open Results Folder", command=self._prof_open_results_folder, width=20)
        self.prof_open_folder_button.pack(side=tk.LEFT, padx=5)

        # Status Section
        status_frame = ttk.LabelFrame(self.frame, text="Status", padding=5)
        status_frame.pack(fill=tk.X, padx=5, pady=5)

        self.prof_status_var = tk.StringVar(value="Ready to profile - Click 'Run Profiling' to launch external terminal")
        ttk.Label(status_frame, textvariable=self.prof_status_var, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), foreground="blue").pack(side=tk.LEFT, padx=5)

        # Results Visualization Section
        results_frame = ttk.LabelFrame(self.frame, text="Profiling Results", padding=5)
        results_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Create matplotlib figure for bar chart
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

        self.prof_fig = Figure(figsize=(10, 6), dpi=90)
        self.prof_ax = self.prof_fig.add_subplot(111)
        self.prof_canvas = FigureCanvasTkAgg(self.prof_fig, master=results_frame)
        self.prof_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Load initial scenarios
        self._prof_refresh_scenarios()

    def _prof_browse_scenarios_folder(self):
        """Browse for scenarios folder"""
        folder = filedialog.askdirectory(
            title="Select Scenarios Folder",
            initialdir=self.prof_folder_var.get()
        )
        if folder:
            self.prof_folder_var.set(folder)
            self._prof_refresh_scenarios()

    def _prof_refresh_scenarios(self):
        """Refresh the list of scenarios in the listbox"""
        try:
            folder = self.prof_folder_var.get()
            if not os.path.exists(folder):
                self.prof_scenario_listbox.delete(0, tk.END)
                return

            # Get all JSON files
            json_files = [f for f in os.listdir(folder) if f.endswith('.json')]
            json_files.sort()

            # Update listbox
            self.prof_scenario_listbox.delete(0, tk.END)
            for filename in json_files:
                self.prof_scenario_listbox.insert(tk.END, filename)

            # Select first item if available
            if json_files:
                self.prof_scenario_listbox.selection_set(0)
                self._prof_on_scenario_select(None)

        except Exception as e:
            print(f"Error refreshing scenarios: {e}")

    def _prof_on_scenario_select(self, event):
        """Handle scenario selection - update preview axes"""
        try:
            selection = self.prof_scenario_listbox.curselection()
            if not selection:
                return

            filename = self.prof_scenario_listbox.get(selection[0])
            scenario_path = os.path.join(self.prof_folder_var.get(), filename)

            if not os.path.exists(scenario_path):
                print(f"Scenario file does not exist: {scenario_path}")
                return

            # Store current scenario
            self.prof_current_scenario = scenario_path

            # Update the preview panel with the selected scenario
            # This requires access to the main GUI's _load_and_preview_scenario method
            self.gui_state.current_scenario_path = scenario_path
            # Note: The actual preview update would be handled by the main GUI
            # if it has the _load_and_preview_scenario method

        except Exception as e:
            print(f"Error loading scenario for profiling tab: {e}")
            traceback.print_exc()

    def _prof_run_profiling(self):
        """Run profiling on selected scenario(s) in external terminal"""
        # Get all selected scenarios
        selection = self.prof_scenario_listbox.curselection()
        if not selection:
            messagebox.showerror("No Scenario", "Please select at least one scenario to profile.")
            return

        # Build list of scenario paths
        folder = self.prof_folder_var.get()
        scenarios_to_run = []
        for idx in selection:
            filename = self.prof_scenario_listbox.get(idx)
            scenario_path = os.path.join(folder, filename)
            if os.path.exists(scenario_path):
                scenarios_to_run.append(scenario_path)

        if not scenarios_to_run:
            messagebox.showerror("No Valid Scenarios", "No valid scenarios selected.")
            return

        # Get profiling parameters
        profiler_type = self.prof_profiler_type_var.get()
        max_nodes_str = self.prof_max_nodes_var.get()
        try:
            max_nodes = int(max_nodes_str)
        except:
            max_nodes = -1

        # Launch profiling script in external terminal for each scenario
        profiling_script = os.path.join(workspace_dir, "scripts", "run_profiling.sh")

        if not os.path.exists(profiling_script):
            messagebox.showerror("Script Not Found", f"Profiling script not found:\n{profiling_script}")
            return

        # Launch external terminal for each scenario
        num_scenarios = len(scenarios_to_run)

        if num_scenarios == 1:
            # Single scenario - launch once
            scenario_path = scenarios_to_run[0]
            self._launch_profiling_terminal(profiling_script, scenario_path, profiler_type, max_nodes)
            self.prof_status_var.set(f"Profiling launched in external terminal")
        else:
            # Multiple scenarios - ask user if they want sequential or parallel
            response = messagebox.askyesno(
                "Multiple Scenarios",
                f"You selected {num_scenarios} scenarios.\n\n"
                "Launch all in parallel terminals (Yes) or sequentially (No)?"
            )

            if response:  # Parallel
                for scenario_path in scenarios_to_run:
                    self._launch_profiling_terminal(profiling_script, scenario_path, profiler_type, max_nodes)
                self.prof_status_var.set(f"{num_scenarios} profiling sessions launched in parallel")
            else:  # Sequential - create a wrapper script
                self._launch_sequential_profiling(scenarios_to_run, profiler_type, max_nodes)
                self.prof_status_var.set(f"Sequential profiling of {num_scenarios} scenarios launched")

    def _launch_profiling_terminal(self, script_path, scenario_path, profiler_type, max_nodes):
        """Launch profiling script in external terminal (same approach as Single Run)"""
        import tempfile

        try:
            # Create a temporary script file (same approach as Single Run tab)
            with tempfile.NamedTemporaryFile(mode='w', suffix='.sh', delete=False) as f:
                f.write('#!/bin/bash\n')
                f.write(f"cd '{workspace_dir}'\n")
                f.write("echo 'Starting profiling...'\n")
                f.write("echo ''\n")

                # Write the profiling command
                if scenario_path:  # Normal profiling
                    f.write(f'"{script_path}" "{scenario_path}" {profiler_type} {max_nodes}\n')
                else:  # Sequential script
                    f.write(f'"{script_path}"\n')

                f.write("echo ''\n")
                f.write("echo 'Profiling completed!'\n")
                f.write("read -p 'Press Enter to close...'\n")
                temp_script = f.name

            # Make script executable
            os.chmod(temp_script, 0o755)

            # Determine terminal emulator based on platform
            system = platform.system()

            if system == "Linux":
                # Try different terminal emulators (using Single Run's working approach)
                from .gui_utilities import find_available_terminal

                terminal_cmd_name, terminal_display_name = find_available_terminal()

                if not terminal_cmd_name:
                    messagebox.showerror("No Terminal",
                        "Could not find a suitable terminal emulator.\n\n"
                        "Please install: xterm, gnome-terminal, konsole, or xfce4-terminal\n\n"
                        f"Or run profiling directly:\n./scripts/run_profiling.sh \"{scenario_path}\" {profiler_type} {max_nodes}")
                    os.unlink(temp_script)
                    return

                # Build terminal command based on type
                if terminal_cmd_name == 'gnome-terminal':
                    term_cmd = ['gnome-terminal', '--geometry=120x40', '--', 'bash', temp_script]
                elif terminal_cmd_name == 'xterm':
                    term_cmd = ['xterm', '-geometry', '120x40', '-e', 'bash', temp_script]
                elif terminal_cmd_name == 'konsole':
                    term_cmd = ['konsole', '--geometry', '1200x800', '-e', 'bash', temp_script]
                elif terminal_cmd_name == 'xfce4-terminal':
                    term_cmd = ['xfce4-terminal', '--geometry=120x40', '--command', f'bash {temp_script}']
                else:
                    term_cmd = [terminal_cmd_name, '-e', 'bash', temp_script]

                # Launch terminal (same as Single Run)
                subprocess.Popen(
                    term_cmd,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    stdin=subprocess.DEVNULL,
                    start_new_session=True
                )

                print(f"[Profiling] Launched {terminal_display_name} successfully")
                return  # Success!

            elif system == "Darwin":  # macOS
                # Use osascript to open Terminal.app
                applescript = f'tell application "Terminal" to do script "bash {temp_script}"'
                subprocess.Popen(['osascript', '-e', applescript])

            else:  # Windows
                # Use cmd.exe
                subprocess.Popen(['cmd', '/k', 'bash', temp_script], cwd=workspace_dir)

        except Exception as e:
            messagebox.showerror("Launch Error", f"Failed to launch profiling terminal:\n{str(e)}")
            # Clean up temp script on error
            if 'temp_script' in locals() and os.path.exists(temp_script):
                os.unlink(temp_script)

    def _launch_sequential_profiling(self, scenario_paths, profiler_type, max_nodes):
        """Create and launch a script that runs profiling sequentially"""
        # Create temporary script for sequential execution
        script_content = "#!/bin/bash\n\n"
        script_content += f"cd {workspace_dir}\n\n"

        for i, scenario_path in enumerate(scenario_paths, 1):
            scenario_name = os.path.basename(scenario_path)
            script_content += f'echo ""\n'
            script_content += f'echo "=== Profiling {i}/{len(scenario_paths)}: {scenario_name} ==="\n'
            script_content += f'echo ""\n'
            script_content += f'./scripts/run_profiling.sh "{scenario_path}" {profiler_type} {max_nodes}\n'
            script_content += f'echo ""\n\n'

        script_content += 'echo "=== All scenarios complete ==="\n'
        script_content += 'read -p "Press Enter to close..."\n'

        # Write to temp file
        temp_script = os.path.join(workspace_dir, "temp_sequential_profiling.sh")
        with open(temp_script, 'w') as f:
            f.write(script_content)
        os.chmod(temp_script, 0o755)

        # Launch in terminal
        self._launch_profiling_terminal(temp_script, "", "", "")

    def _prof_plot_results(self):
        """Plot results from a selected CSV file"""
        profiling_folder = os.path.join(workspace_dir, "tests", "profiling_data")

        csv_file = filedialog.askopenfilename(
            title="Select Profiling CSV Results",
            initialdir=profiling_folder if os.path.exists(profiling_folder) else workspace_dir,
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")]
        )

        if csv_file:
            self._prof_plot_csv(csv_file)

    def _prof_open_results_folder(self):
        """Open the profiling results folder in file manager"""
        profiling_folder = os.path.join(workspace_dir, "tests", "profiling_data")

        # Create folder if it doesn't exist
        if not os.path.exists(profiling_folder):
            os.makedirs(profiling_folder, exist_ok=True)

        # Open folder in file manager (cross-platform)
        import subprocess
        import platform

        try:
            if platform.system() == "Darwin":  # macOS
                subprocess.run(["open", profiling_folder])
            elif platform.system() == "Windows":
                os.startfile(profiling_folder)
            else:  # Linux and others
                subprocess.run(["xdg-open", profiling_folder])
        except Exception as e:
            messagebox.showerror("Error", f"Could not open folder:\n{profiling_folder}\n\nError: {e}")

    def _prof_plot_csv(self, csv_path):
        """Plot profiling results from CSV file"""
        try:
            if not csv_path:
                messagebox.showerror("No File", "No profiling results file specified.")
                return

            if not os.path.exists(csv_path):
                messagebox.showerror("File Not Found", f"File not found: {csv_path}")
                return

            # Load CSV data
            import csv as csv_module
            functions = []

            with open(csv_path, 'r') as f:
                reader = csv_module.DictReader(f)
                for row in reader:
                    functions.append(row)

            if not functions:
                messagebox.showerror("No Data", "CSV file contains no data.")
                return

            # Store data for reference
            self.prof_current_csv_path = csv_path

            # Get filter settings
            top_n = self.prof_top_n_var.get()

            # Sort by cumulative time (or self time if cumulative not available)
            if 'Cumulative_Time_s' in functions[0]:
                functions.sort(key=lambda x: float(x.get('Cumulative_Time_s', 0)), reverse=True)
                time_key = 'Cumulative_Time_s'
                time_label = 'Cumulative Time'
            elif 'Self_Time_s' in functions[0]:
                functions.sort(key=lambda x: float(x.get('Self_Time_s', 0)), reverse=True)
                time_key = 'Self_Time_s'
                time_label = 'Self Time'
            elif 'Estimated_Time_s' in functions[0]:
                functions.sort(key=lambda x: float(x.get('Estimated_Time_s', 0)), reverse=True)
                time_key = 'Estimated_Time_s'
                time_label = 'Estimated Time'
            else:
                messagebox.showerror("Format Error", "CSV does not contain recognizable time columns.")
                return

            # Take top N
            top_functions = functions[:top_n]

            # Extract function names and times
            function_names = []
            times = []

            for func in top_functions:
                func_name = func.get('Function', 'Unknown')
                time_val = float(func.get(time_key, 0))
                percentage = float(func.get('Percentage', 0))
                calls = int(func.get('Calls', 0))

                # Clean up function name
                display_name = func_name
                if len(display_name) > 60:
                    display_name = display_name[:57] + '...'

                # Add metadata
                if calls > 0:
                    display_name = f"{display_name} ({percentage:.1f}%, {calls} calls)"
                else:
                    display_name = f"{display_name} ({percentage:.1f}%)"

                function_names.append(display_name)
                times.append(time_val)

            # Clear previous plot
            self.prof_ax.clear()

            # Create bar chart
            import numpy as np
            y_pos = np.arange(len(function_names))

            self.prof_ax.barh(y_pos, times, align='center', color='steelblue')
            self.prof_ax.set_yticks(y_pos)
            self.prof_ax.set_yticklabels(function_names, fontsize=8)
            self.prof_ax.invert_yaxis()  # Top function at the top
            self.prof_ax.set_xlabel(f'{time_label} (seconds)', fontsize=10)
            self.prof_ax.set_title(f'Top {top_n} Functions by {time_label}', fontsize=12, fontweight='bold')
            self.prof_ax.grid(axis='x', alpha=0.3)

            # Add value labels on bars
            for i, time in enumerate(times):
                self.prof_ax.text(time, i, f' {time:.4f}s', va='center', fontsize=8)

            self.prof_fig.tight_layout()
            self.prof_canvas.draw()

            self.prof_status_var.set(f"Plotted top {len(top_functions)} functions from CSV")

        except Exception as e:
            error_msg = f"Error plotting results: {str(e)}"
            messagebox.showerror("Plot Error", error_msg)
            print(error_msg)
            traceback.print_exc()

    def _prof_update_plot_filters(self):
        """Update plot when filters change (dynamic filtering)"""
        if self.prof_current_csv_path is not None and os.path.exists(self.prof_current_csv_path):
            # Re-plot with new filter settings
            self._prof_plot_csv(self.prof_current_csv_path)

    def _prof_show_table_from_csv(self):
        """Show profiling CSV data in a sortable table view"""
        # Ask user to select CSV file
        profiling_folder = os.path.join(workspace_dir, "tests", "profiling_data")

        csv_file = filedialog.askopenfilename(
            title="Select Profiling CSV for Table View",
            initialdir=profiling_folder if os.path.exists(profiling_folder) else workspace_dir,
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")]
        )

        if not csv_file:
            return

        try:
            # Load CSV data
            import csv as csv_module
            functions = []

            with open(csv_file, 'r') as f:
                reader = csv_module.DictReader(f)
                for row in reader:
                    functions.append(row)

            if not functions:
                messagebox.showerror("No Data", "CSV file contains no data.")
                return

            # Create new window for table
            table_window = tk.Toplevel(self.gui_state.master)
            filename = os.path.basename(csv_file)
            table_window.title(f"Profiling Data - {filename}")
            table_window.geometry("1400x750")

            # Add filename label at the top
            header_frame = ttk.Frame(table_window)
            header_frame.pack(fill=tk.X, padx=5, pady=5)
            ttk.Label(header_frame, text="File:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL, 'bold')).pack(side=tk.LEFT, padx=(0, 5))
            ttk.Label(header_frame, text=csv_file, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL)).pack(side=tk.LEFT)

            # Create frame for table and scrollbars
            frame = ttk.Frame(table_window)
            frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

            # Create Treeview with scrollbars
            tree_scroll_y = ttk.Scrollbar(frame, orient=tk.VERTICAL)
            tree_scroll_y.pack(side=tk.RIGHT, fill=tk.Y)

            tree_scroll_x = ttk.Scrollbar(frame, orient=tk.HORIZONTAL)
            tree_scroll_x.pack(side=tk.BOTTOM, fill=tk.X)

            # Get column names from first row
            columns = tuple(functions[0].keys())
            tree = ttk.Treeview(frame, columns=columns, show='headings',
                               yscrollcommand=tree_scroll_y.set,
                               xscrollcommand=tree_scroll_x.set)

            tree_scroll_y.config(command=tree.yview)
            tree_scroll_x.config(command=tree.xview)

            # Define headings and column widths
            for col in columns:
                tree.heading(col, text=col, command=lambda c=col: self._sort_table(tree, c, False))
                # Set width based on column name
                if 'Function' in col:
                    tree.column(col, width=500, anchor='w')
                elif 'Calls' in col or 'Instructions' in col:
                    tree.column(col, width=100, anchor='e')
                elif 'Time' in col:
                    tree.column(col, width=150, anchor='e')
                elif 'Percentage' in col:
                    tree.column(col, width=120, anchor='e')
                else:
                    tree.column(col, width=150, anchor='w')

            # Insert data
            for func in functions:
                tree.insert('', tk.END, values=tuple(func.values()))

            tree.pack(fill=tk.BOTH, expand=True)

            # Add info label
            info_text = f"Total functions: {len(functions)} | Click column headers to sort"
            info_label = ttk.Label(table_window, text=info_text, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL))
            info_label.pack(pady=5)

        except Exception as e:
            error_msg = f"Error showing table: {str(e)}"
            messagebox.showerror("Table Error", error_msg)
            traceback.print_exc()

    def _sort_table(self, tree, col, reverse):
        """Sort table by column"""
        # Get all items
        data_list = [(tree.set(item, col), item) for item in tree.get_children('')]

        # Determine if numeric or string sort
        try:
            # Try numeric sort
            data_list.sort(key=lambda x: float(x[0]) if x[0] else 0, reverse=not reverse)
        except ValueError:
            # Fall back to string sort
            data_list.sort(key=lambda x: x[0].lower() if x[0] else '', reverse=reverse)

        # Rearrange items
        for index, (val, item) in enumerate(data_list):
            tree.move(item, '', index)

        # Reverse sort next time
        tree.heading(col, command=lambda: self._sort_table(tree, col, not reverse))
