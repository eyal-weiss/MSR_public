"""
MSR Motion Planning GUI

A comprehensive GUI application for motion planning with the following features:
- Single Run Mode: Test specific scenarios with live preview and editing capabilities
- Visualize Results: Advanced visualization of CSV performance test results with line and bar plots
- Configuration Panel: Control logging, saving, heuristics, and solver options
- Scenario Management: Select, preview, edit, and save scenarios
- Integration: Launch Scenario Generator GUI for creating new scenarios

Author: MSR Lab
Dependencies: tkinter, matplotlib, pandas, numpy, threading
"""

import tkinter as tk
from tkinter import ttk, filedialog, messagebox, scrolledtext
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
import matplotlib.pyplot as plt
import threading
import json
import os
import sys
import copy
import subprocess
import tempfile
import traceback
import numpy as np
import time
from typing import Optional, Dict, Any

# Import external plotting scripts
from scripts.plotting.line_plot import generate_line_plot
from scripts.plotting.bar_plot import generate_bar_plot


# Get the directory of the workspace (parent of this script's directory)
workspace_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# Get the directory of this GUI script
gui_dir = os.path.dirname(os.path.abspath(__file__))

# Ensure workspace is in sys.path for module imports (needed for cpp_wrapper and msr_logger)
if workspace_dir not in sys.path:
    sys.path.insert(0, workspace_dir)

# Local imports - handle both relative and absolute imports
def _import_actions_msr():
    """Dynamically import Actions_MSR to avoid import issues"""
    try:
        from .Algorithms.Robots import Actions_MSR
        return Actions_MSR
    except ImportError:
        try:
            from Algorithms.Robots import Actions_MSR
            return Actions_MSR
        except ImportError:
            print("Warning: Could not import Actions_MSR")
            return None

def _import_load_json():
    """Dynamically import load_json_with_defaults to avoid import issues"""
    try:
        from .InputFileHandler import load_json_with_defaults
        return load_json_with_defaults
    except ImportError:
        try:
            from InputFileHandler import load_json_with_defaults
            return load_json_with_defaults
        except ImportError:
            print("Warning: Could not import load_json_with_defaults")
            return None

# Initialize global variables
try:
    # Try importing what we can at startup
    load_json_with_defaults = _import_load_json()
    Actions_MSR = _import_actions_msr()
    MP = None
except Exception as e:
    print(f"Startup import warning: {e}")
    load_json_with_defaults = None
    Actions_MSR = None
    MP = None

import numpy as np

# =============================================================================
# FONT SIZE CONFIGURATION
# =============================================================================
# Adjust these constants to change font sizes throughout the entire GUI
#
# INSTRUCTIONS:
# For SMALLER fonts (compact display):
#   FONT_SIZE_SMALL = 8, FONT_SIZE_NORMAL = 9, FONT_SIZE_MEDIUM = 10, etc.
# For LARGER fonts (accessibility/high DPI):
#   FONT_SIZE_SMALL = 12, FONT_SIZE_NORMAL = 14, FONT_SIZE_MEDIUM = 16, etc.
# FONT FAMILIES can also be changed: "Arial", "Helvetica", "Segoe UI", "Ubuntu", etc.

FONT_SIZE_SMALL = 10        # Small text, secondary information
FONT_SIZE_NORMAL = 11       # Normal text, buttons, labels
FONT_SIZE_MEDIUM = 12       # Important text, headings
FONT_SIZE_LARGE = 14        # Large text, output areas
FONT_SIZE_TITLE = 16        # Titles and main headings

# Font families
FONT_FAMILY_DEFAULT = "Segoe"     # Default font family
FONT_FAMILY_MONOSPACE = "Consolas" # Monospace font for code/JSON editing

# =============================================================================

# =============================================================================
# CONTEXT MENU FOR COPY/PASTE
# =============================================================================

class TextContextMenu:
    """
    Adds right-click context menu with copy/paste/select all functionality
    to text widgets (Entry, Text, ScrolledText, etc.)
    """

    def __init__(self, widget):
        """
        Initialize context menu for a widget

        Args:
            widget: The text widget to add context menu to
        """
        self.widget = widget
        self.menu = tk.Menu(widget, tearoff=0)

        # Add menu items
        self.menu.add_command(label="Cut", command=self.cut, accelerator="Ctrl+X")
        self.menu.add_command(label="Copy", command=self.copy, accelerator="Ctrl+C")
        self.menu.add_command(label="Paste", command=self.paste, accelerator="Ctrl+V")
        self.menu.add_separator()
        self.menu.add_command(label="Select All", command=self.select_all, accelerator="Ctrl+A")

        # Bind right-click to show menu
        widget.bind("<Button-3>", self.show_menu)  # Right-click on Linux/Windows
        widget.bind("<Button-2>", self.show_menu)  # Right-click on macOS

        # Bind keyboard shortcuts
        widget.bind("<Control-a>", lambda e: self.select_all())
        widget.bind("<Control-A>", lambda e: self.select_all())

    def show_menu(self, event):
        """Show the context menu at cursor position"""
        try:
            # Update menu state based on widget state
            state = self.widget.cget('state')
            if state == 'disabled':
                return

            # Check if there's a selection for copy/cut
            has_selection = False
            try:
                if isinstance(self.widget, scrolledtext.ScrolledText) or isinstance(self.widget, tk.Text):
                    has_selection = bool(self.widget.tag_ranges("sel"))
                elif isinstance(self.widget, ttk.Entry) or isinstance(self.widget, tk.Entry):
                    has_selection = self.widget.selection_present()
            except:
                pass

            # Enable/disable cut and copy based on selection
            if has_selection:
                self.menu.entryconfig("Cut", state="normal")
                self.menu.entryconfig("Copy", state="normal")
            else:
                self.menu.entryconfig("Cut", state="disabled")
                self.menu.entryconfig("Copy", state="disabled")

            # Check if clipboard has content for paste
            try:
                self.widget.clipboard_get()
                self.menu.entryconfig("Paste", state="normal")
            except:
                self.menu.entryconfig("Paste", state="disabled")

            # Show menu at click position
            self.menu.tk_popup(event.x_root, event.y_root)
        finally:
            self.menu.grab_release()

    def cut(self):
        """Cut selected text"""
        try:
            self.copy()
            if isinstance(self.widget, scrolledtext.ScrolledText) or isinstance(self.widget, tk.Text):
                self.widget.delete("sel.first", "sel.last")
            elif isinstance(self.widget, ttk.Entry) or isinstance(self.widget, tk.Entry):
                self.widget.delete(tk.SEL_FIRST, tk.SEL_LAST)
        except:
            pass

    def copy(self):
        """Copy selected text to clipboard"""
        try:
            if isinstance(self.widget, scrolledtext.ScrolledText) or isinstance(self.widget, tk.Text):
                text = self.widget.get("sel.first", "sel.last")
            elif isinstance(self.widget, ttk.Entry) or isinstance(self.widget, tk.Entry):
                text = self.widget.selection_get()
            else:
                return

            self.widget.clipboard_clear()
            self.widget.clipboard_append(text)
        except:
            pass

    def paste(self):
        """Paste text from clipboard"""
        try:
            text = self.widget.clipboard_get()

            if isinstance(self.widget, scrolledtext.ScrolledText) or isinstance(self.widget, tk.Text):
                # Delete selection if exists
                try:
                    self.widget.delete("sel.first", "sel.last")
                except:
                    pass
                self.widget.insert(tk.INSERT, text)
            elif isinstance(self.widget, ttk.Entry) or isinstance(self.widget, tk.Entry):
                # Delete selection if exists
                try:
                    self.widget.delete(tk.SEL_FIRST, tk.SEL_LAST)
                except:
                    pass
                self.widget.insert(tk.INSERT, text)
        except:
            pass

    def select_all(self):
        """Select all text in widget"""
        try:
            if isinstance(self.widget, scrolledtext.ScrolledText) or isinstance(self.widget, tk.Text):
                self.widget.tag_add("sel", "1.0", "end")
            elif isinstance(self.widget, ttk.Entry) or isinstance(self.widget, tk.Entry):
                self.widget.select_range(0, tk.END)
                self.widget.icursor(tk.END)
        except:
            pass


def add_context_menu(widget):
    """
    Convenience function to add context menu to a widget

    Args:
        widget: The text widget to add context menu to

    Returns:
        TextContextMenu instance
    """
    return TextContextMenu(widget)


# =============================================================================

def _import_motion_planner():
    """Dynamically import MotionPlanningManager to avoid circular import issues"""
    global MP
    if MP is not None:
        return MP

    try:
        # Try relative import first
        from .Algorithms.MotionPlanningManager import MotionPlanningManager as MP_class
        MP = MP_class
        return MP
    except ImportError:
        try:
            # Try absolute import
            from Algorithms.MotionPlanningManager import MotionPlanningManager as MP_class
            MP = MP_class
            return MP
        except ImportError:
            # Final attempt - add current directory to sys.path
            import sys
            current_dir = os.path.dirname(os.path.abspath(__file__))
            if current_dir not in sys.path:
                sys.path.insert(0, current_dir)
            try:
                from Algorithms.MotionPlanningManager import MotionPlanningManager as MP_class
                MP = MP_class
                return MP
            except ImportError as e:
                print(f"Failed to import MotionPlanningManager: {e}")
                return None


def _get_actions_msr():
    """Get Actions_MSR, re-importing if necessary"""
    global Actions_MSR
    if Actions_MSR is None:
        Actions_MSR = _import_actions_msr()
    return Actions_MSR


def _get_load_json():
    """Get load_json_with_defaults, re-importing if necessary"""
    global load_json_with_defaults
    if load_json_with_defaults is None:
        load_json_with_defaults = _import_load_json()
    return load_json_with_defaults


def _find_available_terminal():
    """
    Find an available terminal emulator for the current platform.

    Returns:
        tuple: (terminal_command_list, terminal_name) or (None, None) if none found

    Terminal preference order:
    - macOS: Terminal.app (always available)
    - Linux: gnome-terminal > xterm > konsole > xfce4-terminal
    """
    import shutil

    if sys.platform == 'darwin':  # macOS
        # Terminal.app is always available on macOS
        return ('osascript', 'Terminal.app')

    else:  # Linux and other Unix-like systems
        # Try terminals in order of preference
        # xterm first to avoid gnome-terminal library conflicts
        terminals = [
            ('xterm', 'XTerm'),                     # Widely available, no library conflicts
            ('konsole', 'Konsole'),                 # KDE
            ('xfce4-terminal', 'XFCE Terminal'),    # XFCE
            ('gnome-terminal', 'GNOME Terminal'),  # Last due to snap library conflicts
        ]

        for cmd, name in terminals:
            if shutil.which(cmd):
                return (cmd, name)

        return (None, None)


class MSRMotionPlanningGUI:
    """
    Main GUI class for MSR Motion Planning GUI

    Features:
    - Tabbed interface with Single Run and Visualize Results modes
    - Scenario selection with live preview
    - JSON scenario editing with syntax highlighting
    - Configuration panel for run parameters
    - Advanced CSV visualization with line and bar plots
    - Integration with Scenario Generator GUI
    """

    def __init__(self, master: tk.Tk):
        """Initialize the main GUI window and components"""
        self.master = master
        self.master.title("MSR Motion Planning GUI")
        self.master.geometry("1400x900")

        # Set scenarios folder to workspace_root/Scenarios (using workspace_dir defined at module level)
        self.scenarios_folder = os.path.join(workspace_dir, "Scenarios")

        # Config file for saving GUI settings
        self.config_file = os.path.join(workspace_dir, ".gui_config.json")

        # Config options file (in parent folder)
        self.config_options_file = os.path.join(workspace_dir, "Motion_Planning_Parameters.json")

        # Load available options from JSON file
        self._load_config_options()

        # Setup GUI
        self._setup_gui()

        # Load initial state
        self._load_initial_scenarios()
        self._load_gui_config()

        # Defer context menu application to after GUI is visible (improves startup time)
        self.master.after(200, self._apply_context_menus_globally)

    def _apply_context_menus_globally(self):
        """Apply right-click context menus to all text widgets in the GUI"""
        def add_menu_to_children(widget):
            """Recursively add context menus to all text widgets"""
            # Add context menu to text-editable widgets
            if isinstance(widget, (ttk.Entry, tk.Entry, tk.Text, scrolledtext.ScrolledText)):
                try:
                    add_context_menu(widget)
                except:
                    pass  # Silently skip if widget doesn't support it

            # Recursively process children
            try:
                for child in widget.winfo_children():
                    add_menu_to_children(child)
            except:
                pass

        # Start from the root window
        add_menu_to_children(self.master)

    def _setup_gui(self):
        """Setup the main GUI layout with tabs and panels"""
        # Import GUIState and tab classes
        from python_code.GUI_Code.gui_state import GUIState
        from python_code.GUI_Code import (
            SingleRunTab, ScenarioGeneratorTab, BatchGeneratorTab,
            BatchRunTab, StateVisualizationTab, VisualizeResultsTab, ProfilingTab
        )

        # Create GUIState
        self.gui_state = GUIState(self.master, self.scenarios_folder, self.config_options)

        # Setup toolbar
        self._setup_toolbar()

        # Create main layout
        main_paned = ttk.PanedWindow(self.master, orient=tk.HORIZONTAL)
        main_paned.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Left panel - preview
        self.left_frame = ttk.Frame(main_paned)
        main_paned.add(self.left_frame, weight=3)

        # Right panel - tabs
        self.right_frame = ttk.Frame(main_paned, width=500)
        main_paned.add(self.right_frame, weight=1)

        # Setup preview panel
        self._setup_preview_panel()

        # Create notebook for tabs
        self.notebook = ttk.Notebook(self.right_frame)
        self.notebook.pack(fill=tk.BOTH, expand=True)

        # Create tab instances and add them
        single_run = SingleRunTab(self.notebook, self.gui_state)
        self.notebook.add(single_run.setup(), text="Single Run")

        scenario_gen = ScenarioGeneratorTab(self.notebook, self.gui_state)
        self.notebook.add(scenario_gen.setup(), text="Scenario Generator")

        batch_gen = BatchGeneratorTab(self.notebook, self.gui_state)
        self.notebook.add(batch_gen.setup(), text="Batch Generator")

        batch_run = BatchRunTab(self.notebook, self.gui_state)
        self.notebook.add(batch_run.setup(), text="Batch Run")

        state_viz = StateVisualizationTab(self.notebook, self.gui_state)
        self.notebook.add(state_viz.setup(), text="State Visualization")

        viz_results = VisualizeResultsTab(self.notebook, self.gui_state)
        self.notebook.add(viz_results.setup(), text="Visualize Results")

        profiling = ProfilingTab(self.notebook, self.gui_state)
        self.notebook.add(profiling.setup(), text="Profiling")

        # Bind tab change event
        self.notebook.bind("<<NotebookTabChanged>>", self._on_tab_changed)

        # Set initial sash position after a short delay to allow widgets to render
        # Position sash to give plot area more space, control panel gets ~550px
        self.master.after(100, lambda: main_paned.sashpos(0, 850))

    def _setup_toolbar(self):
        """Setup toolbar at the top of the GUI with global action buttons"""
        toolbar_frame = ttk.Frame(self.master, relief=tk.RAISED, borderwidth=1)
        toolbar_frame.pack(side=tk.TOP, fill=tk.X, padx=2, pady=2)

        # Add Compile C++ button
        compile_btn = ttk.Button(
            toolbar_frame,
            text="Compile C++",
            command=self.compile_cpp,
            width=15
        )
        compile_btn.pack(side=tk.LEFT, padx=5, pady=2)

        # Add Open Scenarios Folder button
        open_scenarios_btn = ttk.Button(
            toolbar_frame,
            text="Open Scenarios",
            command=self.open_scenarios_folder,
            width=15
        )
        open_scenarios_btn.pack(side=tk.LEFT, padx=5, pady=2)

        # Add Update Scenarios button
        update_scenarios_btn = ttk.Button(
            toolbar_frame,
            text="Update Scenarios",
            command=self.update_scenario_parameters,
            width=17
        )
        update_scenarios_btn.pack(side=tk.LEFT, padx=5, pady=2)

        # Add Close All Figures button
        close_figures_btn = ttk.Button(
            toolbar_frame,
            text="Close All Figures",
            command=self.close_all_external_figures,
            width=15
        )
        close_figures_btn.pack(side=tk.LEFT, padx=5, pady=2)

        # Status label for compilation feedback
        self.toolbar_status_label = ttk.Label(
            toolbar_frame,
            text="",
            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL)
        )
        self.toolbar_status_label.pack(side=tk.LEFT, padx=10)

    def close_all_external_figures(self):
        """
        Close all external figure windows (Toplevel windows) except the main GUI.

        This closes plot windows created by the Visualize Results tab without
        affecting the main application window.
        """
        closed_count = 0
        # Get all children of the root window
        for child in self.master.winfo_children():
            # Check if it's a Toplevel window (external figure)
            if isinstance(child, tk.Toplevel):
                child.destroy()
                closed_count += 1

        # Update status label
        if closed_count > 0:
            self.toolbar_status_label.config(
                text=f"Closed {closed_count} figure(s)",
                foreground="green"
            )
        else:
            self.toolbar_status_label.config(
                text="No figures to close",
                foreground="gray"
            )

    def compile_cpp(self):
        """
        Compile the C++ code (main.cpp and library, excluding tests)

        This method calls the compilation script and provides feedback to the user.
        Can be called from the toolbar button or programmatically from other parts of the GUI.

        Returns:
            bool: True if compilation succeeded, False otherwise
        """
        # Path to the compilation script (now in workspace root)
        compile_script = os.path.join(workspace_dir, "compile_cpp.sh")

        # Check if script exists
        if not os.path.exists(compile_script):
            error_msg = f"Compilation script not found at: {compile_script}"
            messagebox.showerror("Compilation Error", error_msg)
            self.toolbar_status_label.config(text="Script not found", foreground="red")
            return False

        # Update status
        self.toolbar_status_label.config(text="Compiling...", foreground="blue")
        self.master.update_idletasks()

        # Run compilation in a separate thread to avoid blocking the GUI
        def run_compilation():
            try:
                # Run the compilation script
                result = subprocess.run(
                    [compile_script],
                    capture_output=True,
                    text=True,
                    cwd=workspace_dir
                )

                # Check result
                if result.returncode == 0:
                    # Success
                    self.master.after(0, lambda: self._compilation_success(result.stdout))
                else:
                    # Failure
                    self.master.after(0, lambda: self._compilation_failure(result.stderr))

            except Exception as e:
                error_msg = f"Exception during compilation: {str(e)}"
                self.master.after(0, lambda: self._compilation_failure(error_msg))

        # Start compilation thread
        compile_thread = threading.Thread(target=run_compilation, daemon=True)
        compile_thread.start()

        return True  # Return True to indicate compilation was started

    def _compilation_success(self, output: str):
        """Handle successful compilation"""
        self.toolbar_status_label.config(text="Compiled successfully", foreground="green")
        messagebox.showinfo(
            "Compilation Success",
            "C++ code compiled successfully!\n\nLibrary: libmsr_cpp.a\nExecutable: msr_main"
        )
        print("=== Compilation Output ===")
        print(output)
        print("==========================")

    def _compilation_failure(self, error_output: str):
        """Handle compilation failure"""
        self.toolbar_status_label.config(text="Compilation failed", foreground="red")
        messagebox.showerror(
            "Compilation Failed",
            f"C++ compilation failed. Check the console for details.\n\nError:\n{error_output[:500]}"
        )
        print("=== Compilation Error ===")
        print(error_output)
        print("=========================")

    def open_scenarios_folder(self):
        """Open the Scenarios folder in the system file manager"""
        scenarios_path = os.path.join(workspace_dir, "Scenarios")

        # Check if Scenarios folder exists
        if not os.path.exists(scenarios_path):
            messagebox.showerror(
                "Folder Not Found",
                f"Scenarios folder not found at:\n{scenarios_path}"
            )
            return

        # Open folder using platform-specific command
        try:
            import platform
            system = platform.system()

            if system == "Darwin":  # macOS
                subprocess.run(["open", scenarios_path], check=True)
            elif system == "Linux":
                subprocess.run(["xdg-open", scenarios_path], check=True)
            elif system == "Windows":
                subprocess.run(["explorer", scenarios_path], check=True)
            else:
                messagebox.showwarning(
                    "Unsupported Platform",
                    f"Cannot automatically open folder on {system}.\n\nPath: {scenarios_path}"
                )

        except Exception as e:
            messagebox.showerror(
                "Error Opening Folder",
                f"Failed to open scenarios folder:\n{e}"
            )

    def update_scenario_parameters(self):
        """Run the script to update all scenario files with latest parameters"""
        script_path = os.path.join(workspace_dir, "scripts", "update_scenario_parameters.sh")

        # Check if script exists
        if not os.path.exists(script_path):
            messagebox.showerror(
                "Script Not Found",
                f"Update script not found at:\n{script_path}"
            )
            return

        # Ask user to select the folder to update
        default_folder = os.path.join(workspace_dir, "Scenarios")
        selected_folder = filedialog.askdirectory(
            title="Select Folder to Update",
            initialdir=default_folder,
            mustexist=True
        )

        # User canceled
        if not selected_folder:
            return

        # Confirm with user
        result = messagebox.askyesno(
            "Update Scenarios",
            f"This will update all scenario files in:\n{selected_folder}\n\n"
            "with the latest parameters from Motion_Planning_Parameters.json.\n\n"
            "A backup will be created before making changes.\n\n"
            "Do you want to continue?",
            icon='question'
        )

        if not result:
            return

        # Update status
        self.toolbar_status_label.config(text="Updating scenarios...", foreground="blue")
        self.master.update()

        # Run the script in a terminal or subprocess
        try:
            # Check if we have a terminal available
            terminal_cmd, terminal_name = _find_available_terminal()

            if terminal_cmd:
                # Run in terminal so user can see output
                if sys.platform == 'darwin':  # macOS
                    # Use osascript to run Terminal.app
                    apple_script = f'''
                    tell application "Terminal"
                        activate
                        do script "cd '{workspace_dir}' && bash '{script_path}' '{selected_folder}'; echo ''; echo 'Press any key to close...'; read -n 1"
                    end tell
                    '''
                    subprocess.Popen(['osascript', '-e', apple_script])
                else:  # Linux
                    if terminal_cmd == 'xterm':
                        subprocess.Popen([
                            'xterm', '-hold', '-e',
                            f"cd '{workspace_dir}' && bash '{script_path}' '{selected_folder}'"
                        ])
                    elif terminal_cmd == 'gnome-terminal':
                        subprocess.Popen([
                            'gnome-terminal', '--', 'bash', '-c',
                            f"cd '{workspace_dir}' && bash '{script_path}' '{selected_folder}'; echo ''; echo 'Press Enter to close...'; read"
                        ])
                    elif terminal_cmd == 'konsole':
                        subprocess.Popen([
                            'konsole', '--hold', '-e', 'bash', '-c',
                            f"cd '{workspace_dir}' && bash '{script_path}' '{selected_folder}'"
                        ])
                    elif terminal_cmd == 'xfce4-terminal':
                        subprocess.Popen([
                            'xfce4-terminal', '--hold', '-e',
                            f"bash -c 'cd \"{workspace_dir}\" && bash \"{script_path}\" \"{selected_folder}\"'"
                        ])

                self.toolbar_status_label.config(text="Update script launched", foreground="green")

                # Refresh scenarios after a delay
                self.master.after(2000, self._refresh_scenarios)

            else:
                # No terminal available, run silently
                result = subprocess.run(
                    ['bash', script_path, selected_folder],
                    cwd=workspace_dir,
                    capture_output=True,
                    text=True
                )

                if result.returncode == 0:
                    self.toolbar_status_label.config(text="Scenarios updated", foreground="green")
                    messagebox.showinfo(
                        "Update Complete",
                        f"Scenario files have been updated.\n\n{result.stdout}"
                    )
                    self._refresh_scenarios()
                else:
                    self.toolbar_status_label.config(text="Update failed", foreground="red")
                    messagebox.showerror(
                        "Update Failed",
                        f"Failed to update scenarios:\n\n{result.stderr}"
                    )

        except Exception as e:
            self.toolbar_status_label.config(text="Update failed", foreground="red")
            messagebox.showerror(
                "Error",
                f"Failed to run update script:\n{e}"
            )

    def _setup_preview_panel(self):
        """Setup the scenario preview panel with matplotlib canvas"""
        preview_label = ttk.Label(self.left_frame, text="Scenario Preview", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_TITLE, "bold"))
        preview_label.pack(pady=(0, 5))

        # Matplotlib figure for scenario visualization
        # Use smaller DPI initially for faster startup
        self.figure = Figure(figsize=(12, 6), dpi=80)
        self.canvas = FigureCanvasTkAgg(self.figure, master=self.left_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Add matplotlib navigation toolbar for pan/zoom
        self.toolbar = NavigationToolbar2Tk(self.canvas, self.left_frame)
        self.toolbar.update()
        self.toolbar.pack(side=tk.BOTTOM, fill=tk.X)

        self.ax = self.figure.add_subplot(111)
        self.ax.set_title("Select a scenario to preview")
        self.ax.grid(True, alpha=0.3)
        # Defer the initial draw to improve startup time
        self.master.after(100, lambda: self.canvas.draw())

        # Store original key press handler
        self._mpl_key_press_handler_id = None

        # Add a key press filter to prevent matplotlib from capturing keys when typing
        self.canvas.mpl_connect('key_press_event', self._on_canvas_key_press)

        # Save buttons for scenario preview
        save_buttons_frame = ttk.Frame(self.left_frame)
        save_buttons_frame.pack(fill=tk.X, pady=5)

        ttk.Button(save_buttons_frame, text="Save as PNG", command=self._save_scenario_preview_png).pack(side=tk.LEFT, padx=5)
        ttk.Button(save_buttons_frame, text="Save as SVG", command=self._save_scenario_preview_svg).pack(side=tk.LEFT, padx=5)

        # Integration note
        integration_label = ttk.Label(
            self.left_frame,
            text="Switch to 'Scenario Generator' tab to create scenarios interactively here",
            font=(FONT_FAMILY_DEFAULT, FONT_SIZE_MEDIUM),
            foreground="blue"
        )
        integration_label.pack(pady=5)

        # Store references in GUIState for tab access
        self.gui_state.canvas = self.canvas
        self.gui_state.ax = self.ax
        self.gui_state.figure = self.figure

    def _on_canvas_key_press(self, event):
        """Filter matplotlib key press events - block if a text widget has focus"""
        # Get the currently focused widget
        focused_widget = self.master.focus_get()

        # Check if the focused widget is a text entry widget
        if focused_widget and isinstance(focused_widget, (tk.Entry, tk.Text, ttk.Entry, scrolledtext.ScrolledText)):
            # Block the event by not processing it
            return

        # Allow the event to propagate for other cases
        # (matplotlib will handle it normally)

    def _save_scenario_preview_png(self):
        """Save the scenario preview as PNG"""
        from tkinter import filedialog

        filename = filedialog.asksaveasfilename(
            title="Save Scenario Preview as PNG",
            defaultextension=".png",
            initialfile="scenario_preview.png",
            filetypes=[("PNG files", "*.png"), ("All files", "*.*")]
        )

        if filename:
            try:
                self.figure.savefig(filename, format='png', dpi=300, bbox_inches='tight')
                messagebox.showinfo("Success", f"Scenario preview saved to:\n{filename}")
            except Exception as e:
                messagebox.showerror("Save Error", f"Failed to save scenario preview:\n{str(e)}")

    def _save_scenario_preview_svg(self):
        """Save the scenario preview as SVG"""
        from tkinter import filedialog

        filename = filedialog.asksaveasfilename(
            title="Save Scenario Preview as SVG",
            defaultextension=".svg",
            initialfile="scenario_preview.svg",
            filetypes=[("SVG files", "*.svg"), ("All files", "*.*")]
        )

        if filename:
            try:
                self.figure.savefig(filename, format='svg', dpi=300, bbox_inches='tight')
                messagebox.showinfo("Success", f"Scenario preview saved to:\n{filename}")
            except Exception as e:
                messagebox.showerror("Save Error", f"Failed to save scenario preview:\n{str(e)}")

    def _on_tab_changed(self, event=None):
        """Handle tab change events - save current tab index to config"""
        # Save the current tab index to config
        self._save_gui_config()

    def _load_initial_scenarios(self):
        """Load scenarios from the default scenarios folder"""
        # Scenarios will be loaded by the SingleRunTab
        pass

    def _refresh_scenarios(self):
        """Refresh the scenarios list - delegated to SingleRunTab if it has the listbox"""
        if hasattr(self.gui_state, 'scenario_listbox') and self.gui_state.scenario_listbox:
            # Import the refresh method from single run tab
            from python_code.GUI_Code.single_run_tab import SingleRunTab
            # This will be handled by the tab itself
            pass

    def _load_config_options(self):
        """Load configuration options and default values from JSON file"""
        try:
            if os.path.exists(self.config_options_file):
                with open(self.config_options_file, 'r') as f:
                    config_options = json.load(f)

                # Extract options from run_configuration section
                run_config = config_options.get("run_configuration", {})

                self.available_planners = run_config.get("planner", {}).get("options", ["Astar", "MHAstar"])
                self.available_heuristics = run_config.get("heuristic", {}).get("options", ["Euclidean", "MSRPoint", "Arc", "Potential"])
                self.available_log_levels = run_config.get("log_level", {}).get("options", ["DEBUG", "INFO", "WARNING", "ERROR"])
                self.available_robot_types = run_config.get("robot_type", {}).get("options", ["MSR_Kinematic_Model", "MSR_Dynamic_Model", "PointRobot"])

                # Extract default values from default_values section
                default_vals = config_options.get("default_values", {})
                run_params_defaults = default_vals.get("run_parameters", {})
                robot_defaults = default_vals.get("robot", {})

                # Store default values for initialization
                self.default_planner = run_config.get("planner", {}).get("default", run_params_defaults.get("planner", "Astar"))
                self.default_heuristic = run_config.get("heuristic", {}).get("default", run_params_defaults.get("Astar_heuristic", "Euclidean"))
                self.default_weight = run_config.get("weight", {}).get("default", run_params_defaults.get("Astar_weight", 1.0))
                self.default_log_level = run_config.get("log_level", {}).get("default", run_params_defaults.get("logging_level", "INFO"))
                self.default_robot_type = run_config.get("robot_type", {}).get("default", robot_defaults.get("type", "MSR_Kinematic_Model"))
                self.default_scale = robot_defaults.get("scale", 1.0)
                self.default_save_path = run_params_defaults.get("save_path", True)
                self.default_save_animation = run_params_defaults.get("save_animation", True)
                self.default_use_cpp = run_params_defaults.get("use_cpp", False)
                self.default_compile_cpp = run_params_defaults.get("compile_cpp", False)
                self.default_use_dynamic_model = robot_defaults.get("use_dynamic_model", False)
                self.default_use_roadmap = run_params_defaults.get("use_roadmap", False)
                self.default_visualize_roadmap = run_params_defaults.get("visualize_roadmap", True)

                # Store full config for potential future use
                self.config_options = config_options
            else:
                # Fallback to hardcoded defaults if file not found
                self._set_fallback_defaults()
                print(f"Warning: Config options file not found at {self.config_options_file}, using defaults")
        except Exception as e:
            # Fallback to hardcoded defaults on error
            self._set_fallback_defaults()
            print(f"Warning: Could not load config options: {e}")

    def _set_fallback_defaults(self):
        """Set fallback default values when config file is not available"""
        self.available_planners = ["Astar", "MHAstar"]
        self.available_heuristics = ["Euclidean", "MSRPoint", "Arc", "Potential"]
        self.available_log_levels = ["DEBUG", "INFO", "WARNING", "ERROR"]
        self.available_robot_types = ["MSR_Kinematic_Model", "MSR_Dynamic_Model", "PointRobot"]
        self.config_options = {}

        # Set default values
        self.default_planner = "Astar"
        self.default_heuristic = "Euclidean"
        self.default_weight = 1.0
        self.default_log_level = "INFO"
        self.default_robot_type = "MSR_Kinematic_Model"
        self.default_scale = 1.0
        self.default_save_path = True
        self.default_save_animation = True
        self.default_use_cpp = False
        self.default_compile_cpp = False
        self.default_use_dynamic_model = False
        self.default_use_roadmap = False
        self.default_visualize_roadmap = True

    def _load_gui_config(self):
        """Load GUI configuration from config file"""
        try:
            if os.path.exists(self.config_file):
                with open(self.config_file, 'r') as f:
                    config = json.load(f)

                # Load and restore last active tab
                if 'last_tab_index' in config and hasattr(self, 'notebook'):
                    last_tab = config['last_tab_index']
                    # Validate tab index is within valid range
                    if 0 <= last_tab < self.notebook.index('end'):
                        self.notebook.select(last_tab)
        except Exception as e:
            print(f"Warning: Could not load GUI config: {e}")

    def _save_gui_config(self):
        """Save GUI configuration to config file"""
        try:
            config = {}

            # Load existing config first
            if os.path.exists(self.config_file):
                try:
                    with open(self.config_file, 'r') as f:
                        config = json.load(f)
                except:
                    pass

            # Save current tab index
            if hasattr(self, 'notebook'):
                try:
                    current_tab = self.notebook.index(self.notebook.select())
                    config['last_tab_index'] = current_tab
                except:
                    pass  # Ignore errors if notebook isn't ready

            # Write config file
            with open(self.config_file, 'w') as f:
                json.dump(config, f, indent=2)
        except Exception as e:
            print(f"Warning: Could not save GUI config: {e}")


def main():
    """Main entry point for the GUI application"""
    root = tk.Tk()

    # Configure default fonts for tk widgets
    root.option_add("*Font", f"{FONT_FAMILY_DEFAULT} {FONT_SIZE_NORMAL}")
    root.option_add("*Listbox.Font", f"{FONT_FAMILY_DEFAULT} {FONT_SIZE_NORMAL}")
    root.option_add("*Text.Font", f"{FONT_FAMILY_DEFAULT} {FONT_SIZE_NORMAL}")

    # Configure the application
    root.title("MSR Motion Planning GUI")

    # Maximize window (platform-specific)
    try:
        if hasattr(root, 'state'):
            root.state('zoomed')  # Windows
        else:
            root.attributes('-zoomed', True)  # Linux
    except tk.TclError:
        # Fallback to manual sizing
        root.geometry("1400x900")

    # Set up styling
    style = ttk.Style()
    if "winnative" in style.theme_names():
        style.theme_use("winnative")

    # Configure larger fonts for all ttk widgets
    style.configure("TLabel", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
    style.configure("TButton", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
    style.configure("TCheckbutton", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
    style.configure("TRadiobutton", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
    style.configure("TEntry", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
    style.configure("TCombobox", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
    style.configure("TLabelFrame.Label", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_MEDIUM, "bold"))
    style.configure("TNotebook.Tab", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))

    # Configure accent button with larger font
    style.configure("Accent.TButton", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_MEDIUM, "bold"))

    # Create the main GUI
    MSRMotionPlanningGUI(root)

    # Bring window to front
    root.lift()
    root.focus_force()
    root.attributes('-topmost', True)
    root.after_idle(root.attributes, '-topmost', False)

    # Start the GUI event loop
    root.mainloop()


if __name__ == "__main__":
    main()
