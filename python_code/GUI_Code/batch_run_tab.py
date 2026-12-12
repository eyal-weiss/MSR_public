"""
Batch Run Tab for MSR Motion Planning GUI

This module contains the BatchRunTab class which provides batch execution
of motion planning scenarios across multiple folders.

Features:
- Multi-folder selection for batch processing
- Random seed averaging support
- Animation generation option
- External terminal execution
- Automatic progress tracking and resume (per-folder .batch_progress.json)
"""

import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import os
import sys
import threading
import subprocess
import tempfile
import json
from datetime import datetime

from .gui_utilities import (
    FONT_SIZE_SMALL, FONT_SIZE_NORMAL, FONT_FAMILY_DEFAULT,
    add_context_menu, find_available_terminal
)


class BatchRunTab:
    """
    Batch Run tab for the Motion Planning GUI

    Features:
    - Select multiple folders containing JSON scenarios
    - Run scenarios sequentially with configurable seeds
    - Optional animation generation
    - Progress tracking and logging
    - External terminal execution for long-running tasks
    """

    def __init__(self, parent, gui_state):
        """
        Initialize the Batch Run tab

        Args:
            parent: Parent widget (typically a ttk.Notebook)
            gui_state: Shared GUI state object containing:
                - master: Root Tk window
                - scenarios_folder: Path to scenarios folder
                - br_output_text: Output text widget (optional)
                - br_status_label: Status label (optional)
                - br_progress_bar: Progress bar (optional)
        """
        self.parent = parent
        self.gui_state = gui_state

        # Tab-specific state variables
        self._init_state()

    def _init_state(self):
        """Initialize tab-specific state variables"""
        # UI references
        self.br_folders_listbox = None
        self.br_create_animation_var = None
        self.br_average_seeds_var = None
        self.br_seeds_var = None
        self.br_seeds_entry = None
        self.br_run_button = None
        self.br_stop_button = None
        self.br_status_var = None
        self.br_progress_var = None
        self.br_progress_bar = None
        self.br_log_text = None

        # Batch run state
        self.br_running = False
        self.br_stop_requested = False
        self.br_thread = None

    def setup(self):
        """
        Create and configure the tab UI

        Returns:
            ttk.Frame: The configured tab frame
        """
        self.frame = ttk.Frame(self.parent)

        # Build UI components
        self._setup_batch_run_tab()

        return self.frame

    def _setup_batch_run_tab(self):
        """Setup the batch run tab for running multiple scenarios sequentially"""

        # Folder Selection Section
        folder_frame = ttk.LabelFrame(self.frame, text="Folder Selection", padding=10)
        folder_frame.pack(fill=tk.X, padx=5, pady=5)

        # Multi-folder selection with listbox
        folder_list_frame = ttk.Frame(folder_frame)
        folder_list_frame.pack(fill=tk.BOTH, expand=True)

        ttk.Label(folder_list_frame, text="Selected Folders:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).pack(anchor=tk.W)

        # Listbox for selected folders
        listbox_scroll_frame = ttk.Frame(folder_list_frame)
        listbox_scroll_frame.pack(fill=tk.BOTH, expand=True, pady=(5, 0))

        self.br_folders_listbox = tk.Listbox(listbox_scroll_frame, height=6, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), selectmode=tk.EXTENDED)
        self.br_folders_listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        folders_scrollbar = ttk.Scrollbar(listbox_scroll_frame, orient=tk.VERTICAL, command=self.br_folders_listbox.yview)
        folders_scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.br_folders_listbox.config(yscrollcommand=folders_scrollbar.set)

        # Buttons for folder management
        folder_buttons_frame = ttk.Frame(folder_list_frame)
        folder_buttons_frame.pack(fill=tk.X, pady=(5, 0))

        ttk.Button(folder_buttons_frame, text="Add Folder(s)", command=self._br_add_folders).pack(side=tk.LEFT, padx=(0, 5))
        ttk.Button(folder_buttons_frame, text="Remove Selected", command=self._br_remove_folders).pack(side=tk.LEFT, padx=(0, 5))
        ttk.Button(folder_buttons_frame, text="Clear All", command=self._br_clear_folders).pack(side=tk.LEFT)

        # Populate with subfolders inside Scenarios/batch/
        default_batch_folder = os.path.join(self.gui_state.scenarios_folder, "batch")
        if os.path.exists(default_batch_folder):
            # Find all subdirectories inside batch folder
            subfolders = []
            for item in os.listdir(default_batch_folder):
                item_path = os.path.join(default_batch_folder, item)
                if os.path.isdir(item_path):
                    # Check if it contains JSON files (not result directories)
                    json_files = [f for f in os.listdir(item_path) if f.endswith('.json')]
                    if json_files:
                        subfolders.append(item_path)

            # Add subfolders to listbox
            for subfolder in sorted(subfolders):
                self.br_folders_listbox.insert(tk.END, subfolder)

        # Run Configuration Section
        config_frame = ttk.LabelFrame(self.frame, text="Run Configuration", padding=10)
        config_frame.pack(fill=tk.X, padx=5, pady=5)

        # Animation checkbox
        animation_frame = ttk.Frame(config_frame)
        animation_frame.pack(fill=tk.X, pady=(0, 5))

        self.br_create_animation_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(animation_frame, text="Create Animation (GIF)", variable=self.br_create_animation_var).pack(side=tk.LEFT)
        ttk.Label(animation_frame, text="(Saves GIF for each scenario)", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL), foreground="gray").pack(side=tk.LEFT, padx=(10, 0))

        # Random seed averaging checkbox
        seed_frame = ttk.Frame(config_frame)
        seed_frame.pack(fill=tk.X, pady=(0, 5))

        self.br_average_seeds_var = tk.BooleanVar(value=False)
        seed_checkbox = ttk.Checkbutton(seed_frame, text="Average Random Seeds", variable=self.br_average_seeds_var, command=self._br_toggle_seed_entry)
        seed_checkbox.pack(side=tk.LEFT)

        # Seed specification entry
        ttk.Label(seed_frame, text="Seeds:", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).pack(side=tk.LEFT, padx=(20, 5))
        self.br_seeds_var = tk.StringVar(value="[1:1:10]")
        self.br_seeds_entry = ttk.Entry(seed_frame, textvariable=self.br_seeds_var, width=20, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        self.br_seeds_entry.pack(side=tk.LEFT, padx=(0, 5))
        self.br_seeds_entry.config(state=tk.DISABLED)

        ttk.Label(seed_frame, text="(Format: [1:1:100] or [2,456,3345])", font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL), foreground="gray").pack(side=tk.LEFT)

        # Progress Tracking Info
        progress_info_frame = ttk.Frame(config_frame)
        progress_info_frame.pack(fill=tk.X, pady=(5, 0))

        ttk.Label(progress_info_frame, text="Progress tracking is automatic - each folder has its own .batch_progress.json file.",
                  font=(FONT_FAMILY_DEFAULT, FONT_SIZE_SMALL), foreground="gray").pack(side=tk.LEFT)
        ttk.Button(progress_info_frame, text="View Progress", command=self._br_view_progress).pack(side=tk.RIGHT)
        ttk.Button(progress_info_frame, text="Reset Progress", command=self._br_reset_progress).pack(side=tk.RIGHT, padx=(0, 5))

        # Control Buttons Section
        button_frame = ttk.Frame(self.frame)
        button_frame.pack(fill=tk.X, padx=5, pady=5)

        self.br_run_button = ttk.Button(button_frame, text="Run Batch", command=self._br_run_batch)
        self.br_run_button.pack(side=tk.LEFT, padx=(0, 5))

        self.br_stop_button = ttk.Button(button_frame, text="Stop", command=self._br_stop_batch, state=tk.DISABLED)
        self.br_stop_button.pack(side=tk.LEFT)

        # Progress Section
        progress_frame = ttk.LabelFrame(self.frame, text="Progress", padding=10)
        progress_frame.pack(fill=tk.X, padx=5, pady=5)

        self.br_status_var = tk.StringVar(value="Ready")
        ttk.Label(progress_frame, textvariable=self.br_status_var, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL)).pack(anchor=tk.W)

        self.br_progress_var = tk.DoubleVar(value=0)
        self.br_progress_bar = ttk.Progressbar(progress_frame, variable=self.br_progress_var, maximum=100)
        self.br_progress_bar.pack(fill=tk.X, pady=(5, 0))

        # Output Log Section
        log_frame = ttk.LabelFrame(self.frame, text="Output Log", padding=5)
        log_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Create text widget with scrollbar
        text_scroll_frame = ttk.Frame(log_frame)
        text_scroll_frame.pack(fill=tk.BOTH, expand=True)

        self.br_log_text = tk.Text(text_scroll_frame, height=15, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL), wrap=tk.WORD)
        self.br_log_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        log_scrollbar = ttk.Scrollbar(text_scroll_frame, orient=tk.VERTICAL, command=self.br_log_text.yview)
        log_scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.br_log_text.config(yscrollcommand=log_scrollbar.set)

        # Add context menu
        add_context_menu(self.br_log_text)

    def _br_toggle_seed_entry(self):
        """Enable/disable seed entry based on checkbox"""
        if self.br_average_seeds_var.get():
            self.br_seeds_entry.config(state=tk.NORMAL)
        else:
            self.br_seeds_entry.config(state=tk.DISABLED)

    def _br_view_progress(self):
        """View progress for selected folders"""
        # Get selected folders
        selected_indices = self.br_folders_listbox.curselection()
        if not selected_indices:
            # If nothing selected, show all folders in the list
            folders = list(self.br_folders_listbox.get(0, tk.END))
        else:
            folders = [self.br_folders_listbox.get(idx) for idx in selected_indices]

        if not folders:
            messagebox.showinfo("No Folders", "No folders in the list to view progress for.")
            return

        # Create a dialog to show progress
        dialog = tk.Toplevel(self.gui_state.master)
        dialog.title("Batch Run Progress")
        dialog.geometry("700x500")

        # Text widget with scrollbar
        text_frame = ttk.Frame(dialog)
        text_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        text = tk.Text(text_frame, wrap=tk.WORD, font=(FONT_FAMILY_DEFAULT, FONT_SIZE_NORMAL))
        scrollbar = ttk.Scrollbar(text_frame, orient=tk.VERTICAL, command=text.yview)
        text.config(yscrollcommand=scrollbar.set)

        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        text.insert(tk.END, "Progress for Selected Folders\n")
        text.insert(tk.END, "="*60 + "\n\n")

        for folder in folders:
            folder_name = os.path.basename(folder)
            progress_file = os.path.join(folder, ".batch_progress.json")

            text.insert(tk.END, f"Folder: {folder_name}\n")
            text.insert(tk.END, f"  Path: {folder}\n")

            if os.path.exists(progress_file):
                try:
                    with open(progress_file, 'r') as f:
                        progress_data = json.load(f)

                    text.insert(tk.END, f"  Status: {progress_data.get('status', 'unknown')}\n")
                    text.insert(tk.END, f"  Last Updated: {progress_data.get('last_updated', 'N/A')}\n")

                    completed = progress_data.get('completed_runs', [])
                    failed = progress_data.get('failed_runs', [])

                    text.insert(tk.END, f"  Completed Runs: {len(completed)}\n")
                    if completed:
                        for run in completed[:10]:  # Show first 10
                            text.insert(tk.END, f"    - {run}\n")
                        if len(completed) > 10:
                            text.insert(tk.END, f"    ... and {len(completed) - 10} more\n")

                    text.insert(tk.END, f"  Failed Runs: {len(failed)}\n")
                    if failed:
                        for run in failed:
                            text.insert(tk.END, f"    - {run}\n")

                except Exception as e:
                    text.insert(tk.END, f"  Error reading progress: {str(e)}\n")
            else:
                text.insert(tk.END, "  No progress file found (not yet run)\n")

            text.insert(tk.END, "\n" + "-"*40 + "\n\n")

        text.config(state=tk.DISABLED)

        # Close button
        ttk.Button(dialog, text="Close", command=dialog.destroy).pack(pady=10)

    def _br_reset_progress(self):
        """Reset progress for selected folders"""
        selected_indices = self.br_folders_listbox.curselection()
        if not selected_indices:
            messagebox.showwarning("No Selection", "Please select folder(s) to reset progress for.")
            return

        folders = [self.br_folders_listbox.get(idx) for idx in selected_indices]

        # Confirm
        folder_names = [os.path.basename(f) for f in folders]
        if not messagebox.askyesno("Confirm Reset",
                f"Reset progress for {len(folders)} folder(s)?\n\n" +
                "\n".join(folder_names[:5]) +
                ("\n..." if len(folder_names) > 5 else "") +
                "\n\nThis will delete the .batch_progress.json file in each folder."):
            return

        reset_count = 0
        for folder in folders:
            progress_file = os.path.join(folder, ".batch_progress.json")
            if os.path.exists(progress_file):
                try:
                    os.remove(progress_file)
                    reset_count += 1
                    self._br_log(f"Reset progress for: {os.path.basename(folder)}")
                except Exception as e:
                    self._br_log(f"Failed to reset {os.path.basename(folder)}: {str(e)}")

        messagebox.showinfo("Progress Reset", f"Reset progress for {reset_count} folder(s).")

    def _br_add_folders(self):
        """Add one or more folders to the batch run list"""
        folder = filedialog.askdirectory(
            title="Select Folder with JSON Scenarios",
            initialdir=os.path.join(self.gui_state.scenarios_folder, "batch")
        )
        if folder:
            # Check if folder already in list
            current_folders = list(self.br_folders_listbox.get(0, tk.END))
            if folder not in current_folders:
                self.br_folders_listbox.insert(tk.END, folder)
                self._br_log(f"Added folder: {folder}")
            else:
                self._br_log(f"Folder already in list: {folder}")

    def _br_remove_folders(self):
        """Remove selected folders from the list"""
        selected = self.br_folders_listbox.curselection()
        for index in reversed(selected):
            folder = self.br_folders_listbox.get(index)
            self.br_folders_listbox.delete(index)
            self._br_log(f"Removed folder: {folder}")

    def _br_clear_folders(self):
        """Clear all folders from the list"""
        self.br_folders_listbox.delete(0, tk.END)
        self._br_log("Cleared all folders")

    def _br_log(self, message):
        """Add a message to the batch run log"""
        self.br_log_text.insert(tk.END, f"{message}\n")
        self.br_log_text.see(tk.END)
        self.br_log_text.update_idletasks()

    def _br_run_batch(self):
        """Start batch processing of scenarios"""
        # Get list of SELECTED folders only
        selected_indices = self.br_folders_listbox.curselection()
        if not selected_indices:
            messagebox.showwarning("No Folders Selected", "Please select at least one folder from the list to run.")
            return

        folders = [self.br_folders_listbox.get(idx) for idx in selected_indices]

        # Verify folders exist and contain JSON files
        valid_folders = []
        for folder in folders:
            if not os.path.exists(folder):
                self._br_log(f"Warning: Folder not found: {folder}")
                continue

            json_files = [f for f in os.listdir(folder) if f.endswith('.json')]
            if not json_files:
                self._br_log(f"Warning: No JSON files in folder: {folder}")
                continue

            valid_folders.append(folder)

        if not valid_folders:
            messagebox.showerror("No Valid Folders", "None of the selected folders contain JSON scenario files.")
            return

        # Parse random seeds if averaging is enabled
        seeds = [42]  # Default seed
        if self.br_average_seeds_var.get():
            seeds_str = self.br_seeds_var.get().strip()
            try:
                seeds = self._br_parse_seed_specification(seeds_str)
                if not seeds:
                    messagebox.showerror("Invalid Seeds", "Seed specification resulted in empty list.")
                    return
                self._br_log(f"Using {len(seeds)} random seeds: {seeds[:10]}{'...' if len(seeds) > 10 else ''}")
            except Exception as e:
                messagebox.showerror("Invalid Seeds", f"Error parsing seed specification:\n{str(e)}")
                return

        # Clear log
        self.br_log_text.delete(1.0, tk.END)
        self._br_log("=== Starting Batch Run ===")
        self._br_log(f"Folders to process: {len(valid_folders)}")
        self._br_log(f"Animation enabled: {self.br_create_animation_var.get()}")
        self._br_log(f"Random seed averaging: {self.br_average_seeds_var.get()}")
        self._br_log("Progress tracking: Automatic (per-folder .batch_progress.json)")

        # Disable run button, enable stop button
        self.br_run_button.config(state=tk.DISABLED)
        self.br_stop_button.config(state=tk.NORMAL)
        self.br_running = True
        self.br_stop_requested = False

        # Start processing in background thread
        self.br_thread = threading.Thread(
            target=self._br_process_folders,
            args=(valid_folders, seeds),
            daemon=True
        )
        self.br_thread.start()

    def _br_stop_batch(self):
        """Request stopping the batch run"""
        self.br_stop_requested = True
        self._br_log("Stop requested... waiting for current scenario to finish")
        self.br_status_var.set("Stopping...")

    def _br_parse_seed_specification(self, spec):
        """Parse seed specification string into list of integers

        Supports:
        - Range notation: [start:step:end]
        - List notation: [val1,val2,val3]
        """
        spec = spec.strip()

        # Remove brackets if present
        if spec.startswith('[') and spec.endswith(']'):
            spec = spec[1:-1]

        # Check for range notation (contains colons)
        if ':' in spec:
            parts = spec.split(':')
            if len(parts) != 3:
                raise ValueError("Range notation must be [start:step:end]")

            start = int(parts[0].strip())
            step = int(parts[1].strip())
            end = int(parts[2].strip())

            if step <= 0:
                raise ValueError("Step must be positive")

            # Generate range
            seeds = list(range(start, end + 1, step))
            return seeds

        # List notation (comma-separated)
        else:
            parts = spec.split(',')
            seeds = [int(p.strip()) for p in parts if p.strip()]
            return seeds

    def _br_process_folders(self, folders, seeds):
        """Launch batch run scripts in external terminal (similar to Single Run)"""
        try:
            # Get workspace directory
            workspace_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
            batch_script = os.path.join(workspace_dir, 'scripts', 'BatchRun', 'batch_run_scenarios.sh')
            summarize_script = os.path.join(workspace_dir, 'scripts', 'BatchRun', 'summarize_results.py')

            # Verify scripts exist
            if not os.path.exists(batch_script):
                self._br_log(f"ERROR: Batch run script not found at {batch_script}")
                self.br_status_var.set("Error")
                messagebox.showerror("Script Not Found", f"Batch run script not found:\n{batch_script}")
                return

            if not os.path.exists(summarize_script):
                self._br_log(f"ERROR: Summarize script not found at {summarize_script}")
                self.br_status_var.set("Error")
                messagebox.showerror("Script Not Found", f"Summarize script not found:\n{summarize_script}")
                return

            # Build seed specification string
            seed_spec = ""
            if len(seeds) > 1:
                # Use list notation for multiple seeds
                seed_spec = f"[{','.join(map(str, seeds))}]"
            else:
                # Single seed - use list notation for consistency
                seed_spec = f"[{seeds[0]}]"

            # Get animation setting
            create_animation = "true" if self.br_create_animation_var.get() else "false"

            self._br_log(f"Launching batch run in external terminal...")
            self._br_log(f"  Batch script: {batch_script}")
            self._br_log(f"  Summarize script: {summarize_script}")
            self._br_log(f"  Seed specification: {seed_spec}")
            self._br_log(f"  Create animation: {create_animation}")
            self._br_log(f"  Progress tracking: Automatic (per-folder .batch_progress.json)")
            self._br_log(f"  Folders: {', '.join([os.path.basename(f) for f in folders])}")
            self._br_log("")

            # Find available terminal emulator
            terminal_cmd_name, terminal_display_name = find_available_terminal()

            if terminal_cmd_name is None:
                self._br_log("ERROR: No terminal emulator found")
                messagebox.showerror("No Terminal Found",
                    "Could not find a suitable terminal emulator.\n\n"
                    "On Linux, please install one of: gnome-terminal, xterm, konsole, or xfce4-terminal\n"
                    "Example: sudo apt install gnome-terminal")
                self.br_status_var.set("Error")
                return

            self._br_log(f"Using terminal: {terminal_display_name}")

            # Create a wrapper script that runs batch_run_scenarios.sh followed by summarize_results.py for each folder
            with tempfile.NamedTemporaryFile(mode='w', suffix='.sh', delete=False) as f:
                f.write('#!/bin/bash\n')
                f.write('# MSR Batch Run Wrapper Script\n')
                f.write('# This script runs batch scenarios and generates CSV summaries\n\n')

                # Process each folder
                for folder_idx, folder in enumerate(folders):
                    f.write(f'echo ""\n')
                    f.write(f'echo "========================================"\n')
                    f.write(f'echo "Processing folder {folder_idx + 1}/{len(folders)}: {os.path.basename(folder)}"\n')
                    f.write(f'echo "========================================"\n')
                    f.write(f'echo ""\n')

                    # Run batch script (progress tracking is automatic per folder)
                    f.write(f'bash "{batch_script}" "{folder}" "{seed_spec}" "{create_animation}"\n')
                    f.write(f'BATCH_EXIT_CODE=$?\n')
                    f.write(f'if [ $BATCH_EXIT_CODE -ne 0 ]; then\n')
                    f.write(f'    echo ""\n')
                    f.write(f'    echo "ERROR: Batch script failed with exit code $BATCH_EXIT_CODE"\n')
                    f.write(f'    echo ""\n')
                    f.write(f'fi\n')
                    f.write(f'\n')

                    # Run summarize script
                    f.write(f'echo ""\n')
                    f.write(f'echo "Generating CSV summary..."\n')
                    f.write(f'echo ""\n')

                    # Only pass seed_spec if averaging is enabled
                    if self.br_average_seeds_var.get():
                        f.write(f'python3 "{summarize_script}" "{folder}" "{seed_spec}"\n')
                    else:
                        f.write(f'python3 "{summarize_script}" "{folder}"\n')

                    f.write(f'SUMMARIZE_EXIT_CODE=$?\n')
                    f.write(f'if [ $SUMMARIZE_EXIT_CODE -ne 0 ]; then\n')
                    f.write(f'    echo ""\n')
                    f.write(f'    echo "ERROR: Summarize script failed with exit code $SUMMARIZE_EXIT_CODE"\n')
                    f.write(f'    echo ""\n')
                    f.write(f'fi\n')
                    f.write(f'\n')

                f.write('echo ""\n')
                f.write('echo "========================================"\n')
                f.write('echo "Batch run completed!"\n')
                f.write('echo "========================================"\n')
                f.write('echo ""\n')
                f.write('read -p "Press Enter to close..."\n')

                script_path = f.name

            # Make script executable
            os.chmod(script_path, 0o755)
            self._br_log(f"Created wrapper script: {script_path}")

            try:
                if sys.platform == 'darwin':  # macOS
                    # Create clean environment without VSCode variables
                    clean_env = {k: v for k, v in os.environ.items()
                               if not k.startswith(('VSCODE_', 'ELECTRON_', 'CHROME_', 'CODE_'))}

                    # Launch terminal with the script
                    terminal_script = f'tell application "Terminal" to do script "{script_path}"'
                    process = subprocess.Popen(
                        ['osascript', '-e', terminal_script],
                        start_new_session=True,
                        stdin=subprocess.DEVNULL,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        env=clean_env
                    )
                    self._br_log(f"Successfully launched {terminal_display_name} (PID: {process.pid})")

                else:  # Linux
                    # Create clean environment without VSCode variables
                    clean_env = {k: v for k, v in os.environ.items()
                               if not k.startswith(('VSCODE_', 'ELECTRON_', 'CHROME_', 'CODE_'))}

                    # Ensure DISPLAY is set for GUI applications
                    if 'DISPLAY' not in clean_env:
                        clean_env['DISPLAY'] = ':0'

                    # Build terminal command based on type
                    if terminal_cmd_name == 'gnome-terminal':
                        term_invocation = f"gnome-terminal --geometry=120x40 -- bash {script_path}"
                    elif terminal_cmd_name == 'xterm':
                        term_invocation = f"xterm -geometry 120x40 -fa \"Monospace\" -fs 14 -e bash {script_path}"
                    elif terminal_cmd_name == 'konsole':
                        term_invocation = f"konsole --geometry 1200x800+200+100 -e bash {script_path}"
                    elif terminal_cmd_name == 'xfce4-terminal':
                        term_invocation = f"xfce4-terminal --geometry=120x40 --command 'bash {script_path}'"
                    else:
                        term_invocation = f"{terminal_cmd_name} -e bash {script_path}"

                    # Create an INDEPENDENT launcher script
                    launcher_script_content = f"""#!/bin/bash
# MSR Batch Run Terminal Launcher
# This script runs COMPLETELY independently of VSCode/Python

# Completely disconnect from parent process
exec >/dev/null 2>&1
unset VSCODE_IPC_HOOK
unset VSCODE_PID
unset VSCODE_VERBOSE

# Create new session and process group
exec setsid {term_invocation} &
wait
"""

                    with tempfile.NamedTemporaryFile(mode='w', suffix='.sh', delete=False, dir='/tmp') as f:
                        f.write(launcher_script_content)
                        launcher_path = f.name

                    os.chmod(launcher_path, 0o755)
                    self._br_log(f"Created launcher script: {launcher_path}")

                    # Execute the launcher script directly via bash subprocess
                    subprocess.Popen(
                        ['/bin/bash', launcher_path],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        stdin=subprocess.DEVNULL,
                        start_new_session=True
                    )

                    self._br_log(f"Successfully launched {terminal_display_name}")
                    self._br_log(f"Terminal is running as an independent process")

                self._br_log("")
                self._br_log("Batch run launched in external terminal!")
                self._br_log("The terminal will remain open to show results.")
                self._br_log("")
                self.br_status_var.set("Launched in terminal")

            except FileNotFoundError:
                self._br_log(f"{terminal_display_name} not found (unexpected)")
                messagebox.showerror("Terminal Not Found",
                    f"{terminal_display_name} was detected but could not be launched.\n\n"
                    f"Please try installing a different terminal emulator.")
                self.br_status_var.set("Error")
                return
            except Exception as e:
                self._br_log(f"Error launching {terminal_display_name}: {e}")
                import traceback
                self._br_log(traceback.format_exc())
                messagebox.showerror("Launch Error", f"Could not launch {terminal_display_name}: {e}")
                self.br_status_var.set("Error")
                return

        except Exception as e:
            self._br_log(f"\n=== Error during batch run launch ===")
            self._br_log(f"Error: {str(e)}")
            import traceback
            self._br_log(traceback.format_exc())
            self.br_status_var.set("Error")
            messagebox.showerror("Launch Error", f"Could not launch batch run: {e}")

        finally:
            # Re-enable buttons
            self.br_run_button.config(state=tk.NORMAL)
            self.br_stop_button.config(state=tk.DISABLED)
            self.br_running = False
