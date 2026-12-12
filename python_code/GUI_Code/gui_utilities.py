"""
Shared GUI Utilities for MSR Motion Planning GUI

This module contains shared utilities, helper classes, and common functions
used across multiple tabs in the Motion Planning GUI.

Contents:
- Font configuration constants
- TextContextMenu: Right-click context menu for text widgets
- ScenarioEditorWindow: JSON scenario editor popup
- Helper functions for terminal detection and imports
"""

import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext
import json
import os
import sys
import shutil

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
# SCENARIO EDITOR WINDOW
# =============================================================================

class ScenarioEditorWindow:
    """
    Popup window for editing scenario JSON files

    Features:
    - JSON syntax highlighting (basic)
    - Save and reload functionality
    - Error validation
    """

    def __init__(self, parent, scenario_path: str, callback=None):
        self.scenario_path = scenario_path
        self.callback = callback

        self.window = tk.Toplevel(parent)
        self.window.title(f"Edit Scenario - {os.path.basename(scenario_path)}")
        self.window.geometry("800x600")
        self.window.transient(parent)
        self.window.grab_set()

        self._setup_editor()
        self._load_scenario()

    def _setup_editor(self):
        """Setup the JSON editor interface"""
        # Toolbar
        toolbar = ttk.Frame(self.window)
        toolbar.pack(fill=tk.X, padx=5, pady=5)

        ttk.Button(toolbar, text="Save", command=self._save_scenario).pack(side=tk.LEFT, padx=(0, 5))
        ttk.Button(toolbar, text="Reload", command=self._load_scenario).pack(side=tk.LEFT, padx=(0, 5))
        ttk.Button(toolbar, text="Validate JSON", command=self._validate_json).pack(side=tk.LEFT, padx=(0, 5))
        ttk.Button(toolbar, text="Close", command=self.window.destroy).pack(side=tk.RIGHT)

        # Text editor
        editor_frame = ttk.Frame(self.window)
        editor_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=(0, 5))

        self.text_editor = scrolledtext.ScrolledText(
            editor_frame,
            wrap=tk.NONE,
            font=(FONT_FAMILY_MONOSPACE, FONT_SIZE_MEDIUM),
            tabs=(20,)  # Set tab width
        )
        self.text_editor.pack(fill=tk.BOTH, expand=True)

        # Status bar
        self.status_var = tk.StringVar(value="Ready")
        status_bar = ttk.Label(self.window, textvariable=self.status_var, relief=tk.SUNKEN)
        status_bar.pack(fill=tk.X, padx=5, pady=(0, 5))

    def _load_scenario(self):
        """Load the scenario file into the editor"""
        try:
            with open(self.scenario_path, 'r') as f:
                content = f.read()

            self.text_editor.delete(1.0, tk.END)
            self.text_editor.insert(1.0, content)
            self.status_var.set(f"Loaded: {os.path.basename(self.scenario_path)}")

        except Exception as e:
            messagebox.showerror("Load Error", f"Could not load scenario: {e}")

    def _save_scenario(self):
        """Save the edited scenario file"""
        try:
            content = self.text_editor.get(1.0, tk.END)

            # Validate JSON before saving
            json.loads(content)

            with open(self.scenario_path, 'w') as f:
                f.write(content)

            self.status_var.set("Saved successfully")

            if self.callback:
                self.callback()

        except json.JSONDecodeError as e:
            messagebox.showerror("JSON Error", f"Invalid JSON format: {e}")
        except Exception as e:
            messagebox.showerror("Save Error", f"Could not save scenario: {e}")

    def _validate_json(self):
        """Validate the JSON content without saving"""
        try:
            content = self.text_editor.get(1.0, tk.END)
            json.loads(content)
            self.status_var.set("JSON is valid")
            messagebox.showinfo("Validation", "JSON format is valid!")
        except json.JSONDecodeError as e:
            self.status_var.set("JSON validation failed")
            messagebox.showerror("JSON Error", f"Invalid JSON format: {e}")


# =============================================================================
# HELPER FUNCTIONS
# =============================================================================

def find_available_terminal():
    """
    Find an available terminal emulator for the current platform.

    Returns:
        tuple: (terminal_command_list, terminal_name) or (None, None) if none found

    Terminal preference order:
    - macOS: Terminal.app (always available)
    - Linux: gnome-terminal > xterm > konsole > xfce4-terminal
    """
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


def import_actions_msr():
    """Dynamically import Actions_MSR to avoid import issues"""
    try:
        from python_code.Algorithms.Robots import Actions_MSR
        return Actions_MSR
    except ImportError:
        try:
            from ..Algorithms.Robots import Actions_MSR
            return Actions_MSR
        except ImportError:
            try:
                from Algorithms.Robots import Actions_MSR
                return Actions_MSR
            except ImportError:
                print("Warning: Could not import Actions_MSR")
                return None


def import_load_json():
    """Dynamically import load_json_with_defaults to avoid import issues"""
    try:
        from python_code.InputFileHandler import load_json_with_defaults
        return load_json_with_defaults
    except ImportError as e1:
        try:
            from InputFileHandler import load_json_with_defaults
            return load_json_with_defaults
        except ImportError as e2:
            print(f"Warning: Could not import load_json_with_defaults in gui_utilities. Error 1: {e1}, Error 2: {e2}")
            return None


def import_motion_planner():
    """Dynamically import MotionPlanningManager to avoid circular import issues"""
    try:
        # Try absolute import from python_code package
        from python_code.Algorithms.MotionPlanningManager import MotionPlanningManager as MP_class
        return MP_class
    except ImportError as e1:
        try:
            # Try relative import (if running as package)
            from ..Algorithms.MotionPlanningManager import MotionPlanningManager as MP_class
            return MP_class
        except ImportError as e2:
            try:
                # Try absolute import (if python_code is in path)
                from Algorithms.MotionPlanningManager import MotionPlanningManager as MP_class
                return MP_class
            except ImportError as e3:
                print(f"Failed to import MotionPlanningManager. Errors: {e1}, {e2}, {e3}")
                return None
