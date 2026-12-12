"""
Visualize Results Tab for MSR Motion Planning GUI

This module contains the VisualizeResultsTab class which provides CSV data
visualization capabilities with line and bar plots.

Features:
- Load CSV files for visualization
- Table-based plot configuration
- Line plots with customizable styling
- Bar plots with customizable styling
- Bulk operations on plot configurations
- Interactive table editing
- Custom axis configuration
"""

import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import os
import json
import traceback
import numpy as np
import pandas as pd

# Import external plotting scripts
from scripts.plotting.line_plot import generate_line_plot
from scripts.plotting.bar_plot import generate_bar_plot

from .gui_utilities import (
    FONT_SIZE_SMALL, FONT_SIZE_NORMAL, FONT_SIZE_MEDIUM,
    FONT_FAMILY_DEFAULT
)


class VisualizeResultsTab:
    """
    Visualize Results tab for the Motion Planning GUI

    Features:
    - Load and visualize CSV data files
    - Create line plots and bar plots
    - Table-based configuration for plotting
    - Bulk operations on data selection and grouping
    - Interactive cell editing for customization
    - Save plots to PNG/SVG formats
    """

    # Class variable for config file path
    CONFIG_FILE = ".gui_config.json"

    def __init__(self, parent, gui_state):
        """
        Initialize the Visualize Results tab

        Args:
            parent: Parent widget (typically a ttk.Notebook)
            gui_state: Shared GUI state object containing:
                - master: Root Tk window
                - canvas: Matplotlib canvas
                - ax: Matplotlib axes
                - figure: Matplotlib figure
        """
        self.parent = parent
        self.gui_state = gui_state

        # Tab-specific state variables
        self._init_state()

    def _init_state(self):
        """Initialize tab-specific state variables"""
        # Load last directory from config
        self.last_csv_directory = self._load_last_directory()

        # Line plot variables
        self.line_csv_data = None
        self.line_csv_file = None
        self.line_config_df = None
        self.line_file_label = None
        self.line_config_table = None
        self.line_x_var = None
        self.line_y_var = None
        self.line_group_var = None
        self.line_x_combo = None
        self.line_y_combo = None
        self.line_group_combo = None
        self.line_title_var = None
        self.line_xlabel_var = None
        self.line_ylabel_var = None
        self.line_grid_var = None
        self.line_title_fontsize_var = None
        self.line_label_fontsize_var = None
        self.line_tick_fontsize_var = None
        self.line_legend_fontsize_var = None
        self.line_xlim_min_var = None
        self.line_xlim_max_var = None
        self.line_ylim_min_var = None
        self.line_ylim_max_var = None
        self.line_xticks_var = None
        self.line_yticks_var = None

        # Bar plot variables
        self.bar_csv_data = None
        self.bar_csv_file = None
        self.bar_config_df = None
        self.bar_file_label = None
        self.bar_config_table = None
        self.bar_x_var = None
        self.bar_y_var = None
        self.bar_group_var = None
        self.bar_x_combo = None
        self.bar_y_combo = None
        self.bar_group_combo = None
        self.bar_title_var = None
        self.bar_xlabel_var = None
        self.bar_ylabel_var = None
        self.bar_width_var = None
        self.bar_grid_var = None
        self.bar_title_fontsize_var = None
        self.bar_label_fontsize_var = None
        self.bar_tick_fontsize_var = None
        self.bar_legend_fontsize_var = None
        self.bar_xlim_min_var = None
        self.bar_xlim_max_var = None
        self.bar_ylim_min_var = None
        self.bar_ylim_max_var = None
        self.bar_xticks_var = None
        self.bar_yticks_var = None

        # Sorting state
        self._last_sort_column = {}

        # Notebook for plot types
        self.viz_notebook = None
        self.line_plot_frame = None
        self.bar_plot_frame = None

        # Preset plots
        self.line_presets_listbox = None
        self.bar_presets_listbox = None
        self.line_presets = {}  # {name: settings_dict}
        self.bar_presets = {}
        self._load_presets_from_config()

    def setup(self):
        """
        Create and configure the tab UI

        Returns:
            ttk.Frame: The configured tab frame
        """
        self.frame = ttk.Frame(self.parent)

        # Build UI components
        self._build_ui()

        return self.frame

    def _build_ui(self):
        """Build the tab's UI components"""
        # Main container for notebook and shared button
        viz_container = ttk.Frame(self.frame)
        viz_container.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Create a sub-notebook for plot types
        self.viz_notebook = ttk.Notebook(viz_container)
        self.viz_notebook.pack(fill=tk.BOTH, expand=True, pady=(0, 5))

        # Line Plot Tab
        self.line_plot_frame = ttk.Frame(self.viz_notebook)
        self.viz_notebook.add(self.line_plot_frame, text="Line Plot")
        self._setup_line_plot_tab()

        # Bar Plot Tab
        self.bar_plot_frame = ttk.Frame(self.viz_notebook)
        self.viz_notebook.add(self.bar_plot_frame, text="Bar Plot")
        self._setup_bar_plot_tab()

        # Shared Generate Plot button (below notebook)
        button_frame = ttk.Frame(viz_container)
        button_frame.pack(fill=tk.X, pady=5)
        ttk.Button(button_frame, text="Generate Plot",
                  command=self._generate_current_viz_plot).pack(fill=tk.X, pady=2)

    def _setup_line_plot_tab(self):
        """Setup the Line Plot tab with table-based configuration"""
        # Main container
        main_container = ttk.Frame(self.line_plot_frame)
        main_container.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Scrollable frame for all controls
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

        # CSV File Loading Section
        file_frame = ttk.LabelFrame(scrollable_frame, text="Data File", padding=10)
        file_frame.pack(fill=tk.X, padx=5, pady=5)

        load_btn_frame = ttk.Frame(file_frame)
        load_btn_frame.pack(fill=tk.X, pady=2)

        ttk.Button(load_btn_frame, text="Load CSV File",
                  command=lambda: self._load_csv_file("line")).pack(side=tk.LEFT, padx=2)

        self.line_file_label = ttk.Label(load_btn_frame, text="No file loaded", foreground="gray")
        self.line_file_label.pack(side=tk.LEFT, padx=10)

        # Plot Configuration and Presets container (side by side)
        config_presets_container = ttk.Frame(scrollable_frame)
        config_presets_container.pack(fill=tk.X, padx=5, pady=5)

        # Plot Configuration Section (left side) - fixed width, no expand
        config_frame = ttk.LabelFrame(config_presets_container, text="Plot Configuration", padding=5)
        config_frame.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 5))

        ttk.Label(config_frame, text="X-Axis:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.line_x_var = tk.StringVar()
        self.line_x_combo = ttk.Combobox(config_frame, textvariable=self.line_x_var,
                                         state="readonly", width=18)
        self.line_x_combo.grid(row=0, column=1, sticky=tk.W, padx=2, pady=2)

        ttk.Label(config_frame, text="Y-Axis:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.line_y_var = tk.StringVar()
        self.line_y_combo = ttk.Combobox(config_frame, textvariable=self.line_y_var,
                                         state="readonly", width=18)
        self.line_y_combo.grid(row=1, column=1, sticky=tk.W, padx=2, pady=2)

        ttk.Label(config_frame, text="Group By:").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.line_group_var = tk.StringVar()
        self.line_group_combo = ttk.Combobox(config_frame, textvariable=self.line_group_var,
                                             state="readonly", width=18)
        self.line_group_combo.grid(row=2, column=1, sticky=tk.W, padx=2, pady=2)
        self.line_group_combo.bind('<<ComboboxSelected>>',
                                   lambda e: self._on_group_by_changed("line"))

        # Preset Plots Section (right side)
        presets_frame = ttk.LabelFrame(config_presets_container, text="Preset Plots", padding=10)
        presets_frame.pack(side=tk.LEFT, fill=tk.Y, padx=(5, 0))

        # Listbox with scrollbar
        presets_list_frame = ttk.Frame(presets_frame)
        presets_list_frame.pack(fill=tk.BOTH, expand=True)

        presets_scrollbar = ttk.Scrollbar(presets_list_frame, orient=tk.VERTICAL)
        self.line_presets_listbox = tk.Listbox(presets_list_frame, width=25, height=6,
                                                yscrollcommand=presets_scrollbar.set,
                                                exportselection=False)
        presets_scrollbar.config(command=self.line_presets_listbox.yview)

        self.line_presets_listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        presets_scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        # Populate listbox with existing presets
        self._refresh_presets_listbox("line")

        # Bind double-click to load preset
        self.line_presets_listbox.bind('<Double-Button-1>',
                                       lambda e: self._load_preset("line"))

        # Buttons for presets
        presets_btn_frame = ttk.Frame(presets_frame)
        presets_btn_frame.pack(fill=tk.X, pady=(5, 0))

        ttk.Button(presets_btn_frame, text="Load", width=8,
                  command=lambda: self._load_preset("line")).pack(side=tk.LEFT, padx=2)
        ttk.Button(presets_btn_frame, text="Save", width=8,
                  command=lambda: self._save_preset("line")).pack(side=tk.LEFT, padx=2)
        ttk.Button(presets_btn_frame, text="Delete", width=8,
                  command=lambda: self._delete_preset("line")).pack(side=tk.LEFT, padx=2)

        # Bulk Operations Section
        bulk_frame = ttk.LabelFrame(scrollable_frame, text="Bulk Operations", padding=10)
        bulk_frame.pack(fill=tk.X, padx=5, pady=5)

        bulk_btn_frame = ttk.Frame(bulk_frame)
        bulk_btn_frame.pack(fill=tk.X)

        ttk.Button(bulk_btn_frame, text="Select All",
                  command=lambda: self._bulk_select_all("line")).pack(side=tk.LEFT, padx=2)
        ttk.Button(bulk_btn_frame, text="Unselect All",
                  command=lambda: self._bulk_unselect_all("line")).pack(side=tk.LEFT, padx=2)
        ttk.Button(bulk_btn_frame, text="Plot All Selected",
                  command=lambda: self._bulk_plot_all("line")).pack(side=tk.LEFT, padx=2)
        ttk.Button(bulk_btn_frame, text="Group Selected",
                  command=lambda: self._bulk_group_selected("line")).pack(side=tk.LEFT, padx=2)
        ttk.Button(bulk_btn_frame, text="Plot Successful Only",
                  command=lambda: self._bulk_plot_successful_only("line")).pack(side=tk.LEFT, padx=2)
        ttk.Button(bulk_btn_frame, text="Set Marker Auto",
                  command=lambda: self._bulk_set_marker_auto("line")).pack(side=tk.LEFT, padx=2)

        # Configuration Table Section
        table_frame = ttk.LabelFrame(scrollable_frame, text="Plot Configuration Table", padding=10)
        table_frame.pack(fill=tk.X, padx=5, pady=5)

        # Create scrollable container for table with fixed width
        table_container = ttk.Frame(table_frame, width=900, height=280)
        table_container.pack(fill=tk.Y, expand=False, anchor=tk.W)
        table_container.pack_propagate(False)  # Prevent expansion - set IMMEDIATELY

        # Create Treeview for configuration table with scrollbars
        table_scroll_y = ttk.Scrollbar(table_container, orient=tk.VERTICAL)
        table_scroll_x = ttk.Scrollbar(table_container, orient=tk.HORIZONTAL)

        self.line_config_table = ttk.Treeview(table_container,
                                               yscrollcommand=table_scroll_y.set,
                                               xscrollcommand=table_scroll_x.set,
                                               height=12,
                                               selectmode='extended')  # Allow multi-select

        table_scroll_y.config(command=self.line_config_table.yview)
        table_scroll_x.config(command=self.line_config_table.xview)

        table_scroll_y.pack(side=tk.RIGHT, fill=tk.Y)
        table_scroll_x.pack(side=tk.BOTTOM, fill=tk.X)
        self.line_config_table.pack(side=tk.LEFT, fill=tk.BOTH, expand=False)

        # Update width to 75% of parent after window is rendered
        def _set_line_table_max_width():
            try:
                parent_width = scrollable_frame.winfo_width()
                if parent_width > 1:
                    max_width = int(parent_width * 0.75)
                    table_container.config(width=max_width)
            except:
                pass
        scrollable_frame.after(100, _set_line_table_max_width)

        # Bind double-click for editing
        self.line_config_table.bind('<Double-Button-1>',
                                   lambda e: self._on_table_double_click(e, "line"))

        # Bind right-click for context menu
        self.line_config_table.bind('<Button-3>',
                                   lambda e: self._show_table_context_menu(e, "line"))

        # Labels and Font Sizes Section
        settings_container = ttk.Frame(scrollable_frame)
        settings_container.pack(fill=tk.X, padx=5, pady=5)

        # Left column - Labels and Title
        labels_column = ttk.Frame(settings_container)
        labels_column.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 3))

        labels_frame = ttk.LabelFrame(labels_column, text="Labels and Title", padding=10)
        labels_frame.pack(fill=tk.BOTH, expand=True)

        ttk.Label(labels_frame, text="Title:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.line_title_var = tk.StringVar(value="Line Plot")
        ttk.Entry(labels_frame, textvariable=self.line_title_var, width=25).grid(
            row=0, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(labels_frame, text="X-Label (auto):").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.line_xlabel_var = tk.StringVar()
        ttk.Entry(labels_frame, textvariable=self.line_xlabel_var, width=25).grid(
            row=1, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(labels_frame, text="Y-Label (auto):").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.line_ylabel_var = tk.StringVar()
        ttk.Entry(labels_frame, textvariable=self.line_ylabel_var, width=25).grid(
            row=2, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(labels_frame, text="Grid:").grid(row=3, column=0, sticky=tk.W, pady=2)
        self.line_grid_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(labels_frame, variable=self.line_grid_var).grid(
            row=3, column=1, sticky=tk.W, padx=5, pady=2)

        # Right column - Font Sizes
        font_column = ttk.Frame(settings_container)
        font_column.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(3, 0))

        font_frame = ttk.LabelFrame(font_column, text="Font Sizes", padding=10)
        font_frame.pack(fill=tk.BOTH, expand=True)

        ttk.Label(font_frame, text="Title Font Size:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.line_title_fontsize_var = tk.IntVar(value=14)
        ttk.Spinbox(font_frame, from_=8, to=24, textvariable=self.line_title_fontsize_var,
                   width=10).grid(row=0, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(font_frame, text="Axis Label Font Size:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.line_label_fontsize_var = tk.IntVar(value=12)
        ttk.Spinbox(font_frame, from_=8, to=24, textvariable=self.line_label_fontsize_var,
                   width=10).grid(row=1, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(font_frame, text="Tick Font Size:").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.line_tick_fontsize_var = tk.IntVar(value=10)
        ttk.Spinbox(font_frame, from_=8, to=24, textvariable=self.line_tick_fontsize_var,
                   width=10).grid(row=2, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(font_frame, text="Legend Font Size:").grid(row=3, column=0, sticky=tk.W, pady=2)
        self.line_legend_fontsize_var = tk.IntVar(value=10)
        ttk.Spinbox(font_frame, from_=8, to=24, textvariable=self.line_legend_fontsize_var,
                   width=10).grid(row=3, column=1, sticky=tk.W, padx=5, pady=2)

        # Axis Configuration Section
        axis_container = ttk.Frame(scrollable_frame)
        axis_container.pack(fill=tk.X, padx=5, pady=5)

        axis_frame = ttk.LabelFrame(axis_container, text="Axis Configuration", padding=10)
        axis_frame.pack(fill=tk.X)

        ttk.Label(axis_frame, text="X-Axis Min:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.line_xlim_min_var = tk.StringVar()
        ttk.Entry(axis_frame, textvariable=self.line_xlim_min_var, width=12).grid(
            row=0, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(axis_frame, text="X-Axis Max:").grid(row=0, column=2, sticky=tk.W, pady=2, padx=(10, 0))
        self.line_xlim_max_var = tk.StringVar()
        ttk.Entry(axis_frame, textvariable=self.line_xlim_max_var, width=12).grid(
            row=0, column=3, sticky=tk.W, padx=5, pady=2)

        ttk.Label(axis_frame, text="Y-Axis Min:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.line_ylim_min_var = tk.StringVar()
        ttk.Entry(axis_frame, textvariable=self.line_ylim_min_var, width=12).grid(
            row=1, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(axis_frame, text="Y-Axis Max:").grid(row=1, column=2, sticky=tk.W, pady=2, padx=(10, 0))
        self.line_ylim_max_var = tk.StringVar()
        ttk.Entry(axis_frame, textvariable=self.line_ylim_max_var, width=12).grid(
            row=1, column=3, sticky=tk.W, padx=5, pady=2)

        ttk.Label(axis_frame, text="X-Ticks ([start:step:end] or list):").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.line_xticks_var = tk.StringVar(value="auto")
        ttk.Entry(axis_frame, textvariable=self.line_xticks_var, width=40).grid(
            row=2, column=1, columnspan=3, sticky=tk.W, padx=5, pady=2)

        ttk.Label(axis_frame, text="Y-Ticks ([start:step:end] or list):").grid(row=3, column=0, sticky=tk.W, pady=2)
        self.line_yticks_var = tk.StringVar(value="auto")
        ttk.Entry(axis_frame, textvariable=self.line_yticks_var, width=40).grid(
            row=3, column=1, columnspan=3, sticky=tk.W, padx=5, pady=2)

    def _setup_bar_plot_tab(self):
        """Setup the Bar Plot tab with table-based configuration"""
        # Main container
        main_container = ttk.Frame(self.bar_plot_frame)
        main_container.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Scrollable frame for controls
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

        # CSV File Loading Section
        file_frame = ttk.LabelFrame(scrollable_frame, text="Data File", padding=10)
        file_frame.pack(fill=tk.X, padx=5, pady=5)

        load_btn_frame = ttk.Frame(file_frame)
        load_btn_frame.pack(fill=tk.X, pady=2)

        ttk.Button(load_btn_frame, text="Load CSV File",
                  command=lambda: self._load_csv_file("bar")).pack(side=tk.LEFT, padx=2)

        self.bar_file_label = ttk.Label(load_btn_frame, text="No file loaded", foreground="gray")
        self.bar_file_label.pack(side=tk.LEFT, padx=10)

        # Plot Configuration and Presets container (side by side)
        config_presets_container = ttk.Frame(scrollable_frame)
        config_presets_container.pack(fill=tk.X, padx=5, pady=5)

        # Plot Configuration Section (left side) - fixed width, no expand
        config_frame = ttk.LabelFrame(config_presets_container, text="Plot Configuration", padding=5)
        config_frame.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 5))

        ttk.Label(config_frame, text="X-Axis:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.bar_x_var = tk.StringVar()
        self.bar_x_combo = ttk.Combobox(config_frame, textvariable=self.bar_x_var,
                                        state="readonly", width=18)
        self.bar_x_combo.grid(row=0, column=1, sticky=tk.W, padx=2, pady=2)

        ttk.Label(config_frame, text="Y-Axis:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.bar_y_var = tk.StringVar()
        self.bar_y_combo = ttk.Combobox(config_frame, textvariable=self.bar_y_var,
                                        state="readonly", width=18)
        self.bar_y_combo.grid(row=1, column=1, sticky=tk.W, padx=2, pady=2)

        ttk.Label(config_frame, text="Group By:").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.bar_group_var = tk.StringVar()
        self.bar_group_combo = ttk.Combobox(config_frame, textvariable=self.bar_group_var,
                                            state="readonly", width=18)
        self.bar_group_combo.grid(row=2, column=1, sticky=tk.W, padx=2, pady=2)
        self.bar_group_combo.bind('<<ComboboxSelected>>',
                                  lambda e: self._on_group_by_changed("bar"))

        # Preset Plots Section (right side)
        presets_frame = ttk.LabelFrame(config_presets_container, text="Preset Plots", padding=10)
        presets_frame.pack(side=tk.LEFT, fill=tk.Y, padx=(5, 0))

        # Listbox with scrollbar
        presets_list_frame = ttk.Frame(presets_frame)
        presets_list_frame.pack(fill=tk.BOTH, expand=True)

        presets_scrollbar = ttk.Scrollbar(presets_list_frame, orient=tk.VERTICAL)
        self.bar_presets_listbox = tk.Listbox(presets_list_frame, width=25, height=6,
                                               yscrollcommand=presets_scrollbar.set,
                                               exportselection=False)
        presets_scrollbar.config(command=self.bar_presets_listbox.yview)

        self.bar_presets_listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        presets_scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        # Populate listbox with existing presets
        self._refresh_presets_listbox("bar")

        # Bind double-click to load preset
        self.bar_presets_listbox.bind('<Double-Button-1>',
                                      lambda e: self._load_preset("bar"))

        # Buttons for presets
        presets_btn_frame = ttk.Frame(presets_frame)
        presets_btn_frame.pack(fill=tk.X, pady=(5, 0))

        ttk.Button(presets_btn_frame, text="Load", width=8,
                  command=lambda: self._load_preset("bar")).pack(side=tk.LEFT, padx=2)
        ttk.Button(presets_btn_frame, text="Save", width=8,
                  command=lambda: self._save_preset("bar")).pack(side=tk.LEFT, padx=2)
        ttk.Button(presets_btn_frame, text="Delete", width=8,
                  command=lambda: self._delete_preset("bar")).pack(side=tk.LEFT, padx=2)

        # Bulk Operations Section
        bulk_frame = ttk.LabelFrame(scrollable_frame, text="Bulk Operations", padding=10)
        bulk_frame.pack(fill=tk.X, padx=5, pady=5)

        bulk_btn_frame = ttk.Frame(bulk_frame)
        bulk_btn_frame.pack(fill=tk.X)

        ttk.Button(bulk_btn_frame, text="Select All",
                  command=lambda: self._bulk_select_all("bar")).pack(side=tk.LEFT, padx=2)
        ttk.Button(bulk_btn_frame, text="Unselect All",
                  command=lambda: self._bulk_unselect_all("bar")).pack(side=tk.LEFT, padx=2)
        ttk.Button(bulk_btn_frame, text="Plot All Selected",
                  command=lambda: self._bulk_plot_all("bar")).pack(side=tk.LEFT, padx=2)
        ttk.Button(bulk_btn_frame, text="Group Selected",
                  command=lambda: self._bulk_group_selected("bar")).pack(side=tk.LEFT, padx=2)
        ttk.Button(bulk_btn_frame, text="Plot Successful Only",
                  command=lambda: self._bulk_plot_successful_only("bar")).pack(side=tk.LEFT, padx=2)
        ttk.Button(bulk_btn_frame, text="Set Marker Auto",
                  command=lambda: self._bulk_set_marker_auto("bar")).pack(side=tk.LEFT, padx=2)

        # Configuration Table Section
        table_frame = ttk.LabelFrame(scrollable_frame, text="Plot Configuration Table", padding=10)
        table_frame.pack(fill=tk.X, padx=5, pady=5)

        # Create scrollable container for table with fixed width
        table_container = ttk.Frame(table_frame, width=900, height=280)
        table_container.pack(fill=tk.Y, expand=False, anchor=tk.W)
        table_container.pack_propagate(False)  # Prevent expansion - set IMMEDIATELY

        # Create Treeview for configuration table with scrollbars
        table_scroll_y = ttk.Scrollbar(table_container, orient=tk.VERTICAL)
        table_scroll_x = ttk.Scrollbar(table_container, orient=tk.HORIZONTAL)

        self.bar_config_table = ttk.Treeview(table_container,
                                              yscrollcommand=table_scroll_y.set,
                                              xscrollcommand=table_scroll_x.set,
                                              height=12,
                                              selectmode='extended')  # Allow multi-select

        table_scroll_y.config(command=self.bar_config_table.yview)
        table_scroll_x.config(command=self.bar_config_table.xview)

        table_scroll_y.pack(side=tk.RIGHT, fill=tk.Y)
        table_scroll_x.pack(side=tk.BOTTOM, fill=tk.X)
        self.bar_config_table.pack(side=tk.LEFT, fill=tk.BOTH, expand=False)

        # Update width to 75% of parent after window is rendered
        def _set_bar_table_max_width():
            try:
                parent_width = scrollable_frame.winfo_width()
                if parent_width > 1:
                    max_width = int(parent_width * 0.75)
                    table_container.config(width=max_width)
            except:
                pass
        scrollable_frame.after(100, _set_bar_table_max_width)

        # Bind double-click for editing
        self.bar_config_table.bind('<Double-Button-1>',
                                  lambda e: self._on_table_double_click(e, "bar"))

        # Bind right-click for context menu
        self.bar_config_table.bind('<Button-3>',
                                  lambda e: self._show_table_context_menu(e, "bar"))

        # Labels and Font Sizes Section
        settings_container = ttk.Frame(scrollable_frame)
        settings_container.pack(fill=tk.X, padx=5, pady=5)

        # Left column - Labels, Title, and Bar Width
        labels_column = ttk.Frame(settings_container)
        labels_column.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 3))

        labels_frame = ttk.LabelFrame(labels_column, text="Labels and Settings", padding=10)
        labels_frame.pack(fill=tk.BOTH, expand=True)

        ttk.Label(labels_frame, text="Title:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.bar_title_var = tk.StringVar(value="Bar Plot")
        ttk.Entry(labels_frame, textvariable=self.bar_title_var, width=25).grid(
            row=0, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(labels_frame, text="X-Label (auto):").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.bar_xlabel_var = tk.StringVar()
        ttk.Entry(labels_frame, textvariable=self.bar_xlabel_var, width=25).grid(
            row=1, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(labels_frame, text="Y-Label (auto):").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.bar_ylabel_var = tk.StringVar()
        ttk.Entry(labels_frame, textvariable=self.bar_ylabel_var, width=25).grid(
            row=2, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(labels_frame, text="Bar Width:").grid(row=3, column=0, sticky=tk.W, pady=2)
        self.bar_width_var = tk.DoubleVar(value=0.8)
        ttk.Spinbox(labels_frame, from_=0.1, to=1.0, increment=0.1,
                   textvariable=self.bar_width_var, width=10).grid(
            row=3, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(labels_frame, text="Grid:").grid(row=4, column=0, sticky=tk.W, pady=2)
        self.bar_grid_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(labels_frame, variable=self.bar_grid_var).grid(
            row=4, column=1, sticky=tk.W, padx=5, pady=2)

        # Right column - Font Sizes
        font_column = ttk.Frame(settings_container)
        font_column.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(3, 0))

        font_frame = ttk.LabelFrame(font_column, text="Font Sizes", padding=10)
        font_frame.pack(fill=tk.BOTH, expand=True)

        ttk.Label(font_frame, text="Title Font Size:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.bar_title_fontsize_var = tk.IntVar(value=14)
        ttk.Spinbox(font_frame, from_=8, to=24, textvariable=self.bar_title_fontsize_var,
                   width=10).grid(row=0, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(font_frame, text="Axis Label Font Size:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.bar_label_fontsize_var = tk.IntVar(value=12)
        ttk.Spinbox(font_frame, from_=8, to=24, textvariable=self.bar_label_fontsize_var,
                   width=10).grid(row=1, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(font_frame, text="Tick Font Size:").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.bar_tick_fontsize_var = tk.IntVar(value=10)
        ttk.Spinbox(font_frame, from_=8, to=24, textvariable=self.bar_tick_fontsize_var,
                   width=10).grid(row=2, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(font_frame, text="Legend Font Size:").grid(row=3, column=0, sticky=tk.W, pady=2)
        self.bar_legend_fontsize_var = tk.IntVar(value=10)
        ttk.Spinbox(font_frame, from_=8, to=24, textvariable=self.bar_legend_fontsize_var,
                   width=10).grid(row=3, column=1, sticky=tk.W, padx=5, pady=2)

        # Axis Configuration Section
        axis_container = ttk.Frame(scrollable_frame)
        axis_container.pack(fill=tk.X, padx=5, pady=5)

        axis_frame = ttk.LabelFrame(axis_container, text="Axis Configuration", padding=10)
        axis_frame.pack(fill=tk.X)

        ttk.Label(axis_frame, text="X-Axis Min:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.bar_xlim_min_var = tk.StringVar()
        ttk.Entry(axis_frame, textvariable=self.bar_xlim_min_var, width=12).grid(
            row=0, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(axis_frame, text="X-Axis Max:").grid(row=0, column=2, sticky=tk.W, pady=2, padx=(10, 0))
        self.bar_xlim_max_var = tk.StringVar()
        ttk.Entry(axis_frame, textvariable=self.bar_xlim_max_var, width=12).grid(
            row=0, column=3, sticky=tk.W, padx=5, pady=2)

        ttk.Label(axis_frame, text="Y-Axis Min:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.bar_ylim_min_var = tk.StringVar()
        ttk.Entry(axis_frame, textvariable=self.bar_ylim_min_var, width=12).grid(
            row=1, column=1, sticky=tk.W, padx=5, pady=2)

        ttk.Label(axis_frame, text="Y-Axis Max:").grid(row=1, column=2, sticky=tk.W, pady=2, padx=(10, 0))
        self.bar_ylim_max_var = tk.StringVar()
        ttk.Entry(axis_frame, textvariable=self.bar_ylim_max_var, width=12).grid(
            row=1, column=3, sticky=tk.W, padx=5, pady=2)

        ttk.Label(axis_frame, text="X-Ticks ([start:step:end] or list):").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.bar_xticks_var = tk.StringVar(value="auto")
        ttk.Entry(axis_frame, textvariable=self.bar_xticks_var, width=40).grid(
            row=2, column=1, columnspan=3, sticky=tk.W, padx=5, pady=2)

        ttk.Label(axis_frame, text="Y-Ticks ([start:step:end] or list):").grid(row=3, column=0, sticky=tk.W, pady=2)
        self.bar_yticks_var = tk.StringVar(value="auto")
        ttk.Entry(axis_frame, textvariable=self.bar_yticks_var, width=40).grid(
            row=3, column=1, columnspan=3, sticky=tk.W, padx=5, pady=2)

    def _load_csv_file(self, plot_type):
        """Load a single CSV file for visualization and initialize configuration table"""
        filename = filedialog.askopenfilename(
            title="Select CSV File",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            initialdir=self.last_csv_directory
        )

        if not filename:
            return

        try:
            # Save the directory for next time
            directory = os.path.dirname(filename)
            self.last_csv_directory = directory
            self._save_last_directory(directory)

            # Load CSV file
            df = pd.read_csv(filename)

            # Determine which plot type we're working with
            if plot_type == "line":
                self.line_csv_data = df
                self.line_csv_file = os.path.basename(filename)
                file_label = self.line_file_label
                config_table = self.line_config_table
                x_combo = self.line_x_combo
                y_combo = self.line_y_combo
                group_combo = self.line_group_combo
            else:  # bar
                self.bar_csv_data = df
                self.bar_csv_file = os.path.basename(filename)
                file_label = self.bar_file_label
                config_table = self.bar_config_table
                x_combo = self.bar_x_combo
                y_combo = self.bar_y_combo
                group_combo = self.bar_group_combo

            # Update file label
            file_label.config(text=os.path.basename(filename), foreground="black")

            # Update column dropdowns (add Custom option for x-axis and grouping)
            columns = list(df.columns)
            x_combo['values'] = ["Custom"] + columns
            y_combo['values'] = columns
            group_combo['values'] = ["Custom"] + columns

            # Auto-select columns
            if len(columns) > 0:
                x_combo.set(columns[0])
            if len(columns) > 1:
                y_combo.set(columns[1])
            if len(columns) > 0:
                group_combo.set(columns[0])

            # Initialize configuration table
            self._initialize_config_table(plot_type)

        except Exception as e:
            messagebox.showerror("Error Loading CSV",
                               f"Failed to load {filename}:\n{str(e)}\n\n{traceback.format_exc()}")

    def _initialize_config_table(self, plot_type):
        """Initialize configuration table with default values from CSV data"""
        # Get references based on plot type
        if plot_type == "line":
            csv_data = self.line_csv_data
            config_table = self.line_config_table
            group_by_col = self.line_group_var.get()
        else:
            csv_data = self.bar_csv_data
            config_table = self.bar_config_table
            group_by_col = self.bar_group_var.get()

        if csv_data is None:
            return

        # Create configuration dataframe
        config_df = csv_data.copy()

        # Add configuration columns (styling columns grouped together after Plot)
        config_df.insert(0, 'Select', False)  # All rows unselected by default
        config_df.insert(1, 'Plot', True)
        config_df.insert(2, 'Color', 'blue')  # Color right after Plot
        config_df.insert(3, 'Line Style', '-')  # Line style after Color
        config_df.insert(4, 'Marker', 'o')  # Marker after Line Style
        config_df.insert(5, 'Use As Reference', False)  # Plot as horizontal dashed line instead of point
        config_df.insert(6, 'Custom', np.nan)  # Editable custom column for custom x-axis values (numeric)
        config_df.insert(7, 'Grouping', 0)
        config_df.insert(8, 'Group Label', '')

        # Auto-group by filename prefix (before '__' if present, otherwise use full filename)
        # This allows grouping scenarios from the same base file together
        config_df = self._auto_group_by_filename(config_df, csv_data)

        # Store configuration
        if plot_type == "line":
            self.line_config_df = config_df
        else:
            self.bar_config_df = config_df

        # Update table display
        self._update_config_table(plot_type)

    def _auto_group_by_filename(self, config_df, csv_data):
        """
        Auto-group rows by filename prefix (what comes before '__' if present).
        Assigns different colors to different groups.

        Args:
            config_df: Configuration dataframe with Grouping and Group Label columns
            csv_data: Original CSV data

        Returns:
            Updated config_df with grouping and colors assigned
        """
        # Define a color palette for different groups
        color_palette = [
            'blue', 'orange', 'green', 'red', 'purple', 'brown',
            'pink', 'cyan', 'olive', 'magenta', 'teal', 'gold',
            'navy', 'lime', 'maroon', 'indigo', 'coral', 'crimson',
            'darkgreen', 'darkblue', 'salmon', 'violet', 'turquoise'
        ]

        # Try to find a column that contains scenario/file names
        filename_col = None
        for col_name in ['Scenario Name', 'Filename', 'scenario_name', 'filename', 'File', 'file']:
            if col_name in csv_data.columns:
                filename_col = col_name
                break

        if filename_col is None:
            # No filename column found, use default grouping
            config_df['Grouping'] = 0
            config_df['Group Label'] = 'Group 0'
            config_df['Color'] = color_palette[0]
            return config_df

        # Extract group name from filename (what comes before '__')
        group_names = []
        for idx, row in csv_data.iterrows():
            filename = str(row[filename_col])
            # Check if '__' exists in the filename
            if '__' in filename:
                group_name = filename.split('__')[0]
            else:
                # Fallback: use the full filename without extension as group name
                group_name = filename.rsplit('.json', 1)[0] if filename.endswith('.json') else filename
            group_names.append(group_name)

        # Get unique group names and create mapping
        unique_groups = sorted(set(group_names))
        group_mapping = {name: idx for idx, name in enumerate(unique_groups)}

        # Assign grouping, labels, and colors
        for idx, group_name in enumerate(group_names):
            group_num = group_mapping[group_name]
            config_df.loc[idx, 'Grouping'] = group_num
            config_df.loc[idx, 'Group Label'] = group_name
            config_df.loc[idx, 'Color'] = color_palette[group_num % len(color_palette)]

        return config_df

    def _update_config_table(self, plot_type):
        """Update the configuration table display"""
        # Get references based on plot type
        if plot_type == "line":
            config_df = self.line_config_df
            config_table = self.line_config_table
        else:
            config_df = self.bar_config_df
            config_table = self.bar_config_table

        if config_df is None:
            return

        # Clear existing data
        config_table.delete(*config_table.get_children())

        # Configure columns
        columns = list(config_df.columns)
        config_table['columns'] = columns
        config_table['show'] = 'tree headings'

        # Format column #0 (row index)
        config_table.column('#0', width=0, stretch=False)

        # Set up columns with appropriate widths and disable stretching for better scrolling
        col_widths = {
            'Select': 60,
            'Plot': 50,
            'Use As Reference': 120,
            'Custom': 100,
            'Grouping': 80,
            'Group Label': 150,
            'Line Style': 90,
            'Marker': 80,
            'Color': 100
        }

        for col in columns:
            width = col_widths.get(col, 120)
            # Set minwidth and width, and disable stretch for controlled column widths
            config_table.column(col, width=width, minwidth=width, stretch=False, anchor='w')
            config_table.heading(col, text=col, anchor='w',
                               command=lambda c=col: self._sort_config_table(plot_type, c))

        # Add data rows
        for idx, row in config_df.iterrows():
            values = []
            for col in columns:
                val = row[col]
                if isinstance(val, bool):
                    values.append("Yes" if val else "No")
                elif pd.isna(val):
                    values.append("")  # Display empty string for NaN values
                else:
                    values.append(str(val))

            item_id = config_table.insert('', 'end', iid=str(idx), values=values)

            # Apply color tag to the Color column cell
            if 'Color' in columns:
                color_idx = columns.index('Color')
                color_val = row['Color']
                if pd.notna(color_val):
                    # Create a unique tag for this color
                    tag_name = f"color_{color_val.replace('#', '')}"
                    config_table.tag_configure(tag_name, foreground=color_val)
                    config_table.item(item_id, tags=(tag_name,))

    def _on_group_by_changed(self, plot_type):
        """Handle Group By column change - recalculate grouping"""
        if plot_type == "line":
            csv_data = self.line_csv_data
            config_df = self.line_config_df
            group_by_col = self.line_group_var.get()
        else:
            csv_data = self.bar_csv_data
            config_df = self.bar_config_df
            group_by_col = self.bar_group_var.get()

        if csv_data is None or config_df is None:
            return

        # Update grouping for selected rows
        selected_indices = [int(iid) for iid in (
            self.line_config_table.selection() if plot_type == "line"
            else self.bar_config_table.selection()
        )]

        # If no selection, apply to all rows where Select==True
        if not selected_indices:
            selected_indices = config_df[config_df['Select'] == True].index.tolist()

        if group_by_col == "Custom":
            # Custom mode - don't change grouping
            pass
        elif group_by_col in csv_data.columns:
            # Auto-group by selected column
            unique_groups = sorted(csv_data[group_by_col].unique())
            group_mapping = {val: idx for idx, val in enumerate(unique_groups)}

            for idx in selected_indices:
                if idx < len(csv_data):
                    group_val = csv_data.loc[idx, group_by_col]
                    config_df.loc[idx, 'Grouping'] = group_mapping[group_val]
                    config_df.loc[idx, 'Group Label'] = str(group_val)

        # Update table display
        self._update_config_table(plot_type)

    def _bulk_select_all(self, plot_type):
        """Select all rows in configuration table"""
        config_df = self.line_config_df if plot_type == "line" else self.bar_config_df
        if config_df is not None:
            config_df['Select'] = True
            self._update_config_table(plot_type)

    def _bulk_unselect_all(self, plot_type):
        """Unselect all rows in configuration table"""
        config_df = self.line_config_df if plot_type == "line" else self.bar_config_df
        if config_df is not None:
            config_df['Select'] = False
            self._update_config_table(plot_type)

    def _bulk_plot_all(self, plot_type):
        """Set Plot=True for all selected rows"""
        config_df = self.line_config_df if plot_type == "line" else self.bar_config_df
        if config_df is not None:
            config_df.loc[config_df['Select'] == True, 'Plot'] = True
            self._update_config_table(plot_type)

    def _bulk_group_selected(self, plot_type):
        """Assign selected rows to a new group"""
        config_df = self.line_config_df if plot_type == "line" else self.bar_config_df

        if config_df is None:
            return

        selected_rows = config_df[config_df['Select'] == True]
        if len(selected_rows) == 0:
            return

        # Find next group number
        max_group = config_df['Grouping'].max()
        new_group = int(max_group) + 1

        # Update selected rows
        config_df.loc[config_df['Select'] == True, 'Grouping'] = new_group
        config_df.loc[config_df['Select'] == True, 'Group Label'] = f"Group {new_group}"

        self._update_config_table(plot_type)

    def _bulk_plot_successful_only(self, plot_type):
        """Set Plot=True only for rows where Goal Found is True/Yes/1"""
        config_df = self.line_config_df if plot_type == "line" else self.bar_config_df
        csv_data = self.line_csv_data if plot_type == "line" else self.bar_csv_data

        if config_df is None or csv_data is None:
            return

        # First, set all Plot to False
        config_df['Plot'] = False

        # Find the Goal Found column
        goal_col = None
        for col_name in ['Goal Found', 'goal_found', 'GoalFound', 'Success', 'success']:
            if col_name in csv_data.columns:
                goal_col = col_name
                break

        if goal_col is None:
            messagebox.showwarning("Column Not Found",
                                   "Could not find 'Goal Found' column in the data.")
            return

        # Set Plot=True for rows where goal was found
        for idx in config_df.index:
            if idx < len(csv_data):
                goal_val = csv_data.loc[idx, goal_col]
                # Check for various truthy values
                try:
                    if pd.notna(goal_val):
                        # Handle numeric (1), boolean (True), or string ("Yes", "True", "1")
                        if isinstance(goal_val, bool):
                            is_success = goal_val
                        elif isinstance(goal_val, (int, float)):
                            is_success = goal_val == 1
                        else:
                            is_success = str(goal_val).lower() in ['true', '1', 'yes']

                        if is_success:
                            config_df.loc[idx, 'Plot'] = True
                except (ValueError, TypeError):
                    pass

        self._update_config_table(plot_type)

    def _bulk_set_marker_auto(self, plot_type):
        """Set Marker to 'Auto (Goal Found)' for all rows"""
        config_df = self.line_config_df if plot_type == "line" else self.bar_config_df

        if config_df is not None:
            config_df['Marker'] = 'Auto (Goal Found)'
            self._update_config_table(plot_type)

    def _sort_config_table(self, plot_type, column):
        """Sort configuration table by column"""
        if plot_type == "line":
            config_df = self.line_config_df
            table = self.line_config_table
        else:
            config_df = self.bar_config_df
            table = self.bar_config_table

        if config_df is None:
            return

        # Check if we're already sorted by this column (toggle direction)
        if not hasattr(self, '_last_sort_column'):
            self._last_sort_column = {}

        key = f"{plot_type}_{column}"
        reverse = False
        if key in self._last_sort_column:
            reverse = not self._last_sort_column[key]

        self._last_sort_column[key] = reverse

        # Sort DataFrame
        config_df.sort_values(by=column, ascending=not reverse, inplace=True)
        config_df.reset_index(drop=True, inplace=True)

        # Update table display
        self._update_config_table(plot_type)

        # Update column heading to show sort direction
        for col in table['columns']:
            table.heading(col, text=col)
        arrow = ' ▼' if reverse else ' ▲'
        table.heading(column, text=column + arrow,
                     command=lambda c=column: self._sort_config_table(plot_type, c))

    def _show_table_context_menu(self, event, plot_type):
        """Show right-click context menu for table operations"""
        table = self.line_config_table if plot_type == "line" else self.bar_config_table
        config_df = self.line_config_df if plot_type == "line" else self.bar_config_df

        if config_df is None:
            return

        # Get selected rows
        selected_items = table.selection()
        if not selected_items:
            # If no selection, select the row under cursor
            row_id = table.identify_row(event.y)
            if row_id:
                table.selection_set(row_id)
                selected_items = (row_id,)
            else:
                return

        # Create context menu
        context_menu = tk.Menu(table, tearoff=0)

        # Group Together option
        def group_selected():
            selected_indices = [int(iid) for iid in selected_items]
            if len(selected_indices) < 1:
                return

            # Find next group number
            max_group = config_df['Grouping'].max()
            new_group = int(max_group) + 1

            # Update selected rows
            for idx in selected_indices:
                config_df.loc[idx, 'Grouping'] = new_group
                config_df.loc[idx, 'Group Label'] = f"Group {new_group}"

            self._update_config_table(plot_type)

        # Select All in Group option
        def select_same_group():
            if len(selected_items) != 1:
                return
            selected_idx = int(selected_items[0])
            group_num = config_df.loc[selected_idx, 'Grouping']

            # Find all rows with same grouping
            same_group_indices = config_df[config_df['Grouping'] == group_num].index.tolist()

            # Select them in the table
            table.selection_set([str(idx) for idx in same_group_indices])

        # Toggle Plot for selected
        def toggle_plot_selected():
            selected_indices = [int(iid) for iid in selected_items]
            for idx in selected_indices:
                config_df.loc[idx, 'Plot'] = not config_df.loc[idx, 'Plot']
            self._update_config_table(plot_type)

        # Toggle Select for selected
        def toggle_select_selected():
            selected_indices = [int(iid) for iid in selected_items]
            for idx in selected_indices:
                config_df.loc[idx, 'Select'] = not config_df.loc[idx, 'Select']
            self._update_config_table(plot_type)

        context_menu.add_command(label=f"Group Together ({len(selected_items)} rows)", command=group_selected)
        context_menu.add_command(label="Select All in Same Group", command=select_same_group)
        context_menu.add_separator()
        context_menu.add_command(label="Toggle Plot", command=toggle_plot_selected)
        context_menu.add_command(label="Toggle Select", command=toggle_select_selected)

        # Show context menu at cursor position
        context_menu.tk_popup(event.x_root, event.y_root)

    def _on_table_double_click(self, event, plot_type):
        """Handle double-click on table cell for editing"""
        # Get table based on plot type
        table = self.line_config_table if plot_type == "line" else self.bar_config_table
        config_df = self.line_config_df if plot_type == "line" else self.bar_config_df

        if config_df is None:
            return

        # Get clicked region
        region = table.identify_region(event.x, event.y)
        if region != 'cell':
            return

        # Get column and row
        col_id = table.identify_column(event.x)
        row_id = table.identify_row(event.y)

        if not row_id:
            return

        # Convert column ID to index
        col_idx = int(col_id.replace('#', '')) - 1
        if col_idx < 0:
            return

        columns = list(config_df.columns)
        if col_idx >= len(columns):
            return

        col_name = columns[col_idx]
        row_idx = int(row_id)

        # Only allow editing certain columns
        editable_columns = ['Select', 'Plot', 'Use As Reference', 'Custom', 'Grouping', 'Group Label', 'Line Style', 'Marker', 'Color']
        if col_name not in editable_columns:
            return

        # Get current value
        current_value = config_df.loc[row_idx, col_name]

        # Handle boolean columns with toggle
        if col_name in ['Select', 'Plot', 'Use As Reference']:
            new_value = not current_value
            config_df.loc[row_idx, col_name] = new_value

            # When setting "Use As Reference" to True, assign a unique grouping
            if col_name == 'Use As Reference' and new_value:
                max_group = config_df['Grouping'].max()
                new_group = int(max_group) + 1
                config_df.loc[row_idx, 'Grouping'] = new_group
                config_df.loc[row_idx, 'Group Label'] = f"Reference {new_group}"

            self._update_config_table(plot_type)
            return

        # Handle dropdown columns (all use confirm buttons for consistent UX)
        if col_name == 'Line Style':
            options = ["-", "--", "-.", ":", "None"]
            self._show_cell_editor(table, row_id, col_id, current_value, options, plot_type, row_idx, col_name, use_confirm_buttons=True)
        elif col_name == 'Marker':
            # "Auto (Goal Found)" option: shows 'o' for success (Goal Found=1/True) and 'x' for failure
            options = ["Auto (Goal Found)", "None", "o", "s", "^", "v", "<", ">", "d", "*", "+", "x"]
            self._show_cell_editor(table, row_id, col_id, current_value, options, plot_type, row_idx, col_name, use_confirm_buttons=True)
        elif col_name == 'Color':
            # Named color palette (no hex codes for better readability)
            options = [
                'blue', 'orange', 'green', 'red', 'purple', 'brown',
                'pink', 'gray', 'olive', 'cyan', 'magenta', 'yellow',
                'black', 'navy', 'teal', 'lime', 'maroon', 'indigo',
                'gold', 'silver', 'coral', 'crimson', 'darkgreen', 'darkblue',
                'lightblue', 'lightgreen', 'salmon', 'violet', 'turquoise'
            ]
            self._show_cell_editor(table, row_id, col_id, current_value, options, plot_type, row_idx, col_name, use_confirm_buttons=True)
        else:
            # Text entry for Grouping, Group Label, Custom
            self._show_cell_editor(table, row_id, col_id, current_value, None, plot_type, row_idx, col_name)

    def _show_cell_editor(self, table, row_id, col_id, current_value, options, plot_type, row_idx, col_name, use_confirm_buttons=False):
        """Show editor for table cell

        Args:
            table: The treeview table widget
            row_id: Row identifier
            col_id: Column identifier
            current_value: Current cell value
            options: List of dropdown options (None for text entry)
            plot_type: "line" or "bar"
            row_idx: Row index in the dataframe
            col_name: Column name
            use_confirm_buttons: If True, shows OK/Cancel buttons to allow browsing before confirming
        """
        # Get cell bounding box
        x, y, width, height = table.bbox(row_id, col_id)

        config_df = self.line_config_df if plot_type == "line" else self.bar_config_df

        def save_value():
            new_value = var.get()
            # Validate and convert
            if col_name == 'Grouping':
                try:
                    new_value = int(new_value)
                except ValueError:
                    messagebox.showerror("Invalid Input", "Grouping must be an integer")
                    editor.destroy()
                    return
            elif col_name == 'Custom':
                # Convert Custom column values to float
                try:
                    if new_value.strip() == '':
                        new_value = np.nan
                    else:
                        new_value = float(new_value)
                except ValueError:
                    messagebox.showerror("Invalid Input", "Custom value must be a number")
                    editor.destroy()
                    return

            # Get current grouping for this row (before updating)
            current_grouping = config_df.loc[row_idx, 'Grouping']

            # Update the value for this row
            config_df.loc[row_idx, col_name] = new_value

            # Propagate Color, Group Label, Line Style, and Marker changes to all rows in the same group
            if col_name in ['Color', 'Group Label', 'Line Style', 'Marker']:
                # Find all rows with the same grouping and update them
                same_group_mask = config_df['Grouping'] == current_grouping
                config_df.loc[same_group_mask, col_name] = new_value

            editor.destroy()
            self._update_config_table(plot_type)

        def cancel():
            editor.destroy()

        # Create editor frame
        editor = tk.Frame(table)

        var = tk.StringVar(value=str(current_value))

        if options:
            if use_confirm_buttons:
                # Dropdown with OK/Cancel buttons to allow browsing before confirming
                editor.place(x=x, y=y, width=max(width, 150), height=height + 25)

                combo = ttk.Combobox(editor, textvariable=var, values=options, state="readonly", width=15)
                combo.pack(side=tk.TOP, fill=tk.X, expand=False)

                # Button frame for OK/Cancel
                btn_frame = tk.Frame(editor)
                btn_frame.pack(side=tk.TOP, fill=tk.X)

                ok_btn = ttk.Button(btn_frame, text="OK", command=save_value, width=5)
                ok_btn.pack(side=tk.LEFT, padx=1)

                cancel_btn = ttk.Button(btn_frame, text="Cancel", command=cancel, width=5)
                cancel_btn.pack(side=tk.LEFT, padx=1)

                combo.bind('<Escape>', lambda e: cancel())
                combo.focus_set()
            else:
                # Regular dropdown - auto-select on change
                editor.place(x=x, y=y, width=width, height=height)
                combo = ttk.Combobox(editor, textvariable=var, values=options, state="readonly")
                combo.pack(fill=tk.BOTH, expand=True)
                combo.bind('<<ComboboxSelected>>', lambda e: save_value())
                combo.bind('<FocusOut>', lambda e: save_value())  # Save when focus lost
                combo.bind('<Escape>', lambda e: cancel())
                combo.focus_set()
        else:
            # Text entry for Grouping, Group Label, Custom
            editor.place(x=x, y=y, width=max(width, 120), height=height)
            entry = ttk.Entry(editor, textvariable=var)
            entry.pack(fill=tk.BOTH, expand=True)
            entry.bind('<Return>', lambda e: save_value())
            entry.bind('<FocusOut>', lambda e: save_value())  # Save when focus lost
            entry.bind('<Escape>', lambda e: cancel())
            entry.focus_set()
            entry.select_range(0, tk.END)

    def _parse_ticks(self, tick_string):
        """
        Parse tick string in various formats:
        - Comma-separated list: "1,2,3,4" or "[1,2,3,4]"
        - Range format: "[start:step:end]" (e.g., "[34:1:40]" produces [34,35,36,37,38,39,40])

        Args:
            tick_string: String representation of ticks

        Returns:
            list: List of tick values as floats
        """
        tick_string = tick_string.strip()

        # Check for range format: [start:step:end]
        if ':' in tick_string:
            # Remove brackets if present
            tick_string = tick_string.strip('[]')
            parts = tick_string.split(':')

            if len(parts) == 3:
                try:
                    start = float(parts[0].strip())
                    step = float(parts[1].strip())
                    end = float(parts[2].strip())

                    # Generate range using numpy arange
                    import numpy as np
                    # Add a small epsilon to include the end point
                    ticks = np.arange(start, end + step/2, step).tolist()
                    return ticks
                except (ValueError, ZeroDivisionError) as e:
                    raise ValueError(f"Invalid range format '[start:step:end]': {tick_string}. Error: {e}")

        # Check for list format: [1,2,3] or 1,2,3
        # Remove brackets if present
        tick_string = tick_string.strip('[]')

        # Split by comma and convert to floats
        try:
            ticks = [float(x.strip()) for x in tick_string.split(',')]
            return ticks
        except ValueError as e:
            raise ValueError(f"Invalid tick format. Use comma-separated values or [start:step:end]. Error: {e}")

    def _load_last_directory(self):
        """
        Load the last used CSV directory from config file.

        Returns:
            str: Last used directory path, or current directory if none saved
        """
        try:
            if os.path.exists(self.CONFIG_FILE):
                with open(self.CONFIG_FILE, 'r') as f:
                    config = json.load(f)
                    return config.get('last_csv_directory', os.getcwd())
        except (json.JSONDecodeError, IOError) as e:
            # If config file is corrupted or can't be read, return current directory
            pass

        return os.getcwd()

    def _save_last_directory(self, directory):
        """
        Save the last used CSV directory to config file.

        Args:
            directory: Directory path to save
        """
        try:
            # Load existing config or create new one
            config = {}
            if os.path.exists(self.CONFIG_FILE):
                try:
                    with open(self.CONFIG_FILE, 'r') as f:
                        config = json.load(f)
                except (json.JSONDecodeError, IOError):
                    # If config is corrupted, start fresh
                    config = {}

            # Update last directory
            config['last_csv_directory'] = directory

            # Save config
            with open(self.CONFIG_FILE, 'w') as f:
                json.dump(config, f, indent=2)
        except IOError as e:
            # Silently fail if we can't write config
            pass

    def _load_presets_from_config(self):
        """Load preset plots from config file"""
        try:
            if os.path.exists(self.CONFIG_FILE):
                with open(self.CONFIG_FILE, 'r') as f:
                    config = json.load(f)
                    self.line_presets = config.get('line_plot_presets', {})
                    self.bar_presets = config.get('bar_plot_presets', {})
        except (json.JSONDecodeError, IOError):
            self.line_presets = {}
            self.bar_presets = {}

    def _save_presets_to_config(self):
        """Save preset plots to config file"""
        try:
            # Load existing config or create new one
            config = {}
            if os.path.exists(self.CONFIG_FILE):
                try:
                    with open(self.CONFIG_FILE, 'r') as f:
                        config = json.load(f)
                except (json.JSONDecodeError, IOError):
                    config = {}

            # Update presets
            config['line_plot_presets'] = self.line_presets
            config['bar_plot_presets'] = self.bar_presets

            # Save config
            with open(self.CONFIG_FILE, 'w') as f:
                json.dump(config, f, indent=2)
        except IOError:
            messagebox.showerror("Save Error", "Failed to save presets to config file")

    def _refresh_presets_listbox(self, plot_type):
        """Refresh the presets listbox with current presets"""
        if plot_type == "line":
            listbox = self.line_presets_listbox
            presets = self.line_presets
        else:
            listbox = self.bar_presets_listbox
            presets = self.bar_presets

        if listbox is None:
            return

        listbox.delete(0, tk.END)
        for name in sorted(presets.keys()):
            listbox.insert(tk.END, name)

    def _save_preset(self, plot_type):
        """Save current plot settings as a preset"""
        # Get current settings
        if plot_type == "line":
            settings = {
                'x_col': self.line_x_var.get(),
                'y_col': self.line_y_var.get(),
                'title': self.line_title_var.get(),
                'xlabel': self.line_xlabel_var.get(),
                'ylabel': self.line_ylabel_var.get(),
                'grid': self.line_grid_var.get(),
                'title_fontsize': self.line_title_fontsize_var.get(),
                'label_fontsize': self.line_label_fontsize_var.get(),
                'tick_fontsize': self.line_tick_fontsize_var.get(),
                'legend_fontsize': self.line_legend_fontsize_var.get(),
            }
            presets = self.line_presets
        else:
            settings = {
                'x_col': self.bar_x_var.get(),
                'y_col': self.bar_y_var.get(),
                'title': self.bar_title_var.get(),
                'xlabel': self.bar_xlabel_var.get(),
                'ylabel': self.bar_ylabel_var.get(),
                'grid': self.bar_grid_var.get(),
                'bar_width': self.bar_width_var.get(),
                'title_fontsize': self.bar_title_fontsize_var.get(),
                'label_fontsize': self.bar_label_fontsize_var.get(),
                'tick_fontsize': self.bar_tick_fontsize_var.get(),
                'legend_fontsize': self.bar_legend_fontsize_var.get(),
            }
            presets = self.bar_presets

        # Ask for preset name
        from tkinter import simpledialog
        preset_name = simpledialog.askstring(
            "Save Preset",
            "Enter preset name:",
            parent=self.gui_state.master
        )

        if not preset_name:
            return

        # Ask if user wants to save axis configuration
        save_axis = messagebox.askyesno(
            "Save Axis Configuration",
            "Do you want to save axis configuration (limits, ticks)?",
            parent=self.gui_state.master
        )

        if save_axis:
            if plot_type == "line":
                settings['xlim_min'] = self.line_xlim_min_var.get()
                settings['xlim_max'] = self.line_xlim_max_var.get()
                settings['ylim_min'] = self.line_ylim_min_var.get()
                settings['ylim_max'] = self.line_ylim_max_var.get()
                settings['xticks'] = self.line_xticks_var.get()
                settings['yticks'] = self.line_yticks_var.get()
            else:
                settings['xlim_min'] = self.bar_xlim_min_var.get()
                settings['xlim_max'] = self.bar_xlim_max_var.get()
                settings['ylim_min'] = self.bar_ylim_min_var.get()
                settings['ylim_max'] = self.bar_ylim_max_var.get()
                settings['xticks'] = self.bar_xticks_var.get()
                settings['yticks'] = self.bar_yticks_var.get()
            settings['has_axis_config'] = True
        else:
            settings['has_axis_config'] = False

        # Save preset
        presets[preset_name] = settings
        self._save_presets_to_config()
        self._refresh_presets_listbox(plot_type)

        messagebox.showinfo("Preset Saved", f"Preset '{preset_name}' saved successfully")

    def _load_preset(self, plot_type):
        """Load selected preset"""
        if plot_type == "line":
            listbox = self.line_presets_listbox
            presets = self.line_presets
        else:
            listbox = self.bar_presets_listbox
            presets = self.bar_presets

        # Get selected preset
        selection = listbox.curselection()
        if not selection:
            messagebox.showwarning("No Selection", "Please select a preset to load")
            return

        preset_name = listbox.get(selection[0])
        if preset_name not in presets:
            return

        settings = presets[preset_name]

        # Apply settings
        if plot_type == "line":
            if settings.get('x_col'):
                self.line_x_var.set(settings['x_col'])
            if settings.get('y_col'):
                self.line_y_var.set(settings['y_col'])
            if settings.get('title'):
                self.line_title_var.set(settings['title'])
            if 'xlabel' in settings:
                self.line_xlabel_var.set(settings['xlabel'])
            if 'ylabel' in settings:
                self.line_ylabel_var.set(settings['ylabel'])
            if 'grid' in settings:
                self.line_grid_var.set(settings['grid'])
            if 'title_fontsize' in settings:
                self.line_title_fontsize_var.set(settings['title_fontsize'])
            if 'label_fontsize' in settings:
                self.line_label_fontsize_var.set(settings['label_fontsize'])
            if 'tick_fontsize' in settings:
                self.line_tick_fontsize_var.set(settings['tick_fontsize'])
            if 'legend_fontsize' in settings:
                self.line_legend_fontsize_var.set(settings['legend_fontsize'])

            # Load axis config if saved
            if settings.get('has_axis_config'):
                self.line_xlim_min_var.set(settings.get('xlim_min', ''))
                self.line_xlim_max_var.set(settings.get('xlim_max', ''))
                self.line_ylim_min_var.set(settings.get('ylim_min', ''))
                self.line_ylim_max_var.set(settings.get('ylim_max', ''))
                self.line_xticks_var.set(settings.get('xticks', 'auto'))
                self.line_yticks_var.set(settings.get('yticks', 'auto'))
        else:
            if settings.get('x_col'):
                self.bar_x_var.set(settings['x_col'])
            if settings.get('y_col'):
                self.bar_y_var.set(settings['y_col'])
            if settings.get('title'):
                self.bar_title_var.set(settings['title'])
            if 'xlabel' in settings:
                self.bar_xlabel_var.set(settings['xlabel'])
            if 'ylabel' in settings:
                self.bar_ylabel_var.set(settings['ylabel'])
            if 'grid' in settings:
                self.bar_grid_var.set(settings['grid'])
            if 'bar_width' in settings:
                self.bar_width_var.set(settings['bar_width'])
            if 'title_fontsize' in settings:
                self.bar_title_fontsize_var.set(settings['title_fontsize'])
            if 'label_fontsize' in settings:
                self.bar_label_fontsize_var.set(settings['label_fontsize'])
            if 'tick_fontsize' in settings:
                self.bar_tick_fontsize_var.set(settings['tick_fontsize'])
            if 'legend_fontsize' in settings:
                self.bar_legend_fontsize_var.set(settings['legend_fontsize'])

            # Load axis config if saved
            if settings.get('has_axis_config'):
                self.bar_xlim_min_var.set(settings.get('xlim_min', ''))
                self.bar_xlim_max_var.set(settings.get('xlim_max', ''))
                self.bar_ylim_min_var.set(settings.get('ylim_min', ''))
                self.bar_ylim_max_var.set(settings.get('ylim_max', ''))
                self.bar_xticks_var.set(settings.get('xticks', 'auto'))
                self.bar_yticks_var.set(settings.get('yticks', 'auto'))

    def _delete_preset(self, plot_type):
        """Delete selected preset"""
        if plot_type == "line":
            listbox = self.line_presets_listbox
            presets = self.line_presets
        else:
            listbox = self.bar_presets_listbox
            presets = self.bar_presets

        # Get selected preset
        selection = listbox.curselection()
        if not selection:
            messagebox.showwarning("No Selection", "Please select a preset to delete")
            return

        preset_name = listbox.get(selection[0])

        # Confirm deletion
        if not messagebox.askyesno("Confirm Delete",
                                   f"Are you sure you want to delete preset '{preset_name}'?"):
            return

        # Delete preset
        if preset_name in presets:
            del presets[preset_name]
            self._save_presets_to_config()
            self._refresh_presets_listbox(plot_type)

    def _generate_current_viz_plot(self):
        """Generate plot for currently active tab"""
        # Determine which tab is active
        current_tab = self.viz_notebook.index(self.viz_notebook.select())
        if current_tab == 0:
            plot_type = "line"
        elif current_tab == 1:
            plot_type = "bar"
        else:
            return

        self._generate_viz_plot(plot_type)

    def _create_external_figure_with_save_buttons(self, title="Plot"):
        """
        Create an external matplotlib figure window with custom Save as PNG/SVG buttons.

        Args:
            title: Window title

        Returns:
            tuple: (fig, ax, canvas) - The matplotlib figure, axes, and canvas objects
        """
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
        from matplotlib.figure import Figure

        # Create a new Toplevel window
        plot_window = tk.Toplevel(self.gui_state.master)
        plot_window.title(title)
        plot_window.geometry("1000x700")

        # Create matplotlib figure
        fig = Figure(figsize=(10, 6), dpi=100)
        ax = fig.add_subplot(111)

        # Create canvas
        canvas = FigureCanvasTkAgg(fig, master=plot_window)

        # Create toolbar frame
        toolbar_frame = ttk.Frame(plot_window)
        toolbar_frame.pack(side=tk.TOP, fill=tk.X)

        # Add navigation toolbar (pan, zoom, etc.)
        toolbar = NavigationToolbar2Tk(canvas, toolbar_frame)
        toolbar.update()

        # Add custom save buttons frame
        save_frame = ttk.Frame(toolbar_frame)
        save_frame.pack(side=tk.RIGHT, padx=10)

        def save_as_png():
            filename = filedialog.asksaveasfilename(
                title="Save Plot as PNG",
                defaultextension=".png",
                initialfile="plot.png",
                filetypes=[("PNG files", "*.png"), ("All files", "*.*")]
            )
            if filename:
                try:
                    fig.savefig(filename, format='png', dpi=300, bbox_inches='tight')
                    messagebox.showinfo("Success", f"Plot saved to:\n{filename}")
                except Exception as e:
                    messagebox.showerror("Save Error", f"Failed to save plot:\n{str(e)}")

        def save_as_svg():
            filename = filedialog.asksaveasfilename(
                title="Save Plot as SVG",
                defaultextension=".svg",
                initialfile="plot.svg",
                filetypes=[("SVG files", "*.svg"), ("All files", "*.*")]
            )
            if filename:
                try:
                    fig.savefig(filename, format='svg', dpi=300, bbox_inches='tight')
                    messagebox.showinfo("Success", f"Plot saved to:\n{filename}")
                except Exception as e:
                    messagebox.showerror("Save Error", f"Failed to save plot:\n{str(e)}")

        ttk.Button(save_frame, text="Save as PNG", command=save_as_png).pack(side=tk.LEFT, padx=2)
        ttk.Button(save_frame, text="Save as SVG", command=save_as_svg).pack(side=tk.LEFT, padx=2)

        # Pack the canvas
        canvas.get_tk_widget().pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        return fig, ax, canvas

    def _generate_viz_plot(self, plot_type):
        """Generate the visualization plot in an external interactive window"""
        try:
            # Get parameters based on plot type
            if plot_type == "line":
                csv_data = self.line_csv_data
                config_df = self.line_config_df
                x_col = self.line_x_var.get()
                y_col = self.line_y_var.get()
                title = self.line_title_var.get()
                xlabel = self.line_xlabel_var.get() or None
                ylabel = self.line_ylabel_var.get() or None
                title_fontsize = self.line_title_fontsize_var.get()
                label_fontsize = self.line_label_fontsize_var.get()
                tick_fontsize = self.line_tick_fontsize_var.get()
                legend_fontsize = self.line_legend_fontsize_var.get()
                grid = self.line_grid_var.get()
                bar_width = None

                # Parse axis limits
                xlim = None
                if self.line_xlim_min_var.get() or self.line_xlim_max_var.get():
                    xmin = float(self.line_xlim_min_var.get()) if self.line_xlim_min_var.get() else None
                    xmax = float(self.line_xlim_max_var.get()) if self.line_xlim_max_var.get() else None
                    xlim = (xmin, xmax)

                ylim = None
                if self.line_ylim_min_var.get() or self.line_ylim_max_var.get():
                    ymin = float(self.line_ylim_min_var.get()) if self.line_ylim_min_var.get() else None
                    ymax = float(self.line_ylim_max_var.get()) if self.line_ylim_max_var.get() else None
                    ylim = (ymin, ymax)

                # Parse ticks
                xticks = None
                if self.line_xticks_var.get() and self.line_xticks_var.get() != "auto":
                    xticks = self._parse_ticks(self.line_xticks_var.get())

                yticks = None
                if self.line_yticks_var.get() and self.line_yticks_var.get() != "auto":
                    yticks = self._parse_ticks(self.line_yticks_var.get())

            else:  # bar
                csv_data = self.bar_csv_data
                config_df = self.bar_config_df
                x_col = self.bar_x_var.get()
                y_col = self.bar_y_var.get()
                title = self.bar_title_var.get()
                xlabel = self.bar_xlabel_var.get() or None
                ylabel = self.bar_ylabel_var.get() or None
                title_fontsize = self.bar_title_fontsize_var.get()
                label_fontsize = self.bar_label_fontsize_var.get()
                tick_fontsize = self.bar_tick_fontsize_var.get()
                legend_fontsize = self.bar_legend_fontsize_var.get()
                bar_width = self.bar_width_var.get()
                grid = self.bar_grid_var.get()

                # Parse axis limits
                xlim = None
                if self.bar_xlim_min_var.get() or self.bar_xlim_max_var.get():
                    xmin = float(self.bar_xlim_min_var.get()) if self.bar_xlim_min_var.get() else None
                    xmax = float(self.bar_xlim_max_var.get()) if self.bar_xlim_max_var.get() else None
                    xlim = (xmin, xmax)

                ylim = None
                if self.bar_ylim_min_var.get() or self.bar_ylim_max_var.get():
                    ymin = float(self.bar_ylim_min_var.get()) if self.bar_ylim_min_var.get() else None
                    ymax = float(self.bar_ylim_max_var.get()) if self.bar_ylim_max_var.get() else None
                    ylim = (ymin, ymax)

                # Parse ticks
                xticks = None
                if self.bar_xticks_var.get() and self.bar_xticks_var.get() != "auto":
                    xticks = self._parse_ticks(self.bar_xticks_var.get())

                yticks = None
                if self.bar_yticks_var.get() and self.bar_yticks_var.get() != "auto":
                    yticks = self._parse_ticks(self.bar_yticks_var.get())

            if csv_data is None:
                messagebox.showwarning("No Data", "Please load a CSV file first")
                return

            if config_df is None:
                messagebox.showwarning("No Configuration", "Configuration table not initialized")
                return

            if not x_col or not y_col:
                messagebox.showwarning("Missing Configuration", "Please select X and Y columns")
                return

            # Create external figure window with navigation toolbar and save buttons
            fig, ax, canvas = self._create_external_figure_with_save_buttons(title=title)

            # Call the appropriate external plotting script with table-based config
            if plot_type == "line":
                generate_line_plot(
                    csv_data=csv_data,
                    x_col=x_col,
                    y_col=y_col,
                    plot_config_df=config_df,
                    title=title,
                    xlabel=xlabel,
                    ylabel=ylabel,
                    title_fontsize=title_fontsize,
                    label_fontsize=label_fontsize,
                    tick_fontsize=tick_fontsize,
                    legend_fontsize=legend_fontsize,
                    grid=grid,
                    xlim=xlim,
                    ylim=ylim,
                    xticks=xticks,
                    yticks=yticks,
                    ax=ax,
                    fig=fig
                )
            else:  # bar
                generate_bar_plot(
                    csv_data=csv_data,
                    x_col=x_col,
                    y_col=y_col,
                    plot_config_df=config_df,
                    title=title,
                    xlabel=xlabel,
                    ylabel=ylabel,
                    title_fontsize=title_fontsize,
                    label_fontsize=label_fontsize,
                    tick_fontsize=tick_fontsize,
                    legend_fontsize=legend_fontsize,
                    bar_width=bar_width,
                    grid=grid,
                    xlim=xlim,
                    ylim=ylim,
                    xticks=xticks,
                    yticks=yticks,
                    ax=ax,
                    fig=fig
                )

            # Draw the canvas to display the plot
            canvas.draw()

        except Exception as e:
            messagebox.showerror("Plot Error",
                               f"Failed to generate plot:\n{str(e)}\n\n{traceback.format_exc()}")
