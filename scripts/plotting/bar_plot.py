#!/usr/bin/env python3
"""
Bar Plot Generator for CSV Data

This script generates bar plots from CSV data with support for grouping, filtering,
and customization. Can be used standalone or integrated with GUI applications.

Usage (Standalone):
    python3 scripts/plotting/bar_plot.py --csv data.csv --x-col Robot_Type --y-col Runtime --group-by Planner

Usage (Module):
    from scripts.plotting.bar_plot import generate_bar_plot
    generate_bar_plot(csv_file="data.csv", x_col="Robot_Type", y_col="Runtime", group_by="Planner")
"""

import argparse
import os
import sys
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.figure import Figure


def generate_bar_plot(
    csv_file=None,
    csv_data=None,
    x_col=None,
    y_col=None,
    group_by=None,
    filters=None,
    plot_config_df=None,
    title="Bar Plot",
    xlabel=None,
    ylabel=None,
    title_fontsize=14,
    label_fontsize=12,
    tick_fontsize=10,
    legend_fontsize=10,
    bar_width=0.8,
    grid=True,
    xlim=None,
    ylim=None,
    xticks=None,
    yticks=None,
    ax=None,
    fig=None,
    output_file=None,
    output_format="png",
    dpi=300
):
    """
    Generate a bar plot from CSV data.

    Parameters:
    -----------
    csv_file : str, optional
        Path to CSV file. Either csv_file or csv_data must be provided.
    csv_data : pd.DataFrame, optional
        DataFrame containing the data. Either csv_file or csv_data must be provided.
    x_col : str, optional
        Column name for x-axis data (categorical). Required if plot_config_df is not provided.
    y_col : str, optional
        Column name for y-axis data (numeric). Required if plot_config_df is not provided.
    group_by : str, optional
        Column name to group data by (creates grouped bars). Required if plot_config_df is not provided.
    filters : list of dict, optional
        List of filter dictionaries with keys: 'column', 'operator', 'value'.
        Example: [{'column': 'Planner', 'operator': '==', 'value': 'Astar'}]
        Ignored if plot_config_df is provided.
    plot_config_df : pd.DataFrame, optional
        Table-based configuration with columns: Select, Plot, Grouping, Group Label,
        <data columns>, Line Style, Marker, Color. When provided, this overrides
        group_by, linestyle, marker, and filters parameters.
    title : str, optional
        Plot title (default: "Bar Plot").
    xlabel : str, optional
        X-axis label (defaults to x_col name).
    ylabel : str, optional
        Y-axis label (defaults to y_col name).
    title_fontsize : int, optional
        Font size for title (default: 14).
    label_fontsize : int, optional
        Font size for axis labels (default: 12).
    tick_fontsize : int, optional
        Font size for tick labels (default: 10).
    legend_fontsize : int, optional
        Font size for legend (default: 10).
    bar_width : float, optional
        Width of bars (default: 0.8).
    grid : bool, optional
        Whether to show grid (default: True).
    xlim : tuple, optional
        X-axis limits as (min, max). If None, uses automatic limits.
    ylim : tuple, optional
        Y-axis limits as (min, max). If None, uses automatic limits.
    xticks : list, optional
        X-axis tick positions. If None, uses automatic ticks.
    yticks : list, optional
        Y-axis tick positions. If None, uses automatic ticks.
    ax : matplotlib.axes.Axes, optional
        Existing axes to plot on. If None, creates new figure.
    fig : matplotlib.figure.Figure, optional
        Existing figure to use. Only used if ax is also provided.
    output_file : str, optional
        Path to save the plot. If None, plot is not saved.
    output_format : str, optional
        Format for saving: "png", "svg", "pdf", etc. (default: "png").
    dpi : int, optional
        DPI for saved image (default: 300).

    Returns:
    --------
    tuple : (fig, ax)
        The matplotlib figure and axes objects.

    Raises:
    -------
    ValueError
        If required parameters are missing or invalid.
    FileNotFoundError
        If csv_file is specified but doesn't exist.
    """
    # Load data
    if csv_data is not None:
        df = csv_data.copy()
    elif csv_file is not None:
        if not os.path.exists(csv_file):
            raise FileNotFoundError(f"CSV file not found: {csv_file}")
        df = pd.read_csv(csv_file)
    else:
        raise ValueError("Either csv_file or csv_data must be provided")

    # Check if using table-based configuration
    if plot_config_df is not None:
        # Validate x_col and y_col are still required
        if x_col is None or y_col is None:
            raise ValueError("x_col and y_col parameters are required even when using plot_config_df")

        # Handle Custom x-axis option
        if x_col == "Custom":
            if 'Custom' not in plot_config_df.columns:
                raise ValueError("Custom x-axis selected but 'Custom' column not found in plot_config_df")
            # Custom x-axis will be handled during plotting
        else:
            if x_col not in df.columns:
                raise ValueError(f"X column '{x_col}' not found in data. Available columns: {list(df.columns)}")

        if y_col not in df.columns:
            raise ValueError(f"Y column '{y_col}' not found in data. Available columns: {list(df.columns)}")

        # Use table-based configuration - no further validation needed here
        # Filtering and grouping will be handled by plot_config_df
        pass
    else:
        # Traditional parameter-based configuration
        # Validate required parameters
        if x_col is None or y_col is None or group_by is None:
            raise ValueError("x_col, y_col, and group_by parameters are required")

        if x_col not in df.columns:
            raise ValueError(f"X column '{x_col}' not found in data. Available columns: {list(df.columns)}")
        if y_col not in df.columns:
            raise ValueError(f"Y column '{y_col}' not found in data. Available columns: {list(df.columns)}")
        if group_by not in df.columns:
            raise ValueError(f"Group by column '{group_by}' not found in data. Available columns: {list(df.columns)}")

        # Apply filters
        if filters:
            for filter_dict in filters:
                col = filter_dict.get('column')
                op = filter_dict.get('operator', '==')
                val = filter_dict.get('value')

                if col and col in df.columns and val is not None:
                    try:
                        # Try numeric comparison
                        try:
                            val_numeric = float(val)
                            if op == "==":
                                df = df[df[col] == val_numeric]
                            elif op == "!=":
                                df = df[df[col] != val_numeric]
                            elif op == ">":
                                df = df[df[col] > val_numeric]
                            elif op == "<":
                                df = df[df[col] < val_numeric]
                            elif op == ">=":
                                df = df[df[col] >= val_numeric]
                            elif op == "<=":
                                df = df[df[col] <= val_numeric]
                        except (ValueError, TypeError):
                            # String comparison
                            if op == "==":
                                df = df[df[col] == val]
                            elif op == "!=":
                                df = df[df[col] != val]
                    except Exception as e:
                        print(f"Warning: Filter error on column '{col}': {e}")

        if len(df) == 0:
            raise ValueError("No data remaining after applying filters")

    # Set default labels
    if xlabel is None:
        xlabel = x_col if x_col != "Custom" else "Custom X-Axis"
    if ylabel is None:
        ylabel = y_col

    # Create or use existing axes
    if ax is None:
        if fig is None:
            fig = plt.figure(figsize=(10, 6))
        ax = fig.add_subplot(111)
        created_new_figure = True
    else:
        created_new_figure = False
        # Store axes position before clearing to preserve layout
        axes_position = ax.get_position()
        ax.clear()
        # Restore axes position after clearing
        ax.set_position(axes_position)
        if fig is None and hasattr(ax, 'figure'):
            fig = ax.figure

    # Define default colors for groups
    default_colors = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728', '#9467bd',
                      '#8c564b', '#e377c2', '#7f7f7f', '#bcbd22', '#17becf']

    # Plot based on configuration mode
    if plot_config_df is not None:
        # Table-based configuration mode
        # Filter to rows where Plot==True
        plot_df = plot_config_df[plot_config_df['Plot'] == True].copy()

        if len(plot_df) == 0:
            raise ValueError("No rows selected for plotting (Plot column is False for all rows)")

        # Get row indices to filter actual data
        plot_indices = plot_df.index.tolist()
        filtered_df = df.iloc[plot_indices].copy()

        # Get unique groups and x values
        unique_groups = sorted(plot_df['Grouping'].unique())

        # Handle Custom x-axis
        if x_col == "Custom":
            # Get unique custom x-values from plot_df
            custom_x_values = plot_df.loc[plot_indices, 'Custom'].unique()
            # Try to sort numerically, fall back to string sort if not numeric
            try:
                unique_x_vals = sorted(custom_x_values, key=lambda x: float(x) if x != '' else float('inf'))
            except (ValueError, TypeError):
                unique_x_vals = sorted([str(x) for x in custom_x_values])
        else:
            unique_x_vals = sorted(filtered_df[x_col].unique())

        # Calculate bar positions
        num_groups = len(unique_groups)
        bar_width_per_group = bar_width / num_groups if num_groups > 0 else bar_width

        # Plot bars for each group
        for idx, group_num in enumerate(unique_groups):
            # Get rows in this group from config
            group_config_rows = plot_df[plot_df['Grouping'] == group_num]
            group_indices = group_config_rows.index.tolist()
            group_df = df.iloc[group_indices]

            # Get style from first row in group
            first_row = group_config_rows.iloc[0]
            group_label = first_row['Group Label']
            color = first_row['Color']

            # Get y-values for each x-value
            y_values = []
            for x_val in unique_x_vals:
                if x_col == "Custom":
                    # Find rows in this group with matching custom x-value
                    custom_col_values = plot_df.loc[group_indices, 'Custom']
                    matching_config_indices = custom_col_values[custom_col_values == x_val].index.tolist()
                    if len(matching_config_indices) > 0:
                        # Get corresponding y-values from df, dropping nulls
                        matching_y_values = df.loc[matching_config_indices, y_col].dropna()
                        if len(matching_y_values) > 0:
                            y_values.append(matching_y_values.mean())
                        else:
                            y_values.append(np.nan)  # Use NaN for missing data
                    else:
                        y_values.append(np.nan)
                else:
                    matching_rows = group_df[group_df[x_col] == x_val]
                    if len(matching_rows) > 0:
                        # Take mean if multiple values, dropping nulls
                        valid_y = matching_rows[y_col].dropna()
                        if len(valid_y) > 0:
                            y_values.append(valid_y.mean())
                        else:
                            y_values.append(np.nan)
                    else:
                        y_values.append(np.nan)

            # Calculate x positions for this group
            x_positions = np.arange(len(unique_x_vals)) + idx * bar_width_per_group

            # Convert to numpy array for proper NaN handling
            y_values_arr = np.array(y_values, dtype=float)

            # matplotlib's bar() handles NaN by not drawing the bar
            ax.bar(x_positions,
                   y_values_arr,
                   bar_width_per_group,
                   label=group_label,
                   color=color)

        # Set x-tick positions and labels
        ax.set_xticks(np.arange(len(unique_x_vals)) + bar_width / 2 - bar_width_per_group / 2)
        ax.set_xticklabels([str(x) for x in unique_x_vals], rotation=45, ha='right')
    else:
        # Traditional parameter-based mode
        # Group data
        unique_groups = sorted(df[group_by].unique())
        unique_x_vals = sorted(df[x_col].unique())

        # Calculate bar positions
        num_groups = len(unique_groups)
        bar_width_per_group = bar_width / num_groups if num_groups > 0 else bar_width

        # Plot bars for each group
        for idx, group_val in enumerate(unique_groups):
            group_df = df[df[group_by] == group_val]
            color = default_colors[idx % len(default_colors)]

            # Get y-values for each x-value
            y_values = []
            for x_val in unique_x_vals:
                matching_rows = group_df[group_df[x_col] == x_val]
                if len(matching_rows) > 0:
                    # Take mean if multiple values, dropping nulls
                    valid_y = matching_rows[y_col].dropna()
                    if len(valid_y) > 0:
                        y_values.append(valid_y.mean())
                    else:
                        y_values.append(np.nan)
                else:
                    y_values.append(np.nan)

            # Calculate x positions for this group
            x_positions = np.arange(len(unique_x_vals)) + idx * bar_width_per_group

            # Convert to numpy array for proper NaN handling
            y_values_arr = np.array(y_values, dtype=float)

            ax.bar(x_positions,
                   y_values_arr,
                   bar_width_per_group,
                   label=f"{group_by}={group_val}",
                   color=color)

        # Set x-tick positions and labels
        ax.set_xticks(np.arange(len(unique_x_vals)) + bar_width / 2 - bar_width_per_group / 2)
        ax.set_xticklabels([str(x) for x in unique_x_vals], rotation=45, ha='right')

    # Set labels and title
    ax.set_xlabel(xlabel, fontsize=label_fontsize)
    ax.set_ylabel(ylabel, fontsize=label_fontsize)
    ax.set_title(title, fontsize=title_fontsize)
    ax.tick_params(axis='both', labelsize=tick_fontsize)

    # Add legend if there are any groups plotted
    handles, labels = ax.get_legend_handles_labels()
    if len(handles) > 0:
        ax.legend(fontsize=legend_fontsize)

    # Add grid
    if grid:
        ax.grid(True, alpha=0.3, axis='y')

    # Set axis limits if provided
    if xlim is not None:
        ax.set_xlim(xlim)
    if ylim is not None:
        ax.set_ylim(ylim)

    # Set ticks if provided
    if xticks is not None:
        ax.set_xticks(xticks)
    if yticks is not None:
        ax.set_yticks(yticks)

    # Disable scientific notation on axes - use plain format instead
    ax.ticklabel_format(style='plain', axis='both')

    # Tight layout - only apply if we created a new figure (not using existing canvas)
    if fig and created_new_figure:
        fig.tight_layout()

    # Save if output file specified
    if output_file and fig:
        fig.savefig(output_file, format=output_format, dpi=dpi, bbox_inches='tight')
        print(f"Plot saved to: {output_file}")

    return fig, ax


def main():
    """Command-line interface for the bar plot generator."""
    parser = argparse.ArgumentParser(
        description="Generate bar plots from CSV data",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Basic bar plot
  python3 scripts/plotting/bar_plot.py --csv data.csv --x-col Robot_Type --y-col Runtime --group-by Planner

  # With custom styling
  python3 scripts/plotting/bar_plot.py --csv data.csv --x-col PA_Number_of_Links --y-col Memory_Usage_MB \\
      --group-by Planner --title "Memory Usage by PA Links" --bar-width 0.7

  # With filters and save
  python3 scripts/plotting/bar_plot.py --csv data.csv --x-col Scale --y-col Nodes_Expanded \\
      --group-by Heuristic --filter "Use_Roadmap==False" --output plot.svg --format svg
        """
    )

    # Required arguments
    parser.add_argument('--csv', required=True, help='Path to CSV file')
    parser.add_argument('--x-col', required=True, help='Column name for x-axis (categorical)')
    parser.add_argument('--y-col', required=True, help='Column name for y-axis (numeric)')
    parser.add_argument('--group-by', required=True, help='Column name to group by')

    # Optional arguments
    parser.add_argument('--filter', action='append', help='Filter in format "column==value" (can be repeated)')
    parser.add_argument('--title', default='Bar Plot', help='Plot title (default: "Bar Plot")')
    parser.add_argument('--xlabel', help='X-axis label (default: x-col name)')
    parser.add_argument('--ylabel', help='Y-axis label (default: y-col name)')
    parser.add_argument('--title-fontsize', type=int, default=14, help='Title font size (default: 14)')
    parser.add_argument('--label-fontsize', type=int, default=12, help='Axis label font size (default: 12)')
    parser.add_argument('--tick-fontsize', type=int, default=10, help='Tick label font size (default: 10)')
    parser.add_argument('--legend-fontsize', type=int, default=10, help='Legend font size (default: 10)')
    parser.add_argument('--bar-width', type=float, default=0.8, help='Bar width (default: 0.8)')
    parser.add_argument('--no-grid', action='store_true', help='Disable grid')
    parser.add_argument('--output', '-o', help='Output file path (e.g., plot.png, plot.svg)')
    parser.add_argument('--format', default='png', choices=['png', 'svg', 'pdf', 'jpg'],
                       help='Output format (default: png)')
    parser.add_argument('--dpi', type=int, default=300, help='DPI for output image (default: 300)')

    args = parser.parse_args()

    # Parse filters
    filters = []
    if args.filter:
        for f in args.filter:
            # Parse filter format: "column operator value"
            for op in ['==', '!=', '>=', '<=', '>', '<']:
                if op in f:
                    parts = f.split(op)
                    if len(parts) == 2:
                        filters.append({
                            'column': parts[0].strip(),
                            'operator': op,
                            'value': parts[1].strip()
                        })
                    break

    try:
        # Generate plot
        fig, ax = generate_bar_plot(
            csv_file=args.csv,
            x_col=args.x_col,
            y_col=args.y_col,
            group_by=args.group_by,
            filters=filters if filters else None,
            title=args.title,
            xlabel=args.xlabel,
            ylabel=args.ylabel,
            title_fontsize=args.title_fontsize,
            label_fontsize=args.label_fontsize,
            tick_fontsize=args.tick_fontsize,
            legend_fontsize=args.legend_fontsize,
            bar_width=args.bar_width,
            grid=not args.no_grid,
            output_file=args.output,
            output_format=args.format,
            dpi=args.dpi
        )

        # Show plot if not saving to file
        if not args.output:
            plt.show()

        return 0

    except Exception as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
