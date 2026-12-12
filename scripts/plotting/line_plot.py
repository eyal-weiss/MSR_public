#!/usr/bin/env python3
"""
Line Plot Generator for CSV Data

This script generates line plots from CSV data with support for grouping, filtering,
and customization. Can be used standalone or integrated with GUI applications.

Usage (Standalone):
    python3 scripts/plotting/line_plot.py --csv data.csv --x-col Time --y-col Cost --group-by Planner

Usage (Module):
    from scripts.plotting.line_plot import generate_line_plot
    generate_line_plot(csv_file="data.csv", x_col="Time", y_col="Cost", group_by="Planner")
"""

import argparse
import os
import sys
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.figure import Figure


def generate_line_plot(
    csv_file=None,
    csv_data=None,
    x_col=None,
    y_col=None,
    group_by=None,
    filters=None,
    plot_config_df=None,
    title="Line Plot",
    xlabel=None,
    ylabel=None,
    title_fontsize=14,
    label_fontsize=12,
    tick_fontsize=10,
    legend_fontsize=10,
    linestyle="-",
    marker="o",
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
    Generate a line plot from CSV data.

    Parameters:
    -----------
    csv_file : str, optional
        Path to CSV file. Either csv_file or csv_data must be provided.
    csv_data : pd.DataFrame, optional
        DataFrame containing the data. Either csv_file or csv_data must be provided.
    x_col : str, optional
        Column name for x-axis data. Required if plot_config_df is not provided.
    y_col : str, optional
        Column name for y-axis data. Required if plot_config_df is not provided.
    group_by : str, optional
        Column name to group data by (creates separate lines). Required if plot_config_df is not provided.
    filters : list of dict, optional
        List of filter dictionaries with keys: 'column', 'operator', 'value'.
        Example: [{'column': 'Planner', 'operator': '==', 'value': 'Astar'}]
        Ignored if plot_config_df is provided.
    plot_config_df : pd.DataFrame, optional
        Table-based configuration with columns: Select, Plot, Use As Reference, Grouping,
        Group Label, <data columns>, Line Style, Marker, Color. When provided, this overrides
        group_by, linestyle, marker, and filters parameters. Rows with Use As Reference=True
        will be plotted as horizontal dashed reference lines instead of regular data points.
    title : str, optional
        Plot title (default: "Line Plot").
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
    linestyle : str, optional
        Line style: "-", "--", "-.", ":", "None" (default: "-").
        Ignored if plot_config_df is provided.
    marker : str, optional
        Marker style: "o", "s", "^", etc. or "None" (default: "o").
        Ignored if plot_config_df is provided.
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

        # If using custom x-axis, calculate global x-range for auto-scaling
        custom_x_min = None
        custom_x_max = None
        if x_col == "Custom":
            try:
                all_custom_x = pd.to_numeric(plot_df['Custom'], errors='coerce').dropna()
                print(f"DEBUG: All custom x values: {all_custom_x.values}")
                print(f"DEBUG: Number of valid custom x values: {len(all_custom_x)}")
                if len(all_custom_x) > 0:
                    custom_x_min = all_custom_x.min()
                    custom_x_max = all_custom_x.max()
                    print(f"DEBUG: Custom x range: {custom_x_min} to {custom_x_max}")
            except Exception as e:
                print(f"DEBUG: Error calculating custom x range: {e}")
                pass

        # Get unique group numbers
        unique_groups = sorted(plot_df['Grouping'].unique())

        for group_num in unique_groups:
            # Get all rows in this group
            group_rows = plot_df[plot_df['Grouping'] == group_num]

            if len(group_rows) == 0:
                continue

            # Get style from first row in group
            first_row = group_rows.iloc[0]
            group_label = first_row['Group Label']
            line_style = first_row['Line Style']
            marker_style = first_row['Marker']
            color = first_row['Color']
            use_as_reference = first_row.get('Use As Reference', False)

            # Handle marker "None" value
            if marker_style == "None":
                marker_style = ""

            # Handle "Auto (Goal Found)" marker - will be processed per-point later
            auto_marker_mode = marker_style == "Auto (Goal Found)"
            if auto_marker_mode:
                marker_style = ""  # Will be set per point

            # Get row indices from the config to extract corresponding data from df
            # Assuming plot_config_df has same number of rows as df and same order
            group_indices = group_rows.index.tolist()

            # Check if this should be plotted as a reference line
            if use_as_reference:
                # Plot as horizontal dashed reference line(s)
                # Get y-values for reference lines
                y_values = df.iloc[group_indices][y_col].values

                # Get unique non-NaN numeric values
                valid_y_values = []
                for y_val in y_values:
                    try:
                        if pd.notna(y_val):
                            y_float = float(y_val)
                            if not np.isnan(y_float):
                                valid_y_values.append(y_float)
                    except (ValueError, TypeError):
                        # Skip non-numeric values
                        pass

                # Plot each unique y-value as a horizontal line
                if valid_y_values:
                    unique_y_values = np.unique(valid_y_values)
                    for y_val in unique_y_values:
                        ax.axhline(y=y_val,
                                 color=color,
                                 linestyle='--',
                                 linewidth=2.0,
                                 label=f"{group_label} (ref={y_val:.2f})",
                                 alpha=0.8,
                                 zorder=10)  # Ensure it's drawn on top
            else:
                # Regular plot (not a reference line)
                # Determine x-axis data source
                if x_col == "Custom":
                    # Use Custom column values from plot_config_df
                    x_values = group_rows['Custom'].values
                    # Convert to numeric, skip non-numeric values
                    try:
                        x_values = pd.to_numeric(x_values, errors='coerce')
                    except:
                        pass
                    y_values = df.iloc[group_indices][y_col].values

                    # Create a combined DataFrame
                    plot_data = pd.DataFrame({'x': x_values, 'y': y_values})
                    plot_data = plot_data.dropna()

                    # Aggregate y-values for duplicate x-values (take mean)
                    plot_data = plot_data.groupby('x', as_index=False).agg({'y': 'mean'})
                    plot_data = plot_data.sort_values(by='x')

                    print(f"DEBUG: Group {group_num} ({group_label}) - Plotting {len(plot_data)} points")
                    print(f"DEBUG: X values: {plot_data['x'].values}")
                    print(f"DEBUG: Y values: {plot_data['y'].values}")

                    # Plot this group
                    ax.plot(plot_data['x'], plot_data['y'],
                            label=group_label,
                            color=color,
                            linestyle=line_style,
                            marker=marker_style)
                else:
                    # Use regular column from df
                    group_data = df.iloc[group_indices].sort_values(by=x_col)

                    if auto_marker_mode:
                        # Auto (Goal Found) mode: plot line without markers, then add markers per point
                        # Drop rows with null y-values so lines connect properly
                        plot_data = group_data[[x_col, y_col]].dropna()
                        ax.plot(plot_data[x_col], plot_data[y_col],
                                label=group_label,
                                color=color,
                                linestyle=line_style,
                                marker='')  # No markers on line

                        # Add markers based on Goal Found column
                        if 'Goal Found' in df.columns:
                            goal_found_values = df.iloc[group_indices]['Goal Found'].values
                            x_vals = group_data[x_col].values
                            y_vals = group_data[y_col].values

                            for i, (x_val, y_val, gf) in enumerate(zip(x_vals, y_vals, goal_found_values)):
                                # Skip null y-values
                                if pd.isna(y_val):
                                    continue
                                # Determine marker based on goal found value
                                # Numeric: 1 = success (o), else = failure (x)
                                # Boolean: True = success (o), False = failure (x)
                                try:
                                    if pd.notna(gf):
                                        gf_num = float(gf)
                                        point_marker = 'o' if gf_num == 1 else 'x'
                                    else:
                                        point_marker = 'x'
                                except (ValueError, TypeError):
                                    # Handle boolean or string values
                                    if str(gf).lower() in ['true', '1', 'yes']:
                                        point_marker = 'o'
                                    else:
                                        point_marker = 'x'

                                ax.plot(x_val, y_val, marker=point_marker, color=color,
                                       markersize=8, linestyle='')
                        else:
                            # No Goal Found column - default to 'o'
                            # Drop rows with null y-values
                            plot_data = group_data[[x_col, y_col]].dropna()
                            ax.plot(plot_data[x_col], plot_data[y_col],
                                    marker='o', color=color, linestyle='')
                    else:
                        # Standard plotting with uniform marker
                        # Drop rows with null y-values so lines connect properly
                        plot_data = group_data[[x_col, y_col]].dropna()
                        ax.plot(plot_data[x_col], plot_data[y_col],
                                label=group_label,
                                color=color,
                                linestyle=line_style,
                                marker=marker_style)
    else:
        # Traditional parameter-based mode
        # Handle marker "None" value
        if marker == "None":
            marker = ""

        # Group data and plot
        unique_groups = sorted(df[group_by].unique())

        for idx, group_val in enumerate(unique_groups):
            group_df = df[df[group_by] == group_val].sort_values(by=x_col)
            color = default_colors[idx % len(default_colors)]

            # Drop rows with null y-values so lines connect properly
            plot_data = group_df[[x_col, y_col]].dropna()
            ax.plot(plot_data[x_col], plot_data[y_col],
                    label=f"{group_by}={group_val}",
                    color=color,
                    linestyle=linestyle,
                    marker=marker)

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
        ax.grid(True, alpha=0.3)

    # Set axis limits if provided, or use auto-calculated limits for custom x-axis
    if xlim is not None:
        ax.set_xlim(xlim)
    elif plot_config_df is not None and x_col == "Custom" and custom_x_min is not None and custom_x_max is not None:
        # Auto-set x-limits with 5% margin on each side for custom x-axis
        x_range = custom_x_max - custom_x_min
        if x_range > 0:
            margin = x_range * 0.05
            ax.set_xlim(custom_x_min - margin, custom_x_max + margin)
        else:
            # Single point or all same value - add fixed margin
            ax.set_xlim(custom_x_min - 1, custom_x_max + 1)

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
    """Command-line interface for the line plot generator."""
    parser = argparse.ArgumentParser(
        description="Generate line plots from CSV data",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Basic line plot
  python3 scripts/plotting/line_plot.py --csv data.csv --x-col Time --y-col Cost --group-by Planner

  # With custom styling
  python3 scripts/plotting/line_plot.py --csv data.csv --x-col PA_Number_of_Links --y-col Total_Runtime_s \\
      --group-by Robot_Type --title "Runtime vs PA Links" --marker "^" --linestyle "--"

  # With filters and save
  python3 scripts/plotting/line_plot.py --csv data.csv --x-col Scale --y-col Nodes_Expanded \\
      --group-by Planner --filter "Planner==Astar" --output plot.png
        """
    )

    # Required arguments
    parser.add_argument('--csv', required=True, help='Path to CSV file')
    parser.add_argument('--x-col', required=True, help='Column name for x-axis')
    parser.add_argument('--y-col', required=True, help='Column name for y-axis')
    parser.add_argument('--group-by', required=True, help='Column name to group by')

    # Optional arguments
    parser.add_argument('--filter', action='append', help='Filter in format "column==value" (can be repeated)')
    parser.add_argument('--title', default='Line Plot', help='Plot title (default: "Line Plot")')
    parser.add_argument('--xlabel', help='X-axis label (default: x-col name)')
    parser.add_argument('--ylabel', help='Y-axis label (default: y-col name)')
    parser.add_argument('--title-fontsize', type=int, default=14, help='Title font size (default: 14)')
    parser.add_argument('--label-fontsize', type=int, default=12, help='Axis label font size (default: 12)')
    parser.add_argument('--tick-fontsize', type=int, default=10, help='Tick label font size (default: 10)')
    parser.add_argument('--legend-fontsize', type=int, default=10, help='Legend font size (default: 10)')
    parser.add_argument('--linestyle', default='-', choices=['-', '--', '-.', ':', 'None'],
                       help='Line style (default: "-")')
    parser.add_argument('--marker', default='o',
                       help='Marker style: o, s, ^, v, <, >, d, *, +, x, None (default: "o")')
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
        fig, ax = generate_line_plot(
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
            linestyle=args.linestyle,
            marker=args.marker,
            grid=not args.no_grid,
            output_file=args.output,
            output_format=args.format,
            dpi=args.dpi
        )

        # Always show plot in external window
        plt.show()

        return 0

    except Exception as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
