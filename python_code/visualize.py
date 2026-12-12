from shapely import Polygon, Point
import pickle
import os
import matplotlib.pyplot as plt
import numpy as np
import imageio
import copy
# from Environment.MultiStableRobot import MSR_Kinematic_Model
from .Environment.Environment import Environment
from .Algorithms.Robots import MSR_Kinematic_Model
import tkinter as tk
import math
from matplotlib.patches import Circle

class Visualizer:
    # Other methods remain unchanged...
    def visualize_scenario(self,robot = None,env = None,axes = None,goal_position = None, goal_orientation = None, goal_radius = None, goal_angle_tolerence = None):
        self.clear(axes)
        self.visualize_environment(env=env,visualize_start_and_goal=False,axes=axes)
        self.visualize_robot(robot =robot, axes=axes)
        if goal_position is not None:
            self.plot_position_and_orientation(axes=axes, label='Goal',Position=goal_position,Orientation=goal_orientation)
        if goal_angle_tolerence is not None:
            self.visualize_goal_radius(axes=axes,goal_position=goal_position,goal_orientation=goal_orientation,goal_radius=goal_radius,angular_tolerence=goal_angle_tolerence)
        
        self.show(axes)
    # def visualize_environment(self,environment = None,axes = None):
    #     """
    #     Plot the environment, including boundaries, obstacles, and initial/goal positions.

    #     Returns:
    #         matplotlib.figure.Figure: The figure containing the environment plot.
    #     """
    #     if(axes is None):
    #         ax = self.get_curr_axes()
    #     else:
    #         ax = axes
    #     fig = ax.figure
    #     x_min, x_max = self.env.borders[0], self.env.borders[1]
    #     y_min, y_max = self.env.borders[2], self.env.borders[3]

    #     if hasattr(fig.canvas, 'get_tk_widget'):
    #         canvas = fig.canvas.get_tk_widget()
    #         canvas.create_line(x_min, y_min, x_max, y_min, fill="black")  # Bottom boundary
    #         canvas.create_line(x_min, y_max, x_max, y_max, fill="black")  # Top boundary
    #         canvas.create_line(x_min, y_min, x_min, y_max, fill="black")  # Left boundary
    #         canvas.create_line(x_max, y_min, x_max, y_max, fill="black")  # Right boundary
    #     else:
    #         ax.plot([x_min, x_max], [y_min, y_min], 'k-')  # Bottom boundary
    #         ax.plot([x_min, x_max], [y_max, y_max], 'k-')  # Top boundary
    #         ax.plot([x_min, x_min], [y_min, y_max], 'k-')  # Left boundary
    #         ax.plot([x_max, x_max], [y_min, y_max], 'k-')  # Right boundary

    #     # Plot all obstacles in the environment
    #     if environment is None:
    #         env = self.env
    #     else:
    #         env = environment
    #     if  hasattr(env, "obstacles"):
    #         for obstacle in env.obstacles:
    #             self.plot_obstacle(obstacle, ax)

    #     # Plot the initial and goal positions
    #     self.plot_initial_and_goal_positions(axes=ax)

    #     ax.set_xlabel('X')
    #     ax.set_ylabel('Y')
    #     ax.grid()
    #     ax.legend()

    #     return ax
    def visualize_polygon(self, polygon, axes,alpha = 0.2,color = "red",label=None):
        """
        Plot a polygon on the given axes.

        Args:
            polygon (Polygon): The polygon to plot.
            axes (matplotlib.axes.Axes): The axes to plot on.
        """
        x, y = polygon.exterior.xy
        if hasattr(axes.figure.canvas, 'get_tk_widget'):
            canvas = axes.figure.canvas.get_tk_widget()
            points = [(x[i], y[i]) for i in range(len(x))]
            canvas.create_polygon(points, fill=color, stipple="gray50", tags=label)
        else:
            axes.fill(x, y, color='blue', alpha=0.5)
    def plot_obstacle(self, obstacle, axes):
        """
        Plot an obstacle on the given axes.

        Args:
            obstacle (Polygon): The obstacle to plot.
            axes (matplotlib.axes.Axes): The axes to plot on.
        """
        x, y = obstacle.shape.exterior.xy
        if hasattr(axes.figure.canvas, 'get_tk_widget'):
            canvas = axes.figure.canvas.get_tk_widget()
            points = [(x[i], y[i]) for i in range(len(x))]
            canvas.create_polygon(points, fill="black", stipple="gray50")
        else:
            axes.fill(x, y, color='black', alpha=0.5)

    def plot_position_and_orientation(self, Position, Orientation=None, colorshape='ro', label='start'):
        """
        Plot a position and orientation on the current axes.

        Args:
            Position (list): The [x, y] position to plot.
            Orientation (float): The orientation in radians (optional).
            colorshape (str): The color and shape of the marker (default: 'ro').
            label (str): The label for the marker (default: 'start').

        Returns:
            list: The plot handle.
        """
        ax = self.get_curr_axes()
        if hasattr(ax.figure.canvas, 'get_tk_widget'):
            canvas = ax.figure.canvas.get_tk_widget()
            canvas.create_oval(Position[0] - 5, Position[1] - 5, Position[0] + 5, Position[1] + 5, fill=colorshape[0])
            if Orientation is not None:
                dx = 4 * Orientation[0] + Position[0]
                dy = 4 * Orientation[1] + Position[1]
                canvas.create_line(Position[0], Position[1], dx, dy, arrow=tk.LAST)
        else:
            plothandle = ax.plot(Position[0], Position[1], colorshape, label=label)
            if Orientation is not None:
                dx = 4 * Orientation[0] + Position[0]
                dy = 4 * Orientation[1] + Position[1]
                ax.annotate("", xytext=(Position[0], Position[1]), xy=(dx, dy),
                            arrowprops=dict(arrowstyle="->"))
            return plothandle

    # Other methods remain unchanged...
    """
    A class to visualize the environment, robot, and its actions.
    This class provides methods to plot the environment, obstacles, robot, and generate GIFs of the robot's actions.
    """
    def __init__(self, env:'Environment', input_file=None, OutputFileName="visualization",output_file_dir=None):
        """
        Initialize the Visualizer with the environment, input data, and optional path for robot actions.

        Args:
            env (Environment): The simulation environment.
            Input (dict): Input data containing goal and robot information.
            Path (list): Directory For saving the GIF.
        """
        
        self.input_file = input_file
        self.env = env
        self.initial_robot = self.env.initial_robot  # Initial robot is the robot in the environment
        self.current_robot = copy.deepcopy(self.initial_robot)  # Deep copy to avoid modifying the initial robot
        self.file_path = output_file_dir  # Path should be provided as an external input
        self.initial_end_effector_position = env.initial_end_effector_position
        
        self.goal_position =env.goal_position
        if input_file is not None:
            self.initial_end_effector_orientation =np.array(input_file["robot"]["base_orientation"]).flatten()
            if "goal" in input_file and "position" in input_file["goal"]:
                self.goal_position = np.array(input_file["goal"]["position"]).flatten()
        else:
            self.initial_end_effector_orientation = None

        self.goal_end_effector_orientation = env.goal_orientation
        
        self.output_file_name = OutputFileName  # Default filename for the generated GIF
        self.current_figure = None
        self.figures = []  # List to store all figures
        
    def create_new_figure(self, base_figure=None):
        """
        Create a new figure or duplicate an existing one.

        Args:
            baseFig (matplotlib.figure.Figure): Optional base figure to duplicate.

        Returns:
            matplotlib.figure.Figure: The newly created or duplicated figure.
        """
        plt.ioff()  # Turn off interactive mode to prevent showing

        if base_figure is None:
            fig = plt.figure()
            self.figures.append(fig)
            # plt.ion()  # Turn on interactive mode to display the figure
            # plt.show()  # Show the figure
        else:
            self.figures.append(copy.deepcopy(base_figure))

        self.current_figure = self.figures[-1]
        return self.current_figure

    def get_current_figure(self,figure=None):
        """
        Get the current figure. If no figure exists, create a new one.

        Returns:
            matplotlib.figure.Figure: The current figure.
        """
        
        if figure is not None:
            self.current_figure = figure
            return self.current_figure
        if self.current_figure is None:
            return self.create_new_figure()
        else:
            return self.current_figure            

    def visualize_environment(self,figure = None,env = None,axes = None,visualize_start_and_goal = True):
        """
        Plot the environment, including boundaries, obstacles, and initial/goal positions.

        Returns:
            matplotlib.figure.Figure: The figure containing the environment plot.
        """
        if axes is None:
            fig = self.get_current_figure(figure)
            ax = fig.subplots()
        else:
            ax = axes
            fig = ax.figure
        if env is None:
            env = self.env
        x_min, x_max = env.borders[0], env.borders[1]
        y_min, y_max = env.borders[2], env.borders[3]
        
        ax.set_xlim(x_min, x_max)
        ax.set_ylim(y_min, y_max)
        
        if hasattr(fig.canvas, 'get_tk_widget') and False:
            # Plot the boundaries as infinite walls on a Tkinter canvas
            canvas = figure.axes
            canvas.create_line(x_min, y_min, x_max, y_min, fill="black")  # Bottom boundary
            canvas.create_line(x_min, y_max, x_max, y_max, fill="black")  # Top boundary
            canvas.create_line(x_min, y_min, x_min, y_max, fill="black")  # Left boundary
            canvas.create_line(x_max, y_min, x_max, y_max, fill="black")  # Right boundary
        else:
            # Plot the boundaries on a regular matplotlib figure
            ax.plot([x_min, x_max], [y_min, y_min], 'k-')  # Bottom boundary
            ax.plot([x_min, x_max], [y_max, y_max], 'k-')  # Top boundary
            ax.plot([x_min, x_min], [y_min, y_max], 'k-')  # Left boundary
            ax.plot([x_max, x_max], [y_min, y_max], 'k-')  # Right boundary
        for obstacle in env.obstacles:
            self.plot_obstacle(obstacle, ax)       

        # Plot the initial and goal positions
        if visualize_start_and_goal:
            self.plot_initial_and_goal_positions(axes=ax)

        ax.set_xlabel('X')
        ax.set_ylabel('Y')
        ax.grid()
        ax.legend()

        return ax

    def plot_initial_and_goal_positions(self,axes):
        """
        Plot the initial and goal positions with their orientations.
        """
        if self.initial_end_effector_position is not None:
            self.plot_position_and_orientation(self.initial_end_effector_position, self.initial_end_effector_orientation, colorshape='go', label='Initial End-Effector',axes=axes)
        if self.goal_position is not None:
            self.plot_position_and_orientation(self.goal_position, self.goal_end_effector_orientation, colorshape='ro', label='Goal Pose',axes=axes)

    def get_curr_axes(self,figure=None):
        """
        Get the current axes of the current figure. If no axes exist, create new ones.

        Returns:
            matplotlib.axes.Axes: The current axes.
        """
        if figure is None and self.current_figure is None:
            fig = self.create_new_figure()
            return fig.subplots()
        elif figure is not None:
            if len(figure.axes) == 0:
                self.current_figure = figure
                return figure.subplots()
            else:
                return figure.axes[0]
        elif len(self.current_figure.axes) == 0:
            return self.current_figure.subplots()
        else:
            return self.current_figure.axes[0]
    def plot_link_states(self, robot):
        links = robot.links
        all_positions = robot.get_link_position_rotation()[2]
        for i, link in enumerate(links):
            if i == 0:
                self.plot_position_and_orientation(all_positions[i], colorshape='go', label='base')
                position = robot.initial_base_position
                direction = [0, 1, 0]
            else:
                position, rotation, _ = robot.get_link_position_rotation(i - 1)
                # Calculate the direction vector
                direction = rotation @ np.array([0, 1, 0])
            
            # Plot a thick line at the position in the direction of the calculated vector
            self.get_curr_axes().plot(
            [position[0], position[0] + robot.link_radius * direction[0]],
            [position[1], position[1] + robot.link_radius * direction[1]],
            'k-', linewidth=2
            )
            self.get_curr_axes().plot(
            [position[0], position[0] - robot.link_radius * direction[0]],
            [position[1], position[1] - robot.link_radius * direction[1]],
            'k-', linewidth=2
            )
            
            # Add bold large text above each link to show its state
            if link.is_bent_left:
                state_text = "BL"  # Assuming `link` has a `state` attribute
            elif link.is_bent_right:
                state_text = "BR" 
            elif link.is_extended:
                state_text = "E"
            else:
                state_text = "C"
            state_text = f"{i}:{state_text}"
            link_middle = (all_positions[i] + all_positions[i + 1]) / 2 if i < len(all_positions) - 1 else all_positions[i]
            self.get_curr_axes().text(
            link_middle[0]+0.75*direction[0], link_middle[1] + 0.75*direction[1], state_text,
            fontsize=12, fontweight='bold', color='black', ha='center'
            )
            # Plot two-sided arrows representing the length of the link
            if i < len(all_positions) - 1:

                start = all_positions[i]

                end = all_positions[i + 1]
                direction = end-start
                direction = direction / np.linalg.norm(direction)
                # Calculate the perpendicular direction vector
                perpendicular_direction = np.array([-direction[1], direction[0]])
                perpendicular_direction = perpendicular_direction / np.linalg.norm(perpendicular_direction)


                mid_point = (start + end) / 2
                self.get_curr_axes().annotate(
                    "", xy=start[:2], xytext=end[:2],
                    arrowprops=dict(arrowstyle="<->", color='r', lw=1.5)
                )
                # Add text slightly below the link to indicate its length
                link_length = np.linalg.norm(end - start)
                self.get_curr_axes().text(
                    mid_point[0], mid_point[1] - 1, f"{link_length:.2f}",
                    fontsize=10, fontweight='bold', color='k', ha='center'
                )
        end_effector_position, end_effector_orientation = robot.get_end_effector_position_orientation()
        self.plot_position_and_orientation(end_effector_position, end_effector_orientation, colorshape='ro', label='end effector')

    def visualize_state(self,robot):
        self.visualize_environment()
        self.visualize_robot(robot)
        # self.plot_link_states(robot)
        self.get_curr_axes().grid(True)
        # self.plot_actuator_states(robot)


        self.get_curr_axes().set_aspect('equal', adjustable='box')
        plt.xlabel('X', fontsize=14)
        plt.ylabel('Y', fontsize=14)
        plt.title('Six-Link MSR State Visualization')
        self.get_curr_axes().legend()
        self.show()
    def clear_robot(self,figure=None):
        """
        Clear the robot plot elements from the current axes.
        """
        ax = self.get_curr_axes(figure)
        if hasattr(ax.figure, '_robot_plot_elements'):
            for element in ax.figure._robot_plot_elements:
                element.remove()
                ax.figure._robot_plot_elements = []
        
        # Clear robot-related legend entries
        handles, labels = ax.get_legend_handles_labels()
        filtered_handles = []
        filtered_labels = []
        
        robot_labels = ['robot', 'end effector', 'actuator', '_robot_shape']
        for handle, label in zip(handles, labels):
            if label not in robot_labels:
                filtered_handles.append(handle)
                filtered_labels.append(label)
        
        if filtered_handles:
            ax.legend(filtered_handles, filtered_labels)
        else:
            ax.legend().set_visible(False)
        
        plt.draw()
    def visualize_edge(self,current_state,previous_state,robot=None,color='b',figure = None,axes=None,link = None):
        if axes is None:
            axes = self.get_curr_axes(figure)

        # Plot both robots in a semi-opaque way
        if previous_state is not None:
            self.visualize_robot(robot=previous_state, color=color, axes=axes, alpha=0.3,show_label=False)
        if current_state is not None:
            self.visualize_robot(robot=current_state, color=color, axes=axes, alpha=0.3,show_label=False)
        if link is not None:
            prev_shape = previous_state.links[link].get_vertices()
            curr_shape = current_state.links[link].get_vertices()
            prev_centroid = Polygon(prev_shape).centroid
            curr_centroid = Polygon(curr_shape).centroid
            axes.plot(
                [prev_centroid.x, curr_centroid.x],
                [prev_centroid.y, curr_centroid.y],
                color=color,
                linestyle='-',
                linewidth=2,
                alpha=0.5,
                label=None
            )
        # Draw connecting arcs between the centroids of each pair of shapes (frustas)
        elif previous_state is not None and current_state is not None:
            # Create shapes from individual link frustas for both states
            prev_frustas = previous_state.links.get_all_frustas()
            curr_frustas = current_state.links.get_all_frustas()
            
            prev_shapes = []
            curr_shapes = []
            
            # Convert frustas to polygons
            for frusta in prev_frustas:
                if frusta is not None:
                    vertices = frusta.get_vertices()
                    if vertices is not None and len(vertices) >= 3:
                        xy_coords = vertices[:, :2]
                        prev_shapes.append(Polygon(xy_coords))
                        
            for frusta in curr_frustas:
                if frusta is not None:
                    vertices = frusta.get_vertices()
                    if vertices is not None and len(vertices) >= 3:
                        xy_coords = vertices[:, :2]
                        curr_shapes.append(Polygon(xy_coords))
            
            # Draw lines between corresponding shape centroids
            for shapes in zip(prev_shapes, curr_shapes):
                prev_centroid = shapes[0].centroid
                curr_centroid = shapes[1].centroid
                axes.plot(
                    [prev_centroid.x, curr_centroid.x],
                    [prev_centroid.y, curr_centroid.y],
                    color=color,
                    linestyle='-',
                    linewidth=2,
                    alpha=0.5,
                    label=None
                )
    def visualize_robot(self,robot=None,colorshape='bo',color='b',figure = None,axes=None,alpha = 0.7,show_label = False, label  = 'robot'):
        """
        Plot the current robot's shape on the current axes.
        
        For MSR_Actuator_Only robots, only shows actuated links (0 to current_link - 1).
        For regular MSR robots, shows all links.
        """
        if robot is not None:
            robot.update_shape()  # Update the robot's shape
        else:
            print("No robot provided to plot.")
            return
        if axes is None:
            axes = self.get_curr_axes(figure)
        
        # Create shapes from individual link frustas
        robot.forward_kinematics()  # Ensure forward kinematics is updated
        frustas = robot.links.get_all_frustas()
        shapes = []
        
        # Check if this is an actuator-only robot visualization
        # For actuator-only, we only show actuated links (0 to current_link - 1)
        is_actuator_only = hasattr(robot, '_is_actuator_only') and robot._is_actuator_only
        current_link = robot.actuator.current_link if hasattr(robot, 'actuator') else len(frustas)
        
        for idx, frusta in enumerate(frustas):
            # For actuator-only robot, skip links that haven't been actuated yet
            if is_actuator_only and idx >= current_link:
                continue
            if frusta is not None:
                vertices = frusta.get_vertices()
                if vertices is not None and len(vertices) >= 3:
                    # Create polygon from vertices (using only x, y coordinates)
                    xy_coords = vertices[:, :2]
                    from shapely.geometry import Polygon
                    polygon = Polygon(xy_coords)
                    shapes.append(polygon)
        
        if not shapes:
            print("Robot has no valid shapes to visualize.")
            return
        
        # Plot each shape (link)
        for id, link in enumerate(shapes):
            x, y = link.exterior.xy
            if id == 0:
                if show_label:
                    axes.fill(x, y, color=color, alpha=alpha, label=label)
                else:
                    axes.fill(x, y, color=color, alpha=alpha)
                axes.plot(x, y, color='black', linewidth=2)
            else:
                if show_label:
                    axes.fill(x, y, color=color, alpha=alpha, label=f'robot_link_{id}')
                else:
                    axes.fill(x, y, color=color, alpha=alpha)
                axes.plot(x, y, color='black', linewidth=2)
        
        # For actuator-only robot, show the next link to be actuated instead of end effector
        if is_actuator_only:
            # Show which link will be actuated next
            if current_link < len(robot.links):
                # Get the position where the next link will be placed
                actuator_position = robot.get_actuator_position()
                if show_label:
                    self.plot_position_and_orientation(axes=axes, Position=actuator_position, Orientation=None, 
                                                      colorshape='r^', label=f'Next Link ({current_link})')
                else:
                    self.plot_position_and_orientation(axes=axes, Position=actuator_position, Orientation=None, 
                                                      colorshape='r^', label='_nolegend_')
        else:
            # Regular MSR: show end effector and actuator
            position, orientation = robot.get_end_effector_position_orientation()
            if show_label:
                self.plot_position_and_orientation(axes=axes, Position=position, Orientation=orientation, colorshape=colorshape, label='end effector')
            else:
                self.plot_position_and_orientation(axes=axes, Position=position, Orientation=orientation, colorshape=colorshape, label='_nolegend_')
            
            actuator_position = robot.get_actuator_position()
            if show_label:
                self.plot_position_and_orientation(axes=axes, Position=actuator_position, Orientation=None, colorshape='k^', label='actuator')
            else:
                self.plot_position_and_orientation(axes=axes, Position=actuator_position, Orientation=None, colorshape='k^', label='_nolegend_')
        
        axes.grid(True)
        axes.set_aspect('equal')
        axes.set_xlabel('X', fontsize=14)
        axes.set_ylabel('Y', fontsize=14)
    def visualize_goal_radius(self, goal_robot: MSR_Kinematic_Model = None, goal_position = None, goal_orientation = None ,angular_tolerence=0,goal_radius=0, axes = None):
        if goal_robot is not None:
            goal_position, goal_orientation = goal_robot.get_end_effector_position_orientation()

        # Draw a semi opaque circle around the goal position
        if goal_position is not None and goal_radius > 0:
            circle = Circle((goal_position[0], goal_position[1]), goal_radius, color='blue', alpha=0.3)
            axes.add_patch(circle)

        # Draw two rays from the goal position at ±angular_tolerence relative to goal_orientation
        if goal_position is not None and goal_orientation is not None:
            # Project the 3D goal_orientation to 2D (using x and y components)
            base_angle = math.atan2(goal_orientation[1], goal_orientation[0])
            
            # Calculate the angles for the two rays
            angle_plus = base_angle + angular_tolerence
            angle_minus = base_angle - angular_tolerence
            
            # Define a ray length (using the goal_radius as a reference)
            ray_length = goal_radius*2

            # Compute the endpoints of the rays
            end_point_plus = (goal_position[0] + ray_length * math.cos(angle_plus),
                                goal_position[1] + ray_length * math.sin(angle_plus))
            end_point_minus = (goal_position[0] + ray_length * math.cos(angle_minus),
                                goal_position[1] + ray_length * math.sin(angle_minus))
            
            # Plot the rays
            axes.plot([goal_position[0], end_point_plus[0]], [goal_position[1], end_point_plus[1]],
                        color='red', linestyle='--', label='+ angular tolerance')
            axes.plot([goal_position[0], end_point_minus[0]], [goal_position[1], end_point_minus[1]],
                        color='red', linestyle='--', label='- angular tolerance')
# Force display update

    def plot_obstacle(self, obstacle, axes):
        """
        Plot an obstacle on the given axes.

        Args:
            obstacle (Polygon): The obstacle to plot.
            axes (matplotlib.axes.Axes): The axes to plot on.
        """

        x, y = obstacle.shape.exterior.xy
        # if hasattr(axes.figure.canvas, 'get_tk_widget'):
        #     canvas = axes.figure.canvas.get_tk_widget()
        #     points = [(x[i], y[i]) for i in range(len(x))]
        #     canvas.create_polygon(points, outline="black", fill="gray", stipple="gray50")
        # else:
        if hasattr(axes, 'axes'):
            axes = axes.axes  # Get the first axes if multiple exist
        axes.fill(x, y, color='black', alpha=0.5)

    def clear_figures(self):
        """
        Clear all stored figures and reset the current figure.
        """
        self.current_figure = None
        self.figures = []

    def set_limits(self,limits = None):
        """
        Set the x and y limits for the current axes.

        Args:
            xlimits (list): The x-axis limits [xmin, xmax].
            ylimits (list): The y-axis limits [ymin, ymax].
        """
        if limits is not None:
            xlimits =[limits[0], limits[1]]
            ylimits = [limits[2], limits[3]]
        else:                
            xlimits = [self.env.borders[0], self.env.borders[1]]
            ylimits = [self.env.borders[2], self.env.borders[3]]
        ax = self.get_curr_axes()
        ax.set_xlim(xlimits)
        ax.set_ylim(ylimits)
    def clear(self,axes):
        if hasattr(axes, 'cla'):
            # Assume it's a Matplotlib Axes object
            axes.cla()
        elif hasattr(axes, 'delete'):
            # Assume it's a Tkinter canvas or similar widget
            axes.delete("all")
        if hasattr(axes, 'figure') and hasattr(axes.figure, 'canvas'):
            axes.figure.canvas.draw_idle()
    def show(self,axes = None):
        """
        Display all figures.
        """
        if axes is not None and hasattr(axes.figure, 'canvas'):
            axes.legend()
            axes.figure.canvas.draw()
            
        else:
            plt.legend()
            plt.draw()

        plt.pause(0.1)  # Pause to allow the figure to update

    def reset_robot(self):
        """
        Reset the robot to its initial state.
        """
        self.current_robot = copy.deepcopy(self.initial_robot)
    def close_figs(self):
        """
        Close all figures.
        """
        for fig in self.figures:
            plt.close(fig)
        self.clear_figures()
        self.current_figure = None
        self.figures = []
    
    def visualize_actions(self,robot,actions,filename=None,limits = None, states=None, roadmap_path=None, roadmap_nodes=None, roadmap_edges=None):
        """
        Visualize the robot's actions by plotting each step and generating a GIF.

        Args:
            robot: Initial robot state
            actions: List of actions to visualize
            filename: Output filename for GIF
            limits: Plot limits [xmin, xmax, ymin, ymax]
            states: Optional list of state tuples (link_states, actuator_link, actuator_oriented_right)
                   If provided, robot will be initialized from state instead of using do_action
            roadmap_path: Optional list of waypoint poses from hierarchical planning
            roadmap_nodes: Optional list of all roadmap nodes for visualization
            roadmap_edges: Optional list of edge pairs for roadmap visualization
        """
        if filename is not None:
            self.output_file_name = filename
        self.clear_figures()
        self.reset_robot()
        self.create_new_figure()
        self.visualize_environment()

        # If roadmap visualization is requested, show it in the background
        if roadmap_nodes is not None or roadmap_path is not None:
            self.visualize_roadmap_with_edges(
                roadmap_nodes=roadmap_nodes or [],
                roadmap_edges=roadmap_edges,
                roadmap_path=roadmap_path,
                axes=self.get_curr_axes(),
                node_color='lightblue',
                edge_alpha=0.3,
                path_color='orange',
                path_width=2,
                node_size=15
            )

        self.set_robot(robot)
        self.current_figure.suptitle("Start")
        self.get_curr_axes().legend()
        self.set_limits(limits)
        if actions is None:
            return
        
        index = 0
        self.save_fig(0)

        for step_idx, step in enumerate(actions):
            if step is None:
                continue
            index += 1
            self.create_new_figure()
            self.visualize_environment()

            # Add roadmap visualization to each frame if provided
            if roadmap_nodes is not None or roadmap_path is not None:
                self.visualize_roadmap_with_edges(
                    roadmap_nodes=roadmap_nodes or [],
                    roadmap_edges=roadmap_edges,
                    roadmap_path=roadmap_path,
                    axes=self.get_curr_axes(),
                    node_color='lightblue',
                    edge_alpha=0.3,
                    path_color='orange',
                    path_width=2,
                    node_size=15
                )

            # If states are provided, initialize robot from state
            # States list typically has: [initial_state, state_after_action1, state_after_action2, ...]
            # So state at index (step_idx + 1) corresponds to the result of action at step_idx
            if states is not None and (step_idx + 1) < len(states):
                state_tuple = states[step_idx + 1]  # Get state AFTER this action
                link_states, actuator_link, actuator_oriented_right = state_tuple
                
                # Create new robot with the state
                self.current_robot = robot.copy()
                self.current_robot.set_link_states(link_states)
                self.current_robot.actuator.current_link = actuator_link
                self.current_robot.actuator.is_oriented_right = actuator_oriented_right
                self.current_robot.actuator.is_oriented_left = not actuator_oriented_right
                self.current_robot.update_shape()
            else:
                # Fallback: use do_action if no states provided
                self.current_robot.do_action(step)
                self.current_robot.update_shape()
            
            self.visualize_robot(self.current_robot)
            self.current_figure.suptitle('Step ' + str(index) + ': ' + str(step))
            self.get_curr_axes().legend()
            self.set_limits(limits)
            self.save_fig(index)

        self.generate_GIF()
        self.close_figs()

    def plot_position_and_orientation(self, Position, Orientation=None, colorshape='ro', label='start',axes = None):
        """
        Plot a position and orientation on the current axes.

        Args:
            Position (list): The [x, y] position to plot.
            Orientation (float): The orientation in radians (optional).
            colorshape (str): The color and shape of the marker (default: 'ro').
            label (str): The label for the marker (default: 'start').

        Returns:
            list: The plot handle.
        """
        if axes is None:
            ax = self.get_curr_axes()
        else:
            ax = axes
        if hasattr(ax, 'axes'):
            ax = ax.axes
        if hasattr(ax, 'subplots'):
            ax = ax.subplots()
        if hasattr(ax, '__len__') and len(ax)>0:
            ax = ax[0]
        ax.plot(Position[0], Position[1], colorshape, label=label)
        if Orientation is not None:
            dx = 4*Orientation[0] + Position[0]
            dy = 4*Orientation[1] + Position[1]
        else:
            dx =Position[0]
            dy = Position[1]
            # Plot an arrow to indicate the orientation
        ax.annotate("", xytext=(Position[0], Position[1]), xy=(dx, dy),
                    arrowprops=dict(arrowstyle="->"))    
            
        return ax

    def save_fig(self, index):
        """
        Save the current figure as a PNG file.

        Args:
            index (int): The index of the frame.
        """
        if self.file_path is None:
            filename = f'/GIFs/frame_{index}.png'
            self.file_path = os.path.dirname(__file__) + '/GIFs'
            filename = os.path.dirname(__file__) + filename
        else:
            filename = self.file_path + f'/frame_{index}.png'
        if not os.path.exists(os.path.dirname(filename)):
            os.makedirs(os.path.dirname(filename))
            # Save the current figure

        plt.savefig(filename)
        
    def generate_GIF(self):
        """
        Generate a GIF from the saved frames.
        """
        dir = self.file_path 
        filenames = [dir + f'/frame_{index}.png' for index in range(len(self.figures))]
        with imageio.get_writer(dir + '/'+ self.output_file_name + '.gif', mode='I', duration=5) as writer:
            for filename in filenames:
                image = imageio.imread(filename)
                image = imageio.imread(filename)
                writer.append_data(image)
        self.delete_files_after_GIF_generation(filenames=filenames)

    def delete_files_after_GIF_generation(self, filenames):
        """
        Delete the specified files.

        Args:
            filenames (list): List of file paths to delete.
        """
        for filename in filenames:
            try:
                os.remove(filename)
            except:
                print(f"Error deleting file: {filename}. It may not exist.")
    def set_robot(self,robot):
        """
        Add the robot to the current plot.
        """
        self.current_robot = copy.deepcopy(robot)
        self.visualize_robot(self.current_robot)

    def visualize_roadmap(self, roadmap_nodes, roadmap_path=None, axes=None, node_color='lightblue',
                         node_alpha=0.5, path_color='red', path_width=2, node_size=20):
        """
        Visualize a roadmap with nodes and optional path.

        Args:
            roadmap_nodes: List of dicts with 'position' and 'orientation' keys
                          Each position is [x, y, z], orientation is [ox, oy, oz]
            roadmap_path: Optional list of dicts representing path through roadmap
                         Same format as roadmap_nodes
            axes: Matplotlib axes to plot on (uses current axes if None)
            node_color: Color for roadmap nodes
            node_alpha: Transparency for roadmap nodes
            path_color: Color for path line
            path_width: Width of path line
            node_size: Size of node markers
        """
        if axes is None:
            axes = self.get_curr_axes()

        if hasattr(axes, 'axes'):
            axes = axes.axes
        if hasattr(axes, 'subplots'):
            axes = axes.subplots()
        if hasattr(axes, '__len__') and len(axes) > 0:
            axes = axes[0]

        # Plot all roadmap nodes as small circles
        if roadmap_nodes:
            x_coords = [node['position'][0] for node in roadmap_nodes]
            y_coords = [node['position'][1] for node in roadmap_nodes]
            axes.scatter(x_coords, y_coords, c=node_color, alpha=node_alpha,
                        s=node_size, label='Roadmap nodes', zorder=1)

        # Plot path through roadmap if provided
        if roadmap_path and len(roadmap_path) > 0:
            path_x = [pose['position'][0] for pose in roadmap_path]
            path_y = [pose['position'][1] for pose in roadmap_path]
            axes.plot(path_x, path_y, color=path_color, linewidth=path_width,
                     marker='o', markersize=node_size/2, label='Roadmap path', zorder=2)

            # Mark start and goal
            if len(roadmap_path) > 0:
                start_pose = roadmap_path[0]
                goal_pose = roadmap_path[-1]
                axes.plot(start_pose['position'][0], start_pose['position'][1],
                         'go', markersize=node_size/1.5, label='Start', zorder=3)
                axes.plot(goal_pose['position'][0], goal_pose['position'][1],
                         'ro', markersize=node_size/1.5, label='Goal', zorder=3)

        axes.legend()
        return axes

    def visualize_roadmap_with_edges(self, roadmap_nodes, roadmap_edges=None, roadmap_path=None,
                                     axes=None, node_color='lightblue', edge_color='gray',
                                     edge_alpha=0.3, path_color='red', path_width=2, node_size=20):
        """
        Visualize a roadmap with nodes, edges, and optional path.

        Args:
            roadmap_nodes: List of dicts with 'position' and 'orientation' keys
            roadmap_edges: Optional list of tuples (node_idx1, node_idx2) representing edges
            roadmap_path: Optional list of dicts representing path through roadmap
            axes: Matplotlib axes to plot on
            node_color: Color for roadmap nodes
            edge_color: Color for roadmap edges
            edge_alpha: Transparency for edges
            path_color: Color for path line
            path_width: Width of path line
            node_size: Size of node markers
        """
        if axes is None:
            axes = self.get_curr_axes()

        if hasattr(axes, 'axes'):
            axes = axes.axes
        if hasattr(axes, 'subplots'):
            axes = axes.subplots()
        if hasattr(axes, '__len__') and len(axes) > 0:
            axes = axes[0]

        # Plot edges first (so they appear behind nodes)
        if roadmap_edges:
            for edge in roadmap_edges:
                idx1, idx2 = edge
                if idx1 < len(roadmap_nodes) and idx2 < len(roadmap_nodes):
                    node1 = roadmap_nodes[idx1]
                    node2 = roadmap_nodes[idx2]
                    axes.plot([node1['position'][0], node2['position'][0]],
                             [node1['position'][1], node2['position'][1]],
                             color=edge_color, alpha=edge_alpha, linewidth=0.5, zorder=0)

        # Plot nodes
        if roadmap_nodes:
            x_coords = [node['position'][0] for node in roadmap_nodes]
            y_coords = [node['position'][1] for node in roadmap_nodes]
            axes.scatter(x_coords, y_coords, c=node_color, alpha=0.7,
                        s=node_size, label='Roadmap nodes', zorder=1)

        # Plot path
        if roadmap_path and len(roadmap_path) > 0:
            path_x = [pose['position'][0] for pose in roadmap_path]
            path_y = [pose['position'][1] for pose in roadmap_path]
            axes.plot(path_x, path_y, color=path_color, linewidth=path_width,
                     marker='o', markersize=node_size/2, label='Roadmap path', zorder=2)

            # Mark start and goal
            if len(roadmap_path) > 0:
                start_pose = roadmap_path[0]
                goal_pose = roadmap_path[-1]
                axes.plot(start_pose['position'][0], start_pose['position'][1],
                         'go', markersize=node_size/1.5, label='Start', zorder=3)
                axes.plot(goal_pose['position'][0], goal_pose['position'][1],
                         'ro', markersize=node_size/1.5, label='Goal', zorder=3)

        axes.legend()
        return axes
