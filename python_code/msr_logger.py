import logging
import sys
from typing import Optional

class ColoredFormatter(logging.Formatter):
    """Custom formatter that adds colors to log messages"""
    
    # ANSI color codes
    COLORS = {
        'DEBUG': '\033[36m',      # Cyan
        'INFO': '\033[32m',       # Green  
        'WARNING': '\033[33m',    # Yellow
        'ERROR': '\033[31m',      # Red
        'CRITICAL': '\033[35m',   # Magenta
        'RESET': '\033[0m'        # Reset to default
    }
    
    # Custom colors for specific message types
    CUSTOM_COLORS = {
        'SUCCESS': '\033[92m',    # Bright green
        'FAIL': '\033[91m',       # Bright red
        'PROGRESS': '\033[94m',   # Bright blue
        'HIGHLIGHT': '\033[93m',  # Bright yellow
        'PURPLE': '\033[95m',     # Bright magenta
        'CYAN': '\033[96m',       # Bright cyan
        'WHITE': '\033[97m',      # Bright white
    }
    
    def __init__(self, fmt=None, use_colors=True):
        super().__init__(fmt)
        self.use_colors = use_colors
    
    def format(self, record):
        if self.use_colors and sys.stdout.isatty():  # Only use colors if output is terminal
            # Check if message has custom color
            color_code = None
            message = record.getMessage()
            
            # Check for custom color prefixes
            for color_name, color_code_val in self.CUSTOM_COLORS.items():
                if hasattr(record, 'color') and record.color.upper() == color_name:
                    color_code = color_code_val
                    break
            
            # Use default level colors if no custom color specified
            if color_code is None:
                color_code = self.COLORS.get(record.levelname, '')
            
            # Format with color
            if color_code:
                record.levelname = f"{color_code}{record.levelname}{self.COLORS['RESET']}"
                record.msg = f"{color_code}{record.msg}{self.COLORS['RESET']}"
        
        return super().format(record)

class BaseLogger(logging.Logger):
    """Base logger with colored output support, without visualization capabilities."""

    def __init__(self, name: str = "base_logger", log_level: int = logging.INFO, log_file: Optional[str] = None, use_colors: bool = True):
        super().__init__(name, log_level)

        # Create colored formatter
        formatter = ColoredFormatter(
            '%(asctime)s - %(levelname)s - %(message)s',
            use_colors=use_colors
        )

        # Console handler with color support
        ch = logging.StreamHandler(sys.stdout)
        ch.setFormatter(formatter)
        self.addHandler(ch)

        # File handler (optional) - no colors for file output
        if log_file:
            file_formatter = logging.Formatter('%(asctime)s - %(levelname)s - %(message)s')
            fh = logging.FileHandler(log_file)
            fh.setFormatter(file_formatter)
            self.addHandler(fh)

        self.use_colors = use_colors
    def log(self, message: str, level: int = logging.INFO, color: Optional[str] = None):
        """Log a message with optional color"""
        record = self.makeRecord(self.name, level, '', 0, message, (), None)
        if color:
            record.color = color
        self.handle(record)
    
    def info(self, msg: str, color: Optional[str] = None):
        """Log info message with optional color"""
        if self.level <= logging.INFO:
            self.log(msg, logging.INFO, color)
    
    def debug(self, msg: str, color: Optional[str] = None):
        """Log debug message with optional color"""
        if self.level <= logging.DEBUG:
            self.log(msg, logging.DEBUG, color)
    
    def warning(self, msg: str, color: Optional[str] = None):
        """Log warning message with optional color"""
        if self.level <= logging.WARNING:
            self.log(msg, logging.WARNING, color)
    
    def error(self, msg: str, color: Optional[str] = None):
        """Log error message with optional color"""
        if self.level <= logging.ERROR:
            self.log(msg, logging.ERROR, color)
    
    def critical(self, msg: str, color: Optional[str] = None):
        """Log critical message with optional color"""
        if self.level <= logging.CRITICAL:
            self.log(msg, logging.CRITICAL, color)
    
    # Convenience methods for common colored messages
    def success(self, msg: str):
        """Log success message in bright green"""
        self.info(msg, color='SUCCESS')
    
    def fail(self, msg: str):
        """Log failure message in bright red"""
        self.error(msg, color='FAIL')
    
    def progress(self, msg: str):
        """Log progress message in bright blue"""
        self.info(msg, color='PROGRESS')
    
    def highlight(self, msg: str):
        """Log highlighted message in bright yellow"""
        self.info(msg, color='HIGHLIGHT')
    
    def colored_info(self, msg: str, color: str = 'INFO'):
        """Log info with custom color"""
        self.info(msg, color=color)


class MSRLogger(BaseLogger):
    """MSR Logger with visualization capabilities, inherits from BaseLogger."""

    def __init__(self, name: str = "msr_logger", log_level: int = logging.INFO, log_file: Optional[str] = None, use_colors: bool = True):
        super().__init__(name, log_level, log_file, use_colors)

        # Import visualization dependencies only when MSRLogger is instantiated
        try:
            from .visualize import Visualizer
            from .Algorithms.Robots import MSR_Kinematic_Model
            import matplotlib.pyplot as plt
            import copy

            self._Visualizer = Visualizer
            self._MSR_Kinematic_Model = MSR_Kinematic_Model
            self._plt = plt
            self._copy = copy
            self._visualization_available = True
        except ImportError as e:
            self._visualization_available = False
            self.warning(f"Visualization dependencies not available: {e}")

        # Visualization-specific attributes
        self.first_time_flag = True
        self.visualizer = None
        self.rejected_states = []
        self.closest_states = []

    def initialize_visualizer(self, environment):
        """
        Initialize the Visualizer with the robot and environment.
        :param robot: The robot object to be visualized.
        :param environment: The environment object containing obstacles and other elements.
        """
        if not self._visualization_available:
            self.warning("Visualization not available - missing dependencies")
            return

        if self.level == logging.DEBUG:
            if hasattr(self, 'closest_states_ax') and self.closest_states_ax is not None:
                return
            self.visualizer = self._Visualizer(env=environment)

            # Create subplots with left and right subfigures
            self.combined_fig, (self.closest_states_ax, self.rejected_states_ax, self.custom_states_ax) = self._plt.subplots(1, 3, figsize=(30, 8))
            
            # Plot environment on both subplots
            self.closest_states_ax = self.visualizer.visualize_environment(axes = self.closest_states_ax)
            self.rejected_states_ax = self.visualizer.visualize_environment(axes = self.rejected_states_ax)
            self.custom_states_ax = self.visualizer.visualize_environment(axes = self.custom_states_ax)
            
            # Set equal aspect ratio for all axes
            self.closest_states_ax.set_aspect('equal')
            self.rejected_states_ax.set_aspect('equal')
            self.custom_states_ax.set_aspect('equal')
            # Set titles for subplots
            self.closest_states_ax.set_title("Closest States")
            self.rejected_states_ax.set_title("Rejected States")
            self.custom_states_ax.set_title("Custom States")

            # self.rejected_states_fig =plt.figure(figsize=(10, 8))
            # self.rejected_states_fig =  self.visualizer.plot_environment(self.rejected_states_fig )

            # self.other_states_fig =plt.figure(figsize=(10, 8))

            # self.other_states_fig =  self.visualizer.plot_environment(self.other_states_fig)


            # self.closest_states_fig.suptitle("Closest States")
            # self.rejected_states_fig.suptitle("Rejected States")
            # self.other_states_fig.suptitle("Other States")
    def visualize_custom(self, robot_state):
        """
        Visualize the robot using the Visualizer class.
        :param robot_state: The state or data needed by the Visualizer to render the robot.
        """
        if not self._visualization_available:
            return

        if self.visualizer is None:
            # self.warning("Visualizer not initialized. Call initialize_visualizer() first.")
            return
        # if self.level == logging.DEBUG:


        if self.level == logging.DEBUG:
            full_robot = self._MSR_Kinematic_Model(isCopy=True,links=robot_state.links,actuator=robot_state.actuator)

            full_robot.update_shape()

            self.visualizer.visualize_robot(full_robot,color='green',axes=self.custom_states_ax,show_label=False)
            self.visualizer.show()
    def setLevel(self, level):
        return super().setLevel(level)
    def visualize_closest_state(self, robot_state):
        """
        Visualize the robot using the Visualizer class.
        :param robot_state: The state or data needed by the Visualizer to render the robot.
        """
        if not self._visualization_available:
            return

        if self.visualizer is None:
            # self.warning("Visualizer not initialized. Call initialize_visualizer() first.")
            return
        if self.level == logging.DEBUG:
            full_robot = self._MSR_Kinematic_Model(isCopy=True,links=robot_state.links,actuator=robot_state.actuator)
            # full_robot.links = copy.deepcopy(robot_state.links)
            # full_robot.actuator = copy.deepcopy(robot_state.actuator)
            full_robot.update_shape()

            self.visualizer.visualize_robot(full_robot,axes=self.closest_states_ax)
            self.visualizer.show()
    def visualize_polygon(self,polygon):
        if not self._visualization_available:
            return

        if self.visualizer is None or not self.first_time_flag:
            # self.warning("Visualizer not initialized. Call initialize_visualizer() first.")
            return
        if self.level == logging.DEBUG:
            self.first_time_flag = False
            self.visualizer.visualize_polygon(polygon,axes=self.custom_states_ax,label="arc goal",color='purple')
            self.visualizer.show()
    def visualize_rejected_edge(self,current_state,previous_state,link = None):
            if not self._visualization_available:
                return

            if self.visualizer is None:
            # self.warning("Visualizer not initialized. Call initialize_visualizer() first.")
                return
            if self.level == logging.DEBUG:
                full_current_robot = self._MSR_Kinematic_Model(isCopy=True,links=current_state.links,actuator=current_state.actuator)
                full_prev_robot = self._MSR_Kinematic_Model(isCopy=True,links=previous_state.links,actuator=previous_state.actuator)

                self.visualizer.visualize_edge(full_current_robot,full_prev_robot,axes=self.custom_states_ax,color='red',link=link)
                self.visualizer.show()
    def visualize_rejected_state(self, robot_state):
        """
        Visualize the robot using the Visualizer class.
        :param robot_state: The state or data needed by the Visualizer to render the robot.
        """
        if not self._visualization_available:
            return

        if self.visualizer is None:
            # self.warning("Visualizer not initialized. Call initialize_visualizer() first.")
            return
        if self.level == logging.DEBUG:

            full_robot = self._MSR_Kinematic_Model(isCopy=True,links=robot_state.links,actuator=robot_state.actuator)
            # full_robot.links = copy.deepcopy(robot_state.links)
            # full_robot.actuator = copy.deepcopy(robot_state.actuator)
            full_robot.update_shape()

            self.visualizer.visualize_robot(full_robot,axes=self.rejected_states_ax,color='red',show_label=False)
            
            self.visualizer.show()


# Singleton instances to use across files
base_logger = BaseLogger(use_colors=True)
msr_logger = MSRLogger(use_colors=True)

# Example usage:
# msr_logger.info("This is a regular info message")
# msr_logger.info("This is a cyan info message", color='CYAN')
# msr_logger.success("Operation completed successfully!")
# msr_logger.fail("Operation failed!")
# msr_logger.progress("Processing... 50% complete")
# msr_logger.highlight("Important information")
# msr_logger.warning("This is a warning")
# msr_logger.error("This is an error")

"""
Available colors:
- Standard level colors: DEBUG (cyan), INFO (green), WARNING (yellow), ERROR (red), CRITICAL (magenta)
- Custom colors: SUCCESS (bright green), FAIL (bright red), PROGRESS (bright blue), 
                 HIGHLIGHT (bright yellow), PURPLE, CYAN, WHITE
- Use color parameter: msr_logger.info("message", color='PURPLE')
- Use convenience methods: msr_logger.success("message"), msr_logger.fail("message"), etc.
"""

