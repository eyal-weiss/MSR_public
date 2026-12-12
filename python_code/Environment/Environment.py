
import numpy as np
import copy
from shapely.geometry import Polygon,Point
# from Algorithms.DataStructures import Obstacle_Grid
from ..Algorithms.Robots import Actions_MSR
from ..Environment.Obstacles import CircleObstacle,PolygonObstacle,Obstacle
import matplotlib.pyplot as plt
class Environment:

    def __init__(self,input_file,robot=None):
        self.clearence = input_file["environment"]["clearance"]
        borders = input_file["environment"]["borders"]
        self.add_borders(x_max=borders[1], x_min=borders[0], y_max=borders[3], y_min=borders[2])
        self.obstacles = []
        self.robot = robot  # Store the robot
        self.input_file = input_file
        self.initial_robot = robot  # Set initial robot to the provided robot
        self.initial_end_effector_position = None
        self.initial_end_effector_orientation = None
        self.goal_position = np.array(input_file["goal"]["position"]).flat
        self.collision_cache ={}
        self.collision_detection_grid = None
        self.goal_orientation = np.array(input_file["goal"]["orientation"]).flatten()
        for obstacle in input_file["environment"]["obstacles"]:
            if obstacle["type"] == "Polygon":
                vertices = obstacle["vertices"]
                xoffset = obstacle.get("xoffset", 0)
                yoffset = obstacle.get("yoffset", 0)
                self.add_obstacle(PolygonObstacle(edges=vertices, xoffset=xoffset, yoffset=yoffset))
            elif obstacle["type"] == "Circle":
                center = obstacle["center"]
                radius = obstacle["radius"]
                self.add_obstacle(CircleObstacle(radius=radius, position=np.array(center)))


    # def update_collision_detection_grid(self):
    #     borders = self.borders
    #     self.collision_detection_grid = Obstacle_Grid(robot_radius = self.input_file["robot"]["LinkRadius"],clearance=self.clearence,
    #                                        borders=borders,
    #                                        obstacles=copy.deepcopy(self.obstacles))


    def add_obstacle(self,obstacle):
        self.obstacles.append(obstacle)

    def add_borders(self,x_max=np.inf,x_min = -np.inf,y_max = np.inf,y_min=-np.inf):
        self.borders = np.array([x_min,x_max,y_min,y_max]);

    def is_point_in_collision(self,position):
        for obstacle in self.obstacles:
            if obstacle.contains_point(Point(position), self.clearence):
                return True
        return False
    def check_collision_for_two_robots(self,robot,prevrobot):
        if (prevrobot.links,robot.links) in self.collision_cache:
            return True
        prevrobot.update_shape()
        robot1_forwardkinematics = robot.link_position_rotation()[2][robot.current_link():]
        robot2_forwardkinematics = prevrobot.link_position_rotation()[2][prevrobot.current_link():]
        import matplotlib.pyplot as plt

        combined_array = np.vstack((robot1_forwardkinematics, robot2_forwardkinematics))
        combined_area = PolygonObstacle(edges=combined_array)

        for obstacle in self.obstacles:
            if obstacle.intersects(robot, self.clearence):
                self.collision_cache[robot.links] = True
                return True
            elif obstacle.intersects(prevrobot, self.clearence):
                self.collision_cache[prevrobot.links] = True
                return True
            if obstacle.intersects(combined_area, self.clearence):
                self.collision_cache[(prevrobot.links,robot.links)] = True
                return True

        return False
    def check_collision_for_two_points(self,robot,prevrobot):
        if (prevrobot.links,robot.links) in self.collision_cache:
            return True
        prevrobot.update_shape()
        num_steps = 4
        start_point = np.array(prevrobot.CurrentPos).flatten()
        end_point = np.array(robot.CurrentPos).flatten()
        for obstacle in self.obstacles:
            if obstacle.intersects(prevrobot, self.clearence):
                self.collision_cache[prevrobot.links] = True
                return True
            elif obstacle.intersects(robot, self.clearence):
                self.collision_cache[robot.links] = True
                return True
            # Check intermediate points along the path
            for t in np.linspace(0, 1, num_steps):
                intermediate_point = start_point + t * (end_point - start_point)
                currentpoint = CircleObstacle(radius=robot.radius, position=intermediate_point)
                if obstacle.intersects(currentpoint, self.clearence):
                    self.collision_cache[(prevrobot.links,robot.links)] = True
                    return True
        return False
    def check_collision_for_point(self,robot):
        for obstacle in self.obstacles:
            if obstacle.contains_point(robot, self.clearence):
                self.collision_cache[robot.links] = True
                return True
    def check_collision_for_robot(self,robot):
        for obstacle in self.obstacles:
            if obstacle.intersects(robot, self.clearence):
                self.collision_cache[robot.links] = True
                return True
        return False
    def is_in_collision(self,robot,prevrobot = None):

        if prevrobot is not None and (prevrobot.links,robot.links) in self.collision_cache:
            return True
        robotselfposition,total_positions = robot.get_positions_for_collision_detection(prevrobot)
        for position in robotselfposition:
            if self.collision_detection_grid.is_in_collision(position):
                self.collision_cache[robot.links] = True
                return True
        if prevrobot is not None:
            for position in total_positions:
                if self.collision_detection_grid.is_in_collision(position):
                    self.collision_cache[(prevrobot.links,robot.links)] = True
                    return True

        return False  






