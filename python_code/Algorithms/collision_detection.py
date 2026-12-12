from ..Algorithms.Robots import MSR_Parameters, MSR_Kinematic_Model
import numpy as np
from shapely.geometry import Polygon
from ..msr_logger import msr_logger
import matplotlib.pyplot as plt
import random
# from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from typing import Tuple, Dict, Any

CHECK_CACHE_BEFORE_COLLISION_CHECK = True
MSR_POINT_RANDOM_LINK = True
class CollisionTrieNode:
    def __init__(self):
        self.children = {}
        self.is_collision = None  # None = unknown, True = collision, False = no collision
        self.is_end_of_word = False

class CollissionCache:
    def __init__(self):
        self.root = CollisionTrieNode()
        self.edge_cache = {}

    def _normalize_seq(self, seq):
        # Ensure the sequence is a tuple of strings
        return tuple(seq)

    def _normalize_edge(self, seq1, seq2):
        # Order lexicographically
        s1 = self._normalize_seq(seq1)
        s2 = self._normalize_seq(seq2)
        return tuple(sorted([s1, s2]))

    def get_node(self, seq):
        node = self.root
        for symbol in seq:
            if symbol not in node.children:
                return None
            node = node.children[symbol]
        return node
    def check_state(self, seq):
        node = self.root
        for symbol in seq:
            if symbol not in node.children:
                return None
            node = node.children[symbol]
            if node.is_collision is True:
                return True
        if node.is_collision is not None:
            return node.is_collision
        return None
    def check_edge(self, seq1, seq2):
        edge_in_cache = self.get_edge(seq1, seq2)
        if edge_in_cache is not None:
            return edge_in_cache
        else:
            return None
    def check_cache(self, seq1,seq2):
        if self.check_state(seq1) is True or self.check_state(seq2) is True:
            return True
        edge_in_cache = self.check_edge(seq1, seq2)
        if edge_in_cache is not None:
            return edge_in_cache

        return False

    def set_collision(self, seq, is_collision):
        node = self.root
        for symbol in seq:
            if symbol not in node.children:
                node.children[symbol] = CollisionTrieNode()
            node = node.children[symbol]
        node.is_end_of_word = True
        node.is_collision = is_collision

    def get_edge(self, seq1, seq2):
        key = self._normalize_edge(seq1, seq2)
        return self.edge_cache.get(key, None)

    def set_edge(self, seq1, seq2, is_collision):
        key = self._normalize_edge(seq1, seq2)
        self.edge_cache[key] = is_collision
       
class MSR_Collision_Detection:
    def __init__(self, obstacles,borders,clearance = 5) -> None:
        robot_radius = max(MSR_Parameters.rmax, MSR_Parameters.lstat)
        self.obstacle_grid = Obstacle_Grid(min_radius = robot_radius,
                                            clearance=clearance,
                                              borders=borders,
                                                obstacles=obstacles)
        self.cache = CollissionCache()
    def get_borders(self):
        return self.obstacle_grid.borders * Obstacle_Grid.Inv_input_Multiplier
    def check_cache(self,seq1 = None ,seq2 = None):
        return self.cache.check_cache(seq1,seq2)
    def __call__(self,Robot1,Robot2=None):
        return self.collision_detection(Robot1,Robot2)
    
    def is_polygon_in_collision(self,vertices,plotting=False):

        # Calculate geometric center from vertices
        if vertices is None or len(vertices) < 3:
            return False

        # Calculate centroid of the polygon
        vertices_array = np.array(vertices)
        centroid_x = np.mean(vertices_array[:, 0])
        centroid_y = np.mean(vertices_array[:, 1])
        centroid_z = np.mean(vertices_array[:, 2])

        # Check if any vertex is outside the borders
        # borders format: [min_x, max_x, min_y, max_y]
        min_x, max_x, min_y, max_y = self.obstacle_grid.borders
        
        # Vectorized border check - more efficient than loop
        x_scaled = vertices_array[:, 0] * Obstacle_Grid.INPUT_MULTIPLIER
        y_scaled = vertices_array[:, 1] * Obstacle_Grid.INPUT_MULTIPLIER
        if np.any((x_scaled < min_x) | (x_scaled > max_x) | (y_scaled < min_y) | (y_scaled > max_y)):
            return True  # Collision with border

        # Efficiently compute maximal radius from centroid to any vertex
        max_radius = np.max(np.linalg.norm(vertices_array - np.array([centroid_x, centroid_y,centroid_z]), axis=1))
        key = (centroid_x, centroid_y)

        list_of_obstacles = self.obstacle_grid.get_obstacles(key,max_radius)

        if list_of_obstacles is None or len(list_of_obstacles) == 0:
            return False
        A = ConvexPoly.from_vertices(vertices_array)  

        for obstacle in list_of_obstacles:
            B = ConvexPoly.from_vertices(obstacle)
            if plotting:
                plt.figure()
                verts_a = A.verts
                verts_b = B.verts
                plt.fill(verts_a[:, 0], verts_a[:, 1], alpha=0.5, label='A')
                plt.fill(verts_b[:, 0], verts_b[:, 1], alpha=0.5, label='B')
                plt.legend()
                plt.title("Polygon Collision Check")
                plt.show()
            if A.intersects_sat(B):
                return True


        return False
    def is_state_in_collision(self, state: MSR_Kinematic_Model):
        """
        Check if the robot is in collision with any obstacles in the grid.
        """ 
        if state is None:
            return False
        if CHECK_CACHE_BEFORE_COLLISION_CHECK:
            cache_result = self.cache.check_state(state.links.get_configuration())
            if cache_result is not None:
                # msr_logger.visualize_custom(state)
                return cache_result
        state.update()

        for link in state.links:
            result = self.is_polygon_in_collision(link.get_vertices())
            sequence_to_current_link = state.links.get_configuration(link.link_id)
            if result:
                msr_logger.visualize_rejected_state(state)

                self.cache.set_collision(sequence_to_current_link, result)
                
                return result
        self.cache.set_collision(state.links.get_configuration(), False)
        return False
    def check_edge_collision(self,state1,state2):
        """ Check if the edge between state1 and state2 is in collision using the cache.
        """
        seq1 = state1.links.get_configuration()
        seq2 = state2.links.get_configuration()
        # seq1_for_test = ['BR', 'E', 'E', 'E', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C']
        # seq2_for_test = ['BR', 'E', 'E', 'BL', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C', 'C']
        if CHECK_CACHE_BEFORE_COLLISION_CHECK:
            edge_in_cache = self.cache.check_edge(seq1, seq2)
            if edge_in_cache is not None:
                return edge_in_cache
        # Find the first link index where the links differ
        first_diff_index = None
        for i, (l1, l2) in enumerate(zip(state1.links, state2.links)):
            if l1.get_state() != l2.get_state():
                first_diff_index = i
                break
        if first_diff_index is None:
            # No difference, so no edge to check
            self.cache.set_edge(seq1, seq2, False)
            return False
        # Get the angular difference for the pivot link
        pivot_link1 = state1.links[first_diff_index]
        pivot_link2 = state2.links[first_diff_index]

        # Compute the angle between the orientation vectors of the two pivot links
        v1 = np.array(pivot_link1.get_orientation())
        # Take the orientation from the link after the pivot link, if it exists
        if first_diff_index + 1 < len(state2.links):
            v2 = np.array(state2.links[first_diff_index + 1].get_orientation())
        else:
            v2 = np.array(pivot_link2.get_orientation())
        # Normalize the vectors to avoid scaling issues
        v1_norm = v1 / np.linalg.norm(v1)
        v2_norm = v2 / np.linalg.norm(v2)
        # Calculate the angle between the two vectors
        dot_product = np.clip(np.dot(v1_norm, v2_norm), -1.0, 1.0)
        theta = np.arccos(dot_product)
        if np.abs(theta)<1e-6:
            self.cache.set_edge(seq1, seq2, False)
            return False
        # Determine the sign using the cross product (for 2D vectors)
        def max_area(link1,link2):
            if link1.get_state() == link2.get_state() or link1.get_state() == "E":
                return 1
            elif link2.get_state()  == "E":
                return 2
            elif link1.get_state()  == "BR" or link2.get_state()  == "BL":
                return 1
            else:
                return 2


        for i in range(first_diff_index, len(state1.links)):

            link1 = state1.links[i]
            link2 = state2.links[i]
            vertices1 = link1.get_vertices()
            vertices2 = link2.get_vertices()
            
            if max_area(link1,link2) == 1:
                start_vertices = vertices1 
                end_vertices = vertices2
                orientation1 = link1.get_orientation()
                orientation2 = link2.get_orientation()
                start_theta = np.arctan2(orientation1[1], orientation1[0])
                end_theta = np.arctan2(orientation2[1], orientation2[0])
                link_radius = link1.get_radius()
            else:
                start_vertices = vertices2
                end_vertices = vertices1
                orientation2 = link2.get_orientation()
                orientation1 = link1.get_orientation()
                start_theta = np.arctan2(orientation2[1], orientation2[0])
                end_theta = np.arctan2(orientation1[1], orientation1[0])
                link_radius = link2.get_radius()

            start_centroid = np.mean(start_vertices, axis=0)
            end_centroid = np.mean(end_vertices, axis=0)

                # Compute the number of steps based on the arc length and a reasonable step size
            # Create a linear path from start_centroid to end_centroid
            distance = np.linalg.norm(end_centroid - start_centroid)
            num_steps = max(1, int(np.ceil(distance / link_radius)))
            for step in range(1, num_steps + 1):
                alpha = step / num_steps

                interp_centroid = (1 - alpha) * start_centroid + alpha * end_centroid
                interp_theta = (1 - alpha) * start_theta + alpha * end_theta


                # Only apply the relative rotation (difference from start_theta)
                relative_rotation = interp_theta - start_theta
                
                # Transform vertices to have interpolated centroid and rotation
                # First translate to origin, then rotate, then translate to interpolated centroid
                transformed_vertices = vertices_rotation_translation(
                    start_vertices - start_centroid,  # Move to origin
                    interp_centroid,                  # Translate to interpolated centroid
                    relative_rotation                 # Apply relative rotation
                )

                # rotated_verts = vertices_rotation_translation(start_vertices-start_centroid, interp_centroid - start_centroid, relative_rotation)
                verts_to_plot = transformed_vertices
                if verts_to_plot.shape[1] == 3:
                    verts_to_plot = verts_to_plot[:, :2]
                # axes.fill(verts_to_plot[:, 0], verts_to_plot[:, 1], alpha=0.5, label=f'Rotated Step {step}')
                # axes.scatter(interp_centroid[0], interp_centroid[1], color='red', label='Centroid')
                # axes.set_title(f"Rotated Vertices at Step {step}")
                # axes.legend()
                # plt.draw()
                # plt.pause(0.1)  # Pause to visualize the step
                if self.is_polygon_in_collision(transformed_vertices):
                    self.cache.set_edge(seq1, seq2, True)
                    msr_logger.visualize_rejected_edge(state1,state2,link=i)

                    return True 
        self.cache.set_edge(seq1, seq2, False)
        # plt.close(fig)
        return False


    def collision_detection(self,current_state,prev_state=None):
        """
        Check if the robot is in collision with any obstacles in the grid.
        """ 
        # return False
        if current_state is None:
            return False
            
        # is_state_in_collision will call update() internally
        current_state_in_collision = self.is_state_in_collision(current_state)
        if current_state_in_collision:
            msr_logger.visualize_rejected_state(current_state)
            return True
        
        if prev_state is None:
            return False
            
        # is_state_in_collision will call update() internally
        prev_state_in_collision = self.is_state_in_collision(prev_state)
        if prev_state_in_collision:
            return True     
        edge_in_collision = self.check_edge_collision(prev_state,current_state)
        if edge_in_collision:
            return True
        return False


def vertices_rotation_translation(vertices, translation, rotation):
    cos_theta = np.cos(rotation)
    sin_theta = np.sin(rotation)
    rotation_matrix = np.array([[cos_theta, -sin_theta],
                                [sin_theta,  cos_theta]])
    # Ignore z axis if present
    if vertices.shape[1] > 2:
        vertices = vertices[:, :2]
    rotated_vertices = np.dot(vertices, rotation_matrix.T)
    # Add z=0 if translation is 2D, or preserve z if present
    if vertices.shape[1] == 2:
        rotated_vertices = np.hstack([rotated_vertices, np.zeros((rotated_vertices.shape[0], 1))])
        if len(translation) == 2:
            translation = np.array([translation[0], translation[1], 0])
    translated_vertices = rotated_vertices + translation
    return translated_vertices
        
class MSR_Point_Collision_Detection(MSR_Collision_Detection):
    def __init__(self, *args, **kwargs):
        if len(args) == 1 and isinstance(args[0], MSR_Collision_Detection):
            # Copy from existing collision detector
            collision_detector = args[0]
            self.obstacle_grid = collision_detector.obstacle_grid
            self.cache = collision_detector.cache
        else:
            # Initialize with same parameters as CollisionDetection
            super().__init__(*args, **kwargs)
        self.points_to_test = 1

    def is_state_in_collision(self, state):
        """
        Check if the robot is in collision with any obstacles in the grid.
        """ 
        if state is None:
            return False
        if CHECK_CACHE_BEFORE_COLLISION_CHECK:

            cache_result = self.cache.check_state(state.get_link_states())
            if cache_result is not None:

                # msr_logger.visualize_custom(state)
                return cache_result
        if MSR_POINT_RANDOM_LINK:    
            # Choose random links to test based on self.points_to_test
            num_links_to_test = min(self.points_to_test, MSR_Parameters.number_of_links)
            random_indices = random.sample(range(MSR_Parameters.number_of_links), num_links_to_test)
            
            links_to_test = [state.links[i] for i in random_indices]
        else:
            links_to_test = [state.links[MSR_Parameters.number_of_links-1]]  # Test only the middle link
        for link in links_to_test:
     
            sequence_to_current_link = state.links.get_configuration(link)
            current_node = self.cache.get_node(sequence_to_current_link)
            vertices = link.get_vertices()
            
            if self.is_polygon_in_collision(vertices):
                self.cache.set_collision(sequence_to_current_link, True)

                # msr_logger.visualize_rejected_state(state)
                return True
        # if current_node is not None:
        #     current_node.is_collision = False
        return False
    
    def check_edge_collision(self,state1,state2):
        """ Check if the edge between state1 and state2 is in collision using the cache.
        """
        return False
class Obstacle_Grid:
    INPUT_MULTIPLIER = 10
    Inv_input_Multiplier = 1 / INPUT_MULTIPLIER
    def __init__(self, min_radius=1, clearance=1, borders=np.array([-20, 20, -20, 20]), obstacles=None) -> None:
        
        # Take values from min_radius to 10*min_radius (inclusive) with step size min_radius
        self.radii_for_collision_detection = [min_radius*self.INPUT_MULTIPLIER,2*min_radius*self.INPUT_MULTIPLIER]#[min_radius * self.INPUT_MULTIPLIER * i for i in range(1, 11, 2)]
        self.clearance = clearance*self.INPUT_MULTIPLIER

        # Initialize the grid with xy coordinates within the limits
        # Create a list of grids, one for each radius in radii_for_collision_detection
        self.grids = [{} for _ in self.radii_for_collision_detection]
        self.grid = self.grids[0]  # For backward compatibility, default to the first grid
        # self.precision = clearance  # Use clearance as the precision for the grid
        self.decimal_places = 0
        self.precision =1
        self.all_obstacles =  []
        # Create a numerical grid of zeros inside the borders

        self.borders = np.array([border * self.INPUT_MULTIPLIER for border in borders])

        # width = int(self.borders[1] - self.borders[0]) + 1
        # height = int(self.borders[3] - self.borders[2]) + 1



        msr_logger.info(f"Robot Radius is {min_radius}, Clearance is {clearance}")

        for idx, obstacle in enumerate(obstacles):
            msr_logger.progress(f"Adding obstacle {idx+1} out of: {len(obstacles)}")
            self.add_obstacle_to_grid(obstacle)

    def get_obstacles(self,key,radius = None):
        """
        Retrieves the value associated with the given key in the grid.
        If the key is not found, returns an empty list.
        """
        radius = radius * self.INPUT_MULTIPLIER if radius is not None else None
        # Multiply key by INPUT_MULTIPLIER to match the scaled coordinate system
        scaled_key = (int(key[0] * self.INPUT_MULTIPLIER), int(key[1] * self.INPUT_MULTIPLIER))
        if radius is None or radius > max(self.radii_for_collision_detection):
            return self.all_obstacles
        # Find the smallest radius in self.radii_for_collision_detection that is larger than the given radius
        for r, grid in zip(self.radii_for_collision_detection, self.grids):
            if r >= radius:
                return grid.get((int(scaled_key[0]), int(scaled_key[1])), [])

    def add_obstacle_to_grid(self, obstacle):
            # Handle both CircleObstacle and PolygonObstacle
            # Both use Shapely geometries, so we can use the shape.exterior.coords interface

            # Move each vertex away from the geometric center by self.clearance
            coords = np.array(list(obstacle.shape.exterior.coords))
            center = np.mean(coords, axis=0)
            directions = coords - center
            norms = np.linalg.norm(directions, axis=1, keepdims=True)
            # Avoid division by zero for degenerate polygons
            norms[norms == 0] = 1
            directions_normalized = directions / norms
            moved_coords = coords + directions_normalized * self.clearance

            # Scale each coordinate in the obstacle by INPUT_MULTIPLIER
            scaled_coordinates = [
                (coord[0] * self.INPUT_MULTIPLIER, coord[1] * self.INPUT_MULTIPLIER)
                for coord in moved_coords
            ]
            self.all_obstacles.append(scaled_coordinates)
            # Create a new obstacle with the scaled coordinates
            buffered_obstacle = Polygon(scaled_coordinates)
            for radius in self.radii_for_collision_detection:
                buffered_obstacle = buffered_obstacle.buffer(radius)
                # Get the bounding box of the buffered obstacle
                minx, miny, maxx, maxy = buffered_obstacle.bounds
                # Round min values down to nearest precision, and max values up
                
                minx = int(minx)
                miny = int(miny)
                maxx = int(maxx)
                maxy = int(maxy)

                current_grid = self.grids[self.radii_for_collision_detection.index(radius)]
                # Iterate over the bounding box and add the obstacle to the grid
                for x in range(minx, maxx + 1):
                    for y in range(miny, maxy + 1):
                        key = (x, y)
                        if key not in current_grid:
                            current_grid[key] = [moved_coords]
                        else:
                            current_grid[key].append(moved_coords)

EPS = 1e-12

# ---------- basic geometry ----------

def aabb(poly):
    xs = [p[0] for p in poly]; ys = [p[1] for p in poly]
    return (min(xs), min(ys), max(xs), max(ys))

def aabb_overlap(b1, b2):
    return not (b1[2] < b2[0] or b2[2] < b1[0] or b1[3] < b2[1] or b2[3] < b1[1])

def cross(ax, ay, bx, by):
    return ax*by - ay*bx

def orient(a, b, c):
    """Signed area *2 (orientation). >0 CCW, <0 CW, 0 collinear."""
    return cross(b[0]-a[0], b[1]-a[1], c[0]-a[0], c[1]-a[1])

def on_segment(a, b, p):
    """p on closed segment ab (including endpoints), with robust bbox check."""
    if abs(orient(a, b, p)) > EPS: 
        return False
    minx, maxx = (a[0], b[0]) if a[0] <= b[0] else (b[0], a[0])
    miny, maxy = (a[1], b[1]) if a[1] <= b[1] else (b[1], a[1])
    return (minx - EPS <= p[0] <= maxx + EPS) and (miny - EPS <= p[1] <= maxy + EPS)

def seg_intersect(a, b, c, d):
    """Closed-set segment intersection (touching counts)."""
    o1 = orient(a, b, c)
    o2 = orient(a, b, d)
    o3 = orient(c, d, a)
    o4 = orient(c, d, b)

    # Proper intersection
    if (o1*o2 < -EPS) and (o3*o4 < -EPS):
        return True

    # Collinear / touching cases
    if abs(o1) <= EPS and on_segment(a, b, c): return True
    if abs(o2) <= EPS and on_segment(a, b, d): return True
    if abs(o3) <= EPS and on_segment(c, d, a): return True
    if abs(o4) <= EPS and on_segment(c, d, b): return True
    return False

def edges(poly):
    n = len(poly)
    for i in range(n):
        yield poly[i], poly[(i+1) % n]

# ---------- point in polygon (winding) ----------

def point_in_poly_winding(pt, poly):
    """Non-strict: returns True for inside or on boundary."""
    # Boundary quick check
    for a, b in edges(poly):
        if on_segment(a, b, pt):
            return True
    winding = 0
    x, y = pt
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i+1) % n]
        # Upward crossing
        if y1 <= y < y2 and cross(x2 - x1, y2 - y1, x - x1, y - y1) > EPS:
            winding += 1
        # Downward crossing
        elif y2 <= y < y1 and cross(x2 - x1, y2 - y1, x - x1, y - y1) < -EPS:
            winding -= 1
    return winding != 0



EPS = 1e-12

def _signed_area(verts: np.ndarray) -> float:
    x = verts[:,0]; y = verts[:,1]
    return 0.5 * np.sum(x*np.roll(y,-1) - y*np.roll(x,-1))

def _ensure_ccw(verts: np.ndarray) -> np.ndarray:
    if _signed_area(verts) < 0.0:
        return verts[::-1].copy()
    return verts

def _edges_and_inward_normals(verts: np.ndarray):
    v_next = np.roll(verts, -1, axis=0)
    edges = v_next - verts
    # inward normal for CCW edge = rotate-left: (-ey, ex)
    inw = np.empty_like(edges)
    inw[:,0] = -edges[:,1]
    inw[:,1] =  edges[:,0]
    lens = np.linalg.norm(inw, axis=1)
    mask = lens > 0
    inw[mask] /= lens[mask][:,None]
    return edges, inw

def _aabb(verts: np.ndarray):
    mn = np.min(verts, axis=0)
    mx = np.max(verts, axis=0)
    return float(mn[0]), float(mn[1]), float(mx[0]), float(mx[1])

def _aabb_overlap(aabb1, aabb2) -> bool:
    ax1, ay1, ax2, ay2 = aabb1
    bx1, by1, bx2, by2 = aabb2
    return (ax1 <= bx2 + EPS and ax2 + EPS >= bx1 and
            ay1 <= by2 + EPS and ay2 + EPS >= by1)

@dataclass
class ConvexPoly:
    verts: np.ndarray              # (N,2) CCW
    edges: np.ndarray              # (N,2)
    inward_normals: np.ndarray     # (N,2)
    aabb: Tuple[float,float,float,float]
    
    @staticmethod
    def from_vertices(vertices: np.ndarray) -> "ConvexPoly":
        verts = np.asarray(vertices, dtype=float)
        if verts.ndim == 2 and verts.shape[1] == 3:
            verts = verts[:, :2]  # Discard z axis
        assert verts.ndim == 2 and verts.shape[1] == 2, "vertices must be (N,2)"
        verts = _ensure_ccw(verts)
        edges, inw = _edges_and_inward_normals(verts)
        return ConvexPoly(verts=verts, edges=edges, inward_normals=inw, aabb=_aabb(verts))
    
    def contains_point(self, p: np.ndarray, eps: float = EPS) -> bool:
        p = np.asarray(p, dtype=float)
        rel = p - self.verts
        dots = np.einsum("ij,ij->i", self.inward_normals, rel)
        return np.all(dots >= -eps)
    
    def _project_on_axis(self, axis: np.ndarray) -> Tuple[float, float]:
        proj = self.verts @ axis
        return float(np.min(proj)), float(np.max(proj))
    
    def intersects_sat(self, other: "ConvexPoly", eps: float = EPS) -> bool:
        if not _aabb_overlap(self.aabb, other.aabb):
            return False
        for axes in (self.inward_normals, other.inward_normals):
            for ax in axes:
                a_min, a_max = self._project_on_axis(ax)
                b_min, b_max = other._project_on_axis(ax)
                if a_max < b_min - eps or b_max < a_min - eps:
                    return False
        return True
    
    def intersection_polygon(self, other: "ConvexPoly", eps: float = EPS) -> np.ndarray:
        """Vertices of intersection polygon; empty (0,2) if none."""
        if not self.intersects_sat(other, eps=eps):
            return np.empty((0,2), dtype=float)
        output = self.verts.copy()
        O = other
        for i in range(len(O.verts)):
            A = O.verts[i]
            n = O.inward_normals[i]  # inside: dot(n, x - A) >= 0
            if output.shape[0] == 0:
                return output
            input_poly = output
            output = []
            for j in range(len(input_poly)):
                P = input_poly[j]
                Q = input_poly[(j+1) % len(input_poly)]
                dP = (P - A) @ n
                dQ = (Q - A) @ n
                insideP = dP >= -eps
                insideQ = dQ >= -eps
                if insideP and insideQ:
                    output.append(Q)
                elif insideP and not insideQ:
                    inter = _segment_plane_intersection(P, Q, A, n, eps)
                    if inter is not None:
                        output.append(inter)
                elif (not insideP) and insideQ:
                    inter = _segment_plane_intersection(P, Q, A, n, eps)
                    if inter is not None:
                        output.append(inter)
                    output.append(Q)
            if len(output) == 0:
                return np.empty((0,2), dtype=float)
            output = np.array(output, dtype=float)
            output = _dedupe_ring(output, tol=1e-10)
        return output

def _segment_plane_intersection(P, Q, A, n, eps):
    # Intersect segment PQ with line: dot(n, x - A) = 0
    d = Q - P
    denom = n @ d
    num = n @ (A - P)
    if abs(denom) < eps:
        if abs(n @ (P - A)) <= eps and abs(n @ (Q - A)) <= eps:
            return (P + Q) * 0.5
        return None
    t = num / denom
    if -eps <= t <= 1 + eps:
        t = min(max(t, 0.0), 1.0)
        return P + t * d
    return None

def _dedupe_ring(poly: np.ndarray, tol: float = 1e-12) -> np.ndarray:
    if poly.shape[0] <= 1:
        return poly
    keep = [poly[0]]
    for i in range(1, len(poly)):
        if np.linalg.norm(poly[i] - keep[-1]) > tol:
            keep.append(poly[i])
    if len(keep) > 1 and np.linalg.norm(keep[0] - keep[-1]) <= tol:
        keep.pop()
    return np.array(keep, dtype=float)

def intersection_summary(A: ConvexPoly, B: ConvexPoly, eps: float = EPS) -> Dict[str, Any]:
    inter = A.intersection_polygon(B, eps=eps)
    if inter.shape[0] == 0:
        return {"intersects": False, "kind": "none", "data": None}
    if inter.shape[0] == 1:
        return {"intersects": True, "kind": "point", "data": inter[0]}
    if inter.shape[0] == 2:
        return {"intersects": True, "kind": "segment", "data": inter}
    return {"intersects": True, "kind": "polygon", "data": inter}
