from shapely.geometry import Polygon,Point
def get_shapes(obj):
    if isinstance(obj.shape, list):
        return obj.shape
    else:
        return [obj.shape]

class Obstacle:
    shape = Polygon()
    def contains_point(self, point,clearence=0):

        shapes = get_shapes(self)
        pt = Point(point)
        for shape in shapes:
            if clearence > 0:
                if shape.buffer(clearence).contains(pt):
                    return True
            else:
                if shape.contains(pt):
                    return True
        return False
    def intersects(self, other,clearence=0):

        self_shapes = get_shapes(self)
        other_shapes = get_shapes(other)

        for s in self_shapes:
            for o in other_shapes:
                if clearence > 0:
                    if s.buffer(clearence).intersects(o):
                        return True
                else:
                    if s.intersects(o):
                        return True
        return False

class PolygonObstacle(Obstacle):
    def __init__(self, edges, xoffset=0, yoffset=0):
        self.edges = [(edge[0] + xoffset, edge[1] + yoffset) for edge in edges]
        self.shape = Polygon(self.edges)


class CircleObstacle(Obstacle):
    def __init__(self, radius, position):
        self.radius = radius
        self.shape = Point(position).buffer(radius)
        if self.shape.is_empty:
            pass