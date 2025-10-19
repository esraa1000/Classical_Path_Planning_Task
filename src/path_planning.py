from __future__ import annotations

from typing import List
import math

from src.models import CarPose, Cone, Path2D


class PathPlanning:
    """Student-implemented path planner.

    You are given the car pose and an array of detected cones, each cone with (x, y, color)
    where color is 0 for yellow (right side) and 1 for blue (left side). The goal is to
    generate a sequence of path points that the car should follow.

    Implement ONLY the generatePath function.
    """

    def __init__(self, car_pose: CarPose, cones: List[Cone]):
        self.car_pose = car_pose
        self.cones = cones

    def generatePath(self) -> Path2D:
        """Return a list of path points (x, y) in world frame.

        Requirements and notes:
        - Cones: color==0 (yellow) are on the RIGHT of the track; color==1 (blue) are on the LEFT.
        - You may be given 2, 1, or 0 cones on each side.
        - Use the car pose (x, y, yaw) to seed your path direction if needed.
        - Return a drivable path that stays between left (blue) and right (yellow) cones.
        - The returned path will be visualized by PathTester.

        The path can contain as many points as you like, but it should be between 5-10 meters,
        with a step size <= 0.5. Units are meters.

        Replace the placeholder implementation below with your algorithm.
        """

        # Default: produce a short straight-ahead path from the current pose.
        # delete/replace this with your own algorithm.

        step = 0.5
        num_points = 25
        min_len = 5.0 
        max_len = 10.0  
        cx, cy, cyaw = self.car_pose.x, self.car_pose.y, self.car_pose.yaw
        half_track_width = 2.5  # assumed
        path:Path2D = []

        left = [(c.x, c.y) for c in self.cones if c.color == 1]   # Blue
        right = [(c.x, c.y) for c in self.cones if c.color == 0]  # Yellow

        #CASE 1: No cones detected → straight path 
        if not left and not right:
            for i in range(1, num_points + 1):
                dx = math.cos(self.car_pose.yaw) * step * i
                dy = math.sin(self.car_pose.yaw) * step * i
                path.append((cx + dx, cy + dy))

        #CASE 2: Both sides detected → build centerline on the midpoints between closest cones
        midpoints = []
        if left and right:
            for l in left:
                rx, ry = min(right, key=lambda r: (r[0] - l[0]) ** 2 + (r[1] - l[1]) ** 2)  #min euclidean distance
                mid_x = (l[0] + rx) / 2
                mid_y = (l[1] + ry) / 2
                midpoints.append((mid_x, mid_y))

    # CASE 3: Only one side detected → generate imaginary cones on the opposite side
        else:
            track_width = 2 * half_track_width 

            all_x = [c[0] for c in left + right]
            all_y = [c[1] for c in left + right]
            x_range = max(all_x) - min(all_x) if all_x else 0
            y_range = max(all_y) - min(all_y) if all_y else 0
            is_x_axis = x_range >= y_range 

            midpoints = []

            if left and not right:
                imaginary_right = []
                for (x, y) in left:
                    if is_x_axis:
                        rx, ry = x, y - track_width
                    else:
                        rx, ry = x + track_width, y
                    imaginary_right.append((rx, ry))

                for l, r in zip(left, imaginary_right):
                    mid_x = (l[0] + r[0]) / 2
                    mid_y = (l[1] + r[1]) / 2
                    midpoints.append((mid_x, mid_y))

            elif right and not left:
                imaginary_left = []
                for (x, y) in right:
                    if is_x_axis:
                        lx, ly = x, y + track_width
                    else:
                        lx, ly = x - track_width, y
                    imaginary_left.append((lx, ly))

                for r, l in zip(right, imaginary_left):
                    mid_x = (r[0] + l[0]) / 2
                    mid_y = (r[1] + l[1]) / 2
                    midpoints.append((mid_x, mid_y))

        # sort midpoints by distance from car
        midpoints.sort(key=lambda p: (p[0] - cx) ** 2 + (p[1] - cy) ** 2)

        path = [(cx, cy)] + midpoints

        # ensure we are in the correct length range
        def path_length(pts):
            return sum(math.hypot(pts[i + 1][0] - pts[i][0],
                                pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))

        L = path_length(path)
        while L < min_len and len(path) > 1:
            dx = path[-1][0] - path[-2][0]
            dy = path[-1][1] - path[-2][1]
            d = math.hypot(dx, dy)
            if d == 0:
                dx = math.cos(cyaw)
                dy = math.sin(cyaw)
                d = 1
            ux, uy = dx / d, dy / d
            new_point = (path[-1][0] + ux * step, path[-1][1] + uy * step)
            path.append(new_point)
            L = path_length(path)

        while L > max_len:
            path.pop()
            L = path_length(path)

        return path
