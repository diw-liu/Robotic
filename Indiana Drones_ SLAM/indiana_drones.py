######################################################################
# This file copyright the Georgia Institute of Technology
#
# Permission is given to students to use or modify this file (only)
# to work on their assignments.
#
# You may NOT publish this file or make it available to others not in
# the course.
#
######################################################################

# If you see different scores locally and on Gradescope, this may be because:
# - you forgot that the test cases for each are different (e.g., if your
#   solution is not robust enough, you may pass Test Case 4 locally but still
#   fail Test Case 4 on Gradescope, or vice-versa);
# - you are uploading a different file than the one you are executing locally
#   (i.e., if this local ID doesn't match the ID on Gradescope, this indicates
#   that you uploaded a different file), in which case you should use the
#   OUTPUT_UNIQUE_FILE_ID to determine if this is the case; and/or
# - you modified one of the other files in the project in a way that causes your
#   local results to differ (since those changes don't carry over to
#   Gradescope), in which case you should download a fresh copy of all the
#   project files.

"""
 === Introduction ===

   The assignment is broken up into two parts.

   Part A:
        Create a SLAM implementation to process a series of landmark measurements (location of tree centers) and movement updates.
        The movements are defined for you so there are no decisions for you to make, you simply process the movements
        given to you.
        Hint: A planner with an unknown number of motions works well with an online version of SLAM.

    Part B:
        Here you will create the action planner for the drone.  The returned actions will be executed with the goal being to navigate to
        and extract the treasure from the environment marked by * while avoiding obstacles (trees).
        Actions:
            'move distance steering'
            'extract treasure_type x_coordinate y_coordinate'
        Example Actions:
            'move 1 1.570963'
            'extract * 1.5 -0.2'

    Note: All of your estimates should be given relative to your drone's starting location.

    Details:
    - Start position
      - The drone will land at an unknown location on the map, however, you can represent this starting location
        as (0,0), so all future drone location estimates will be relative to this starting location.
    - Measurements
      - Measurements will come from trees located throughout the terrain.
        * The format is {'landmark id':{'distance':0.0, 'bearing':0.0, 'type':'D', 'radius':0.5}, ...}
      - Only trees that are within the horizon distance will return measurements. Therefore new trees may appear as you move through the environment.
    - Movements
      - Action: 'move 1.0 1.570963'
        * The drone will turn counterclockwise 90 degrees [1.57 radians] first and then move 1.0 meter forward.
      - Movements are stochastic due to, well, it being a robot.
      - If max distance or steering is exceeded, the drone will not move.
      - Action: 'extract * 1.5 -0.2'
        * The drone will attempt to extract the specified treasure (*) from the current location of the drone (1.5, -0.2).
      - The drone must be within 0.25 distance to successfully extract a treasure.

    The drone will always execute a measurement first, followed by an action.
    The drone will have a time limit of 10 seconds to find and extract all of the needed treasures.
"""

from typing import Dict, List
from rait import matrix
from math import *

OUTPUT_UNIQUE_FILE_ID = False
if OUTPUT_UNIQUE_FILE_ID:
    import hashlib, pathlib
    file_hash = hashlib.md5(pathlib.Path(__file__).read_bytes()).hexdigest()
    print(f'Unique file ID: {file_hash}')

class SLAM:
    """Create a basic SLAM module.
    """

    def __init__(self, measurement_noise: float = 0.05, motion_noise: float = 0.01):
        """Initialize SLAM components here.
        """
        self.measurement_noise = measurement_noise
        self.motion_noise = motion_noise

        self.orientation = 0.0
        self.landmark_map = {}

        self.Omega = matrix()
        self.Omega.zero(2, 2)
        self.Omega.value[0][0] = 1.0
        self.Omega.value[1][1] = 1.0

        self.Xi = matrix()
        self.Xi.zero(2, 1)

    # Provided Functions
    def get_coordinates(self):
        """
        Retrieves the estimated (x, y) locations in meters of the drone and all landmarks (trees) when called.

        Args: None

        Returns:
            The (x,y) coordinates in meters of the drone and all landmarks (trees) in the format:
                    {
                        'self': (x, y),
                        '<landmark_id_1>': (x1, y1),
                        '<landmark_id_2>': (x2, y2),
                        ....
                    }
        """
        # TODO:
        mu = self.Omega.inverse() * self.Xi
        coordinates = {
            'self': (float(mu.value[0][0]), float(mu.value[1][0]))
        }

        for lm_id, idx in self.landmark_map.items():
            coordinates[lm_id] = (float(mu.value[idx][0]), float(mu.value[idx + 1][0]))

        return coordinates

    def process_measurements(self, measurements: Dict):
        """
        Process a new series of measurements and update (x,y) location of drone and landmarks

        Args:
            measurements: Collection of measurements of tree positions and radius
                in the format {'landmark id':{'distance': float <meters>, 'bearing':float <radians>, 'type': char, 'radius':float <meters>}, ...}

        """
        # TODO:
        weight = 1.0 / self.measurement_noise
                
        for landmark_id, measurement in measurements.items():
            distance = measurement['distance']
            bearing = measurement['bearing']

            if landmark_id not in self.landmark_map:
                idx = len(self.landmark_map) * 2 + 2
                self.landmark_map[landmark_id] = idx

                dim = self.Omega.dimx
                self.Omega = self.Omega.expand(dim + 2, dim + 2, list(range(dim)), list(range(dim)))
                self.Xi = self.Xi.expand(dim + 2, 1, list(range(dim)), [0])
            
            landmark_idx = self.landmark_map[landmark_id]

            angle = self.orientation + bearing
            dx = distance * cos(angle)
            dy = distance * sin(angle)

            for b, change in enumerate([dx, dy]):
                matrix_position_idx, matrix_landmark_idx = b, landmark_idx + b

                self.Omega.value[matrix_position_idx][matrix_position_idx] += weight
                self.Omega.value[matrix_landmark_idx][matrix_landmark_idx] += weight
                self.Omega.value[matrix_position_idx][matrix_landmark_idx] -= weight
                self.Omega.value[matrix_landmark_idx][matrix_position_idx] -= weight

                self.Xi.value[matrix_position_idx][0] -= change * weight
                self.Xi.value[matrix_landmark_idx][0] += change * weight

    def process_movement(self, distance: float, steering: float):
        """
        Process a new movement and update (x,y) location of drone

        Args:
            distance: distance to move in meters
            steering: amount to turn in radians
        """
        # TODO:
        self.orientation = (self.orientation + steering) % (2.0 * pi)

        dx = distance * cos(self.orientation)
        dy = distance * sin(self.orientation)

        weight = 1.0 / self.motion_noise
        dim = self.Omega.dimx

        idxs = [0, 1] + list(range(4, dim + 2))
        self.Omega = self.Omega.expand(dim + 2, dim + 2, idxs, idxs)
        self.Xi = self.Xi.expand(dim + 2, 1, idxs, [0])

        for b, d_val in enumerate([dx, dy]):
            old_p, new_p = b, 2 + b
            self.Omega.value[old_p][old_p] += weight
            self.Omega.value[new_p][new_p] += weight
            self.Omega.value[old_p][new_p] -= weight
            self.Omega.value[new_p][old_p] -= weight
            self.Xi.value[old_p][0] -= d_val * weight
            self.Xi.value[new_p][0] += d_val * weight

        rem = list(range(2, dim + 2))
        A = self.Omega.take([0, 1], [0, 1])
        B = self.Omega.take([0, 1], rem)
        Xi_a = self.Xi.take([0, 1], [0])

        self.Omega = self.Omega.take(rem, rem) - B.transpose() * A.inverse() * B
        self.Xi = self.Xi.take(rem, [0]) - B.transpose() * A.inverse() * Xi_a

class IndianaDronesPlanner:
    """
    Create a planner to navigate the drone to reach and extract the treasure marked by * from an unknown start position while avoiding obstacles (trees).
    """

    def __init__(self, max_distance: float, max_steering: float):
        """
        Initialize your planner here.

        Args:
            max_distance: the max distance the drone can travel in a single move in meters.
            max_steering: the max steering angle the drone can turn in a single move in radians.
        """
        # TODO
        self.max_distance = max_distance
        self.max_steering = max_steering
        self.margin = 0.25
        self.robot = SLAM(0.01, 0.01) 

    def line_circle_intersect(self, first_point, second_point, origin, radius):
        """ Checks if a line segment between two points intersects a circle of a certain radius and origin

        Args: 
            first_point : (x,y)
            second_point : (x,y)
            origin : (x,y)
            radius : r

        Returns:
            intersect : True/False
        
        """
        
        ###REFERENCE###
        #https://math.stackexchange.com/questions/275529/check-if-line-intersects-with-circles-perimeter
        x1, y1 = first_point
        x2, y2 = second_point
        
        ox,oy = origin
        r = radius
        x1 -= ox
        y1 -= oy
        x2 -= ox
        y2 -= oy
        a = (x2 - x1)**2 + (y2 - y1)**2
        b = 2*(x1*(x2 - x1) + y1*(y2 - y1))
        c = x1**2 + y1**2 - r**2
        disc = b**2 - 4*a*c

        if a == 0:
            if c <= 0:
                return True
            else:
                return False
        else: 

            if (disc <= 0):
                return False
            sqrtdisc = sqrt(disc)
            t1 = (-b + sqrtdisc)/(2*a)
            t2 = (-b - sqrtdisc)/(2*a)
            if((0 < t1 and t1 < 1) or (0 < t2 and t2 < 1)):
                return True
            return False

    def check_crash(self, old_position, new_position):
        for tree in self.tree_locs_on_map:
            origin = (tree['x'], tree['y'])
            if self.line_circle_intersect(old_position, new_position, origin,  tree['radius'] + self.margin):
                return True
        return False

    def get_radian(self, distance: float, ideal: float, cur_pos: tuple):
        x, y = cur_pos
        best_move = None
        step  = 0.1
        offset = 0.0
        while offset <= self.max_steering:
            for steering in (ideal + offset, ideal - offset):
                if steering < -self.max_steering or steering > self.max_steering: continue

                new_x = x + distance * cos(self.robot.orientation + steering)
                new_y = y + distance * sin(self.robot.orientation + steering)

                if not self.check_crash((x, y), (new_x, new_y)):
                    best_move = (distance, steering)
                    break
            if best_move:
                break
            offset += step
        return best_move

    def get_new_position(self, cur_pos: tuple, new_pos: tuple):
        x, y = cur_pos
        tx, ty = new_pos

        distance = min(self.max_distance, sqrt((tx - x)**2 + (ty - y)**2))
        bearing = atan2(ty - y, tx - x)
        ideal = bearing - self.robot.orientation
        ideal = ((ideal + pi) % (2*pi)) - pi
        ideal = max(-self.max_steering, min(self.max_steering, ideal))

        best_move = None
        while not best_move:
            best_move = self.get_radian(distance, ideal, cur_pos)
            distance *= 0.5
        return best_move
        
    def next_move(self, measurements: Dict, treasure_location: Dict):
        """Next move based on the current set of measurements.

        Args:
            measurements: Collection of measurements of tree positions and radius in the format
                          {'landmark id':{'distance': float <meters>, 'bearing':float <radians>, 'type': char, 'radius':float <meters>}, ...}
            treasure_location: Location of Treasure in the format {'x': float <meters>, 'y':float <meters>, 'type': char '*'}

        Return: action: str, points_to_plot: dict [optional]
            action (str): next command to execute on the drone.
                allowed:
                    'move distance steering'
                    'move 1.0 1.570963'  - Turn left 90 degrees and move 1.0 distance.

                    'extract treasure_type x_coordinate y_coordinate'
                    'extract * 1.5 -0.2' - Attempt to extract the treasure * from your current location (x = 1.5, y = -0.2).
                                           This will succeed if the specified treasure is within the minimum sample distance.

            points_to_plot (dict): point estimates (x,y) to visualize if using the visualization tool [optional]
                            'self' represents the drone estimated position
                            <landmark_id> represents the estimated position for a certain landmark
                format:
                    {
                        'self': (x, y),
                        '<landmark_id_1>': (x1, y1),
                        '<landmark_id_2>': (x2, y2),
                        ....
                    }
        """
        # TODO
        self.robot.process_measurements(measurements)
        coords = self.robot.get_coordinates()

        self.tree_locs_on_map = []
        for lm_id, m in measurements.items():
            if lm_id in coords:
                lx, ly = coords[lm_id]
                self.tree_locs_on_map.append({
                    'x': lx,
                    'y': ly,
                    'radius': m['radius'],
                    'type': m['type'],
                })
                
        x, y = coords['self']
        tx, ty = treasure_location['x'], treasure_location['y']
        treasure_distance = sqrt((tx - x)**2 + (ty - y)**2)

        if treasure_distance < self.margin * 0.8:
            return f'extract * {tx} {ty}'

        distance, steering = self.get_new_position((x, y), (tx, ty))
        self.robot.process_movement(distance, steering)
        return f'move {distance} {steering}'

def who_am_i():
    # Please specify your GT login ID in the whoami variable (ex: jsmith226).
    whoami = 'dliu449'
    return whoami
