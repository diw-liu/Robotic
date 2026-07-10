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

import math
from heapq import heappush, heappop

OUTPUT_UNIQUE_FILE_ID = False
if OUTPUT_UNIQUE_FILE_ID:
    import hashlib, pathlib

    file_hash = hashlib.md5(pathlib.Path(__file__).read_bytes()).hexdigest()
    print(f'Unique file ID: {file_hash}')

DELTA_DIRECTIONS = {
    'n':  (-1, 0, 2),
    's':  (1, 0, 2),
    'e':  (0, 1, 2),
    'w':  (0, -1, 2),
    'nw': (-1, -1, 3),
    'ne': (-1, 1, 3),
    'sw': (1, -1, 3),
    'se': (1, 1, 3),
}

def octile_distance(p1, p2):
    dy = abs(p1[0] - p2[0])
    dx = abs(p1[1] - p2[1])
    return 2 * (dx + dy) - min(dx, dy)

class DeliveryPlanner_PartA:
    """
    Note: All print outs must be conditioned on the debug parameter.

    Required methods in this class are:

      plan_delivery(self, debug = False):
       Stubbed out below.  You may not change the method signature
        as it will be called directly by the autograder but you
        may modify the internals as needed.

      __init__:
        Required to initialize the class.  Signature can NOT be changed.
        Basic template starter code is provided.  You may choose to
        use this starter code or modify and replace it based on
        your own solution.
    """

    def __init__(self, warehouse_viewer, dropzone_location, todo, box_locations):

        self.warehouse_viewer = warehouse_viewer
        self.dropzone_location = dropzone_location
        self.todo = todo
        self.box_locations = box_locations

        # You may use these symbols indicating direction for visual debugging
        # ['^', '<', 'v', '>', '\\', '/', '[', ']']
        # or you may choose to use arrows instead
        # ['🡑', '🡐', '🡓', '🡒',  '🡔', '🡕', '🡖', '🡗']

    def get_cell(self, x, y):
        try:
            return self.warehouse_viewer[x][y]
        except IndexError:
            return '#'

    def a_star(self, start, holding_box, target):
        visited = set()

        h0 = octile_distance(start, target)
        g0 = 0
        f0 = g0 + h0
        pq = [(f0, g0, h0, start[0], start[1], [])]

        while pq:
            f, g, h, x, y, action = heappop(pq)

            if (x, y) in visited: continue            
            visited.add((x, y))

            for move_name, (dx, dy, cost) in DELTA_DIRECTIONS.items():
                nx = x + dx
                ny = y + dy
                ng = g

                val = self.get_cell(nx, ny)
                next_Action = ''
                if nx == target[0] and ny == target[1]: 
                    return (x, y), action
                elif val == '.' or (val == '@' and not holding_box):
                    next_Action = 'move ' + move_name
                    ng += cost
                else:
                    continue
                
                nh = octile_distance((nx, ny), target)
                nf = ng + nh
                new_action = action + [next_Action]
                heappush(pq, (nf, ng, nh, nx, ny, new_action))

        return None, None

    def plan_delivery(self, debug=False):
        """
        plan_delivery() is required and will be called by the autograder directly.
        You may not change the function signature for it.
        All print outs must be conditioned on the debug flag.
        """
        res_actions = []
        curr_loc = self.dropzone_location
        for box_id in self.todo:
            curr_loc, actions = self.a_star(curr_loc, False, self.box_locations[box_id])
            res_actions.extend(actions)

            res_actions.append(f"lift {box_id}")
            box_x, box_y = self.box_locations[box_id]
            self.warehouse_viewer[box_x][box_y] = '.'

            curr_loc, actions = self.a_star(curr_loc, True, self.dropzone_location)
            res_actions.extend(actions)

            for move_name, (dx, dy, cost) in DELTA_DIRECTIONS.items():
                nx = curr_loc[0] + dx
                ny = curr_loc[1] + dy
                if self.dropzone_location[0] == nx and self.dropzone_location[1] == ny:
                    res_actions.append(f"down {move_name}")
                    break

        if debug: print(res_actions)

        return res_actions

        # moves = ['move w',
        #          'move nw',
        #          'lift 1',
        #          'move se',
        #          'down e',
        #          'move ne',
        #          'lift 2',
        #          'down s']

        # if debug:
        #     for i in range(len(moves)):
        #         print(moves[i])

        # return moves


DELTA_TO_MOVE = {
    (-1, 0): 'move n',   (1, 0): 'move s',
    (0, 1): 'move e',    (0, -1): 'move w',
    (-1, -1): 'move nw', (-1, 1): 'move ne',
    (1, -1): 'move sw',  (1, 1): 'move se'
}

ALLOWED_NEXT_DIRS = {
    'n':  ['nw', 'n', 'ne'],
    's':  ['sw', 's', 'se'],
    'e':  ['ne', 'e', 'se'],
    'w':  ['nw', 'w', 'sw'],
    'nw': ['w', 'nw', 'n'],
    'ne': ['n', 'ne', 'e'],
    'sw': ['w', 'sw', 's'],
    'se': ['s', 'se', 'e'],
    None: ['n', 's', 'e', 'w', 'nw', 'ne', 'sw', 'se']
}

class PathSmoothing_PartB:
    """
    Note: All printouts must be conditioned on the debug parameter.

    Required methods in this class are:

        smooth_path(self, debug = False) which is stubbed out below.
        You may not change the method signature as it will be called directly
        by the autograder, but you may modify the internals as needed.

        __init__: required to initialize the class.  Starter code is
        provided that intializes class variables based on the definitions in
        testing_suite_partB.py.  You may choose to use this starter code
        or modify and replace it based on your own solution

    The following method is starter code you may use.
    However, it is not required and can be replaced with your
    own method(s).

        _set_initial_state_from(self, warehouse):
         creates structures based on the warehouse map

    """

    def __init__(self, warehouse, obs, path, robot_init,benchmark_path):

        self.path = path
        self.start_loc = robot_init
        self.goal_loc = self.path[-1]
        self.obs = obs
        self.warehouse_object = warehouse
        self.benchmark_path = benchmark_path

        self.delta_directions = ["n", "w", "s", "e", "nw", "ne", "se", "sw"]

        # You may use these symbols indicating direction for visual debugging
        # ['^', '<', 'v', '>', '\\', '/', '[', ']']
        # or you may choose to use arrows instead
        # ['🡑', '🡐', '🡓', '🡒',  '🡔', '🡕', '🡖', '🡗']

    def _set_initial_state_from(self, warehouse):
        """Set initial state. Optional Function

        Args:
            warehouse(list(list)): the warehouse map.
        """
        rows = len(warehouse)
        cols = len(warehouse[0])

        self.warehouse_state = [[None for j in range(cols)] for i in range(rows)]
        self.dropzone = None
        self.boxes = dict()

        for i in range(rows):
            for j in range(cols):
                this_square = warehouse[i][j]

                if this_square == '.':
                    self.warehouse_state[i][j] = '.'

                elif this_square == '#':
                    self.warehouse_state[i][j] = '#'

                elif this_square == '@':
                    self.warehouse_state[i][j] = '@'
                    self.dropzone = (i, j)

                else:  # a box
                    box_id = this_square
                    self.warehouse_state[i][j] = box_id
                    self.boxes[box_id] = (i, j)

    def remove_illegal(self, path):
        skip = set()
        res = []
        for i in range(len(path)):
            if i in skip:
                continue
            if i < len(path) - 2:
                x, y = path[i]
                for dx, dy, cost in DELTA_DIRECTIONS.values():
                    nx = x + dx
                    ny = y + dy
                    if nx == path[i + 2][0] and ny == path[i + 2][1]:
                        skip.add(i + 1)
                        break
            res.append(path[i])
        return res

    def remove_illegal_until_stable(self, path):
        prev_len = -1
        while len(path) != prev_len:
            prev_len = len(path)
            path = self.remove_illegal(path)
        return path

    def remove_duplicate(self, path):
        res = []
        for point in path:
            int_point = [int(round(point[0])), int(round(point[1]))]
            if not res or res[-1] != int_point:
                res.append(int_point)
        return res

    def get_moves(self, path):
        moves = []
        for i in range(len(path) - 1):
            r1, c1 = path[i]
            r2, c2 = path[i + 1]
            dr, dc = r2 - r1, c2 - c1
            moves.append(DELTA_TO_MOVE[(dr, dc)])
        return moves

    def smoothing(self, path, alpha=0.03, beta=0.1, tolerance=0.00001):
        newpath = [[float(point[0]), float(point[1])] for point in path]
        change = tolerance
        
        while change >= tolerance:
            change = 0.0
            for i in range(1, len(path) - 1):
                for j in range(2):
                    aux = newpath[i][j]
                    
                    newpath[i][j] += alpha * (path[i][j] - newpath[i][j])
                    newpath[i][j] += beta * (newpath[i-1][j] + newpath[i+1][j] - 2.0 * newpath[i][j])
                    
                    change += abs(aux - newpath[i][j])
        return newpath

    def a_star_partB(self, start, target, obstacles):
        visited = set()

        h0 = octile_distance(start, target)
        g0 = 0
        f0 = g0 + h0
        pq = [(f0, g0, h0, start[0], start[1], None, [list(start)])]

        while pq:
            f, g, h, x, y, last_dir, path = heappop(pq)

            if (x, y, last_dir) in visited: continue            
            visited.add((x, y, last_dir))

            if x == target[0] and y == target[1]: 
                return path

            legal_moves = ALLOWED_NEXT_DIRS[last_dir]
            for move_name in legal_moves:
                dx, dy, cost = DELTA_DIRECTIONS[move_name]
                nx = x + dx
                ny = y + dy
                ng = g

                if min(nx, ny) < 0 or nx >= len(self.warehouse_object) or ny >= len(self.warehouse_object[0]) or (nx, ny) in obstacles:
                    continue
                
                ng = g + cost
                nh = octile_distance((nx, ny), target)
                nf = ng + nh
            
                heappush(pq, (nf, ng, nh, nx, ny, move_name, path + [[nx, ny]]))

        return None, None

    def smooth_path(self, debug=True):
        """
         You may use the starter code provided above in any way you choose,
         but please condition any printouts on the debug flag.

         You can add any helper functions above, but smooth_path will be the function
         called by the autograder directly, so do not modify its inputs or returns.

         Returns:
         smooth_path should be a list of integer points
         moves should be a list of strings representing the moves your robot will make to follow the smooth path
        """
        
        obstacles = set()
        for i, j in self.obs:
            obstacles.add((i, j))

        path = self.remove_illegal_until_stable(self.path)

        smooth_path = self.smoothing(path)
        smooth_path = self.remove_duplicate(smooth_path)
        smooth_path = self.remove_illegal_until_stable(smooth_path)

        i = 0
        while i < len(smooth_path):
            current_point = tuple(smooth_path[i])
            
            if current_point in obstacles:

                start_idx = max(0, i - 2)
                end_idx = min(len(smooth_path) - 1, i + 2)

                start_repair = smooth_path[start_idx]
                target_repair = smooth_path[end_idx]

                detour = self.a_star_partB(start_repair, target_repair, obstacles)

                smooth_path = smooth_path[:start_idx] + detour + smooth_path[end_idx + 1:]
                i = max(0, start_idx)
            i += 1


        final_path = self.remove_duplicate(smooth_path)
        final_path = self.remove_illegal_until_stable(final_path)
        moves = self.get_moves(final_path)

        # if debug:
        # print("Original Path:")
        # print(self.path)
        # print("Smooth Path:")
        # print(final_path)
        # print("Moves:")
        # print(moves)

        return final_path, moves


def who_am_i():
    # Please specify your GT login ID in the whoami variable (ex: jsmith226).
    whoami = 'dliu449'
    return whoami


if __name__ == "__main__":
    """
    You may execute this file to develop and test the search algorithm prior to running
    the delivery planner in the testing suite.  Copy any test cases from the
    testing suite or make up your own.
    Run command:  python path_search.py
    """

    # Test code in here will NOT be called by the autograder
    # This section is just a provided as a convenience to help in your development/debugging process

    # Testing for Part A
    print('\n~~~ Testing for part A: ~~~\n')

    from testing_suite_partA import wrap_warehouse_object, Counter

    # test case data starts here
    # testcase 1
    warehouse = [
        '######',
        '#....#',
        '#.1#2#',
        '#..#.#',
        '#...@#',
        '######',
    ]
    todo = list('12')
    benchmark_cost = 23
    viewed_cell_count_threshold = 20
    dropzone = (4,4)
    box_locations = {
        '1': (2,2),
        '2': (2,4),
    }
    # test case data ends here

    viewed_cells = Counter()
    warehouse_access = wrap_warehouse_object(warehouse, viewed_cells)
    partA = DeliveryPlanner_PartA(warehouse_access, dropzone, todo, box_locations)
    partA.plan_delivery(debug=True)
    # Note that the viewed cells for the hard coded solution provided
    # in the initial template code will be 0 because no actual search
    # process took place that accessed the warehouse
    print('Viewed Cells:', len(viewed_cells))
    print('Viewed Cell Count Threshold:', viewed_cell_count_threshold)

    # Testing for Part B
    # testcase 1
    print('\nTesting for part B:')
    path = [[0, 0], [1, 0], [2, 0], [2, 1]]
    warehouse = ['....',
                 '....',
                 '.@..',
                 '...#']
    obs = [[3, 3]]
    robot_init = [[0, 0]],
    benchmark_path = 3

    partB = PathSmoothing_PartB(warehouse, obs, path, robot_init, benchmark_path)
    partB.smooth_path(debug=True)

