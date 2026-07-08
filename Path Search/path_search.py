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

    def plan_delivery(self, debug=False):
        """
        plan_delivery() is required and will be called by the autograder directly.
        You may not change the function signature for it.
        All print outs must be conditioned on the debug flag.
        """

        # The following is the hard coded solution to test case 1
        print('dropzone_location=', self.dropzone_location)
        print('todo=', self.todo)
        print('box_locations=', self.box_locations)
        
        visited = set()
        start_state = (self.dropzone_location[0], self.dropzone_location[1], False, 0) # x, y, holding box, box id idx, action perform
        pq = [(0, 0, 0, start_state, None, [])]

        while pq:
            f, g, h, state, parent, action = heappop(pq)
            if state in visited: continue
            
            visited.add(state)
            x, y, holding, boxIdx = state
            
            if boxIdx == len(self.todo):
                print('Returning plan with', len(action), 'steps:', action)
                return action

            for move_name, (dx, dy, cost) in DELTA_DIRECTIONS.items():
                nx = x + dx
                ny = y + dy
                nf = f

                val = self.get_cell(nx, ny)

                new_Holding = holding
                new_BoxId = boxIdx
                next_Action = ''

                if val == '#': 
                    continue
                elif val == self.todo[boxIdx] and not holding:
                    next_Action = 'lift ' + self.todo[boxIdx]
                    new_Holding = not new_Holding
                    nx = x
                    ny = y
                    nf += 4
                elif val == '@' and holding:
                    next_Action = 'down ' + move_name
                    new_Holding = not new_Holding
                    new_BoxId += 1
                    nx = x
                    ny = y
                    nf += 2
                elif val == '.' or (val == '@' and not holding):
                    next_Action = 'move ' + move_name
                    nf += cost
                else:
                    continue

                new_state = (nx, ny, new_Holding, new_BoxId)
                new_action = action + [next_Action]
                print('push:', {
                    'state': state,
                    'move': move_name,
                    'cell': val,
                    'next_action': next_Action,
                    'new_state': new_state,
                    'new_action': new_action,
                })
                if not next_Action:
                    print('WARNING: empty action generated for state', state, 'move', move_name, 'cell', val)
                heappush(pq, (nf, 0, 0, new_state, state, new_action))
        # return []







        moves = ['move w',
                 'move nw',
                 'lift 1',
                 'move se',
                 'down e',
                 'move ne',
                 'lift 2',
                 'down s']

        if debug:
            for i in range(len(moves)):
                print(moves[i])

        return moves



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

    def smooth_path(self, debug=False):
        """
         You may use the starter code provided above in any way you choose,
         but please condition any printouts on the debug flag.

         You can add any helper functions above, but smooth_path will be the function
         called by the autograder directly, so do not modify its inputs or returns.

         Returns:
         smooth_path should be a list of integer points
         moves should be a list of strings representing the moves your robot will make to follow the smooth path
        """

        # hard code solution for TC #1
        smooth_path = [[0, 0], [1, 0], [2, 1]]
        moves = ['move s', 'move se']


        if debug:
            print("Original Path:")
            print(self.path)
            print("Smooth Path:")
            print(smooth_path)
            if len(smooth_path) > self.benchmark_path:
                print("Not enough smoothing, your path is too long.")
                print("Benmark: " + str(self.benchmark_path) + "Your Path: " + str(len(smooth_path)))
            print("Moves:")
            print(moves)

        # please make sure you remove any duplicate points in your smooth_path and your moves match your path.
        return smooth_path, moves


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

