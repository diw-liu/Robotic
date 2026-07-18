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

OUTPUT_UNIQUE_FILE_ID = False
if OUTPUT_UNIQUE_FILE_ID:
    import hashlib, pathlib

    file_hash = hashlib.md5(pathlib.Path(__file__).read_bytes()).hexdigest()
    print(f'Unique file ID: {file_hash}')

DELTA_DIRECTIONS = {
    'w':  (0, -1, 2),
    'nw': (-1, -1, 3),
    'n':  (-1, 0, 2),
    'ne': (-1, 1, 3),
    'e':  (0, 1, 2),
    'se': (1, 1, 3),
    's':  (1, 0, 2),
    'sw': (1, -1, 3),
}

# Compass order for Part B stochastic outcomes (±1 slanted, ±2 sideways)
STOCHASTIC_DIRS = ['n', 'nw', 'w', 'sw', 's', 'se', 'e', 'ne']

class DeliveryPlanner_PartA:
    """
    Note: All print outs must be conditioned on the debug parameter.

    Required methods in this class are:

        generate_policies(self, debug = False):
         Stubbed out below. You may not change the method signature
         as it will be called directly by the autograder but you
         may modify the internals as needed.

        __init__:
         Required to initialize the class.  Signature can NOT be changed.
         Basic template starter code is provided.  You may choose to
         use this starter code or modify and replace it based on
         your own solution.

    The following method is starter code you may use.
    However, it is not required and can be replaced with your
    own method(s).

        _set_initial_state_from(self, warehouse):
         creates structures based on the warehouse map

    """

    def __init__(self, warehouse, warehouse_cost, todo):

        self._set_initial_state_from(warehouse)
        self.warehouse_cost = warehouse_cost
        self.todo = todo

        # You may use these symbols indicating direction for visual debugging
        # ['^', '<', 'v', '>', '\\', '/', '[', ']']
        # or you may choose to use arrows instead
        # ['🡑', '🡐', '🡓', '🡒',  '🡔', '🡕', '🡖', '🡗']

    def _set_initial_state_from(self, warehouse):
        """Set initial state.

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

    def compute_value(self, grid, goal, boxId = -1, debug=False):
        M, N = len(self.warehouse_cost), len(self.warehouse_cost[0])
        value = [[float('inf') for col in range(N)] for row in range(M)]
        policy = [["-1" for col in range(N)] for row in range(M)]
        
        change = True
        while change:
            change = False

            for x in range(M):
                for y in range(N):
                    if goal[0] == x and goal[1] == y:
                        if value[x][y] > 0:
                            value[x][y] = 0
                            change = True
                    elif grid[x][y] != '#':
                        for move_name, (dx, dy, cost) in DELTA_DIRECTIONS.items():
                            x2 = x + dx
                            y2 = y + dy

                            if min(x2, y2) >= 0 and x2 < M and y2 < N and grid[x2][y2] != "#":
                                v2 = value[x2][y2] + self.warehouse_cost[x2][y2]
                                action = f"move {move_name}"

                                if goal[0] == x2 and goal[1] == y2:
                                    if boxId != -1:
                                        v2 += 4
                                        action = f"lift {boxId}"
                                    else:
                                        v2 += 2
                                        action = f"down {move_name}"
                                else:
                                    v2 += cost

                                if v2 < value[x][y]:
                                    change = True
                                    value[x][y] = v2
                                    policy[x][y] = action

        if boxId == -1:
            x, y = self.dropzone
            M, N = len(grid), len(grid[0])
            best_v, best_a = float('inf'), '-1'
            for move_name, (dx, dy, move_cost) in DELTA_DIRECTIONS.items():
                x2, y2 = x + dx, y + dy
                if min(x2, y2) >= 0 and x2 < M and y2 < N and grid[x2][y2] != '#':
                    v2 = move_cost + self.warehouse_cost[x2][y2] + value[x2][y2]
                    if v2 < best_v:
                        best_v, best_a = v2, f'move {move_name}'
            policy[x][y] = best_a

        return policy
                     
    def generate_policies(self, debug=False):
        """
        generate_policies() is required and will be called by the autograder directly.
        You may not change the function signature for it.
        All print outs must be conditioned on the debug flag.
        """

        grid = self.warehouse_state
        to_box_policy = []
        deliver_policy = []

        for todo in self.todo:
            to_box_policy = self.compute_value(grid, self.boxes[todo], todo)
            gx, gy = self.boxes[todo]
            to_box_policy[gx][gy] = "B"
            deliver_policy = self.compute_value(grid, self.dropzone)

        return (to_box_policy, deliver_policy)


class DeliveryPlanner_PartB:
    """
    [Doc string same as Part A]
    Note: All print outs must be conditioned on the debug parameter.

    Required methods in this class are:

        generate_policies(self, debug = False):
         Stubbed out below. You may not change the method signature
         as it will be called directly by the autograder but you
         may modify the internals as needed.

        __init__:
         Required to initialize the class.  Signature can NOT be changed.
         Basic template starter code is provided.  You may choose to
         use this starter code or modify and replace it based on
         your own solution.

    The following method is starter code you may use.
    However, it is not required and can be replaced with your
    own method(s).

        _set_initial_state_from(self, warehouse):
         creates structures based on the warehouse map

    """

    def __init__(self, warehouse, warehouse_cost, todo, stochastic_probabilities):

        self._set_initial_state_from(warehouse)
        self.warehouse_cost = warehouse_cost
        self.todo = todo
        self.stochastic_probabilities = stochastic_probabilities

        # You may use these symbols indicating direction for visual debugging
        # ['^', '<', 'v', '>', '\\', '/', '[', ']']
        # or you may choose to use arrows instead
        # ['🡑', '🡐', '🡓', '🡒',  '🡔', '🡕', '🡖', '🡗']

    def _set_initial_state_from(self, warehouse):
        """Set initial state.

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

    def compute_value(self, grid, goal, boxId = -1, debug=False):
        COLLISION_COST = 100
        M, N = len(self.warehouse_cost), len(self.warehouse_cost[0])
        value = [[1e6 for col in range(N)] for row in range(M)]
        policy = [["-1" for col in range(N)] for row in range(M)]
        probs = {
            0: self.stochastic_probabilities['as_intended'],
            1: self.stochastic_probabilities['slanted'],
            2: self.stochastic_probabilities['sideways'],
        }

        change = True
        while change:
            change = False

            for x in range(M):
                for y in range(N):
                    if goal[0] == x and goal[1] == y:
                        if value[x][y] > 0:
                            value[x][y] = 0
                            change = True
                        continue

                    if grid[x][y] == '#':
                        continue
                    
                    best_v = float('inf')
                    best_action = '-1'
                    for a in range(len(STOCHASTIC_DIRS)):
                        expected = 0
                        for i in range(-2, 3):
                            a2 = STOCHASTIC_DIRS[(a + i) % len(STOCHASTIC_DIRS)]
                            dx, dy, cost = DELTA_DIRECTIONS[a2]
                            x2, y2 = x + dx, y + dy
                            p2 = probs[abs(i)]

                            if min(x2, y2) >= 0 and x2 < M and y2 < N and grid[x2][y2] != "#":
                                expected += p2 * (cost + self.warehouse_cost[x2][y2] + value[x2][y2])
                            else:
                                expected += p2 * (COLLISION_COST + self.warehouse_cost[x][y] + value[x][y])

                        intended_direction = STOCHASTIC_DIRS[a]
                        dx, dy, _ = DELTA_DIRECTIONS[STOCHASTIC_DIRS[a]]
                        x2, y2 = x + dx, y + dy
                        if (x2, y2) == (goal[0], goal[1]):
                            expected = (4 if boxId != -1 else 2) + self.warehouse_cost[x2][y2] + value[x2][y2]
                            action = f"lift {boxId}" if boxId != -1 else f"down {intended_direction}"
                        else:
                            action = f"move {intended_direction}"

                        if expected < best_v:
                            best_v = expected
                            best_action = action

                    if best_v < value[x][y]:
                        change = True
                        value[x][y] = best_v
                        policy[x][y] = best_action

        if boxId == -1:
            x, y = self.dropzone
            best_v, best_a = float('inf'), '-1'
            for move_name, (dx, dy, move_cost) in DELTA_DIRECTIONS.items():
                x2, y2 = x + dx, y + dy
                if min(x2, y2) >= 0 and x2 < M and y2 < N and grid[x2][y2] != '#':
                    v2 = move_cost + self.warehouse_cost[x2][y2] + value[x2][y2]
                    if v2 < best_v:
                        best_v, best_a = v2, f'move {move_name}'
            policy[x][y] = best_a

        return policy

    def generate_policies(self, debug=False):
        """
        generate_policies() is required and will be called by the autograder directly.
        You may not change the function signature for it.
        All print outs must be conditioned on the debug flag.
        """

        grid = self.warehouse_state
        to_box_policy = []
        deliver_policy = []

        for todo in self.todo:
            to_box_policy = self.compute_value(grid, self.boxes[todo], todo)
            gx, gy = self.boxes[todo]
            to_box_policy[gx][gy] = "B"
            deliver_policy = self.compute_value(grid, self.dropzone)

        print(to_box_policy, deliver_policy)
        return (to_box_policy, deliver_policy, None, None)

        # # The following is the hard coded solution to test case 1
        # to_box_policy = [
        #     ['B', 'lift 1', 'move w'],
        #     ['lift 1', -1, 'move nw'],
        #     ['move n', 'move nw', 'move n'],
        # ]

        # to_zone_policy = [
        #     ['move e', 'move se', 'move s'],
        #     ['move se', -1, 'down s'],
        #     ['move e', 'down e', 'move n'],
        # ]

        # if debug:
        #     print("\nTo Box Policy:")
        #     for i in range(len(to_box_policy)):
        #         print(to_box_policy[i])

        #     print("\nTo Zone Policy:")
        #     for i in range(len(to_zone_policy)):
        #         print(to_zone_policy[i])

        # # For debugging purposes you may wish to return values associated with each policy.
        # # Replace the default values of None with your grid of values below and turn on the
        # # VERBOSE_FLAG in the testing suite.
        # to_box_values = None
        # to_zone_values = None
        # return (to_box_policy, to_zone_policy, to_box_values, to_zone_values)


def who_am_i():
    # Please specify your GT login ID in the whoami variable (ex: jsmith226).
    whoami = 'dliu449'
    return whoami


if __name__ == "__main__":
    """
    You may execute this file to develop and test the search algorithm prior to running
    the delivery planner in the testing suite.  Copy any test cases from the
    testing suite or make up your own.
    Run command:  python warehouse.py
    """

    # Test code in here will NOT be called by the autograder
    # This section is just a provided as a convenience to help in your development/debugging process

    # Testing for Part A
    # testcase 1
    print('\n~~~ Testing for part A: ~~~')
    warehouse = ['1..',
                 '.#.',
                 '..@']

    warehouse_cost = [[3, 5, 2],
                      [10, math.inf, 2],
                      [2, 10, 2]]

    todo = ['1']

    partA = DeliveryPlanner_PartA(warehouse, warehouse_cost, todo)
    partA.generate_policies(debug=True)

    # Testing for Part B
    # testcase 1
    print('\n~~~ Testing for part B: ~~~')
    warehouse = ['1..',
                 '.#.',
                 '..@']

    warehouse_cost = [[13, 5, 6],
                      [10, math.inf, 2],
                      [2, 11, 2]]

    todo = ['1']

    stochastic_probabilities = {
        'as_intended': .70,
        'slanted': .1,
        'sideways': .05,
    }

    partB = DeliveryPlanner_PartB(warehouse, warehouse_cost, todo, stochastic_probabilities)
    partB.generate_policies(debug=True)
