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

from rait import matrix
from heapq import heappush, heappop

OUTPUT_UNIQUE_FILE_ID = False
if OUTPUT_UNIQUE_FILE_ID:
    import hashlib, pathlib
    file_hash = hashlib.md5(pathlib.Path(__file__).read_bytes()).hexdigest()
    print(f'Unique file ID: {file_hash}')

class KalmanAttr():
    def __init__(self, val):
        self.state = matrix([[val], [0], [0]])
        self.covariance = matrix([[1000, 0, 0], [0, 1000, 0], [0, 0, 1000]])

class Asteroid():
    def __init__(self, id, x, y):
      self.id = id
      self.position = {'x' : KalmanAttr(x), 'y': KalmanAttr(y)}
      
    def __getitem__(self, pos):
      return self.position[pos]

class Spaceship():
    """A class representing the Environment within which the spaceship will run,
     and containing the methods that will act on the spaceship."""

    def __init__(self, bounds, xy_start):
      """Initialize the Spaceship."""
      self.x_bounds = bounds['x']
      self.x_margin = (bounds['x'][1] - bounds['x'][0]) * 0.1
      self.y_bounds = bounds['y']
      self.y_margin = (bounds['y'][1] - bounds['y'][0]) * 0.1

      self.agent_pos_start = xy_start

      self.asteroid_dict = {}
      self.H = matrix([[1, 0, 0]])
      self.F = matrix([[1, 1, 0.5], [0, 1, 1], [0, 0, 1]])
      self.R = matrix([[0.0002]])
      self.I = matrix([[1, 0, 0], [0, 1, 0], [0, 0, 1]])

    def kalman_filter(self, asteroid, pos: str, val: int):
      # Measurement
      Z = matrix([[val]])
      y = Z - (self.H * asteroid[pos].state)
      S = self.H * asteroid[pos].covariance * self.H.transpose() + self.R
      K = asteroid[pos].covariance * self.H.transpose() * S.inverse()
      x = asteroid[pos].state + K * y
      P = (self.I - K * self.H) * asteroid[pos].covariance

      # Prediction
      asteroid[pos].state = self.F * x
      asteroid[pos].covariance = self.F * P * self.F.transpose()

      return asteroid[pos].state[0][0]

    def predict_from_observations(self, asteroid_observations):
        """Observe asteroid locations and predict their positions at time t+1.
        Parameters
        ----------
        self = a reference to the current object, the Spaceship
        asteroid_observations = A dictionary in which the keys represent asteroid IDs
        and the values are a tuple of noisy x-coordinate observations,
        and noisy y-coordinate observations taken at time t.
        asteroid_observations format:
        ```
        `{1: (x-measurement, y-measurement),
          2: (x-measurement, y-measurement)...
          100: (x-measurement, y-measurement),
          }`
        ```

        Returns
        -------
        The output of the `predict_from_observations` function should be a dictionary of tuples
        of estimated asteroid locations one timestep into the future
        (i.e. the inputs are for measurements taken at time t, and you return where the asteroids will be at time t+1).

        A dictionary of tuples containing i: (x, y), where i, x, and y are:
        i = the asteroid's ID
        x = the estimated x-coordinate of asteroid i's position for time t+1
        y = the estimated y-coordinate of asteroid i's position for time t+1
        Return format:
        `{1: (x-coordinate, y-coordinate),
          2: (x-coordinate, y-coordinate)...
          100: (x-coordinate, y-coordinate)
          }`
        """
        # To view the visualization with the default pdf output (incorrect) uncomment the line below
        # return asteroid_observations

        # FOR STUDENT TODO: Update the Spaceship's estimate of where the asteroids will be located in the next time step
        
        res = {}
        for id, (x, y) in asteroid_observations.items():
          if id not in self.asteroid_dict:
            self.asteroid_dict[id] = Asteroid(id, x, y)
          asteroid = self.asteroid_dict[id]
          nx = self.kalman_filter(asteroid, 'x', x)
          ny = self.kalman_filter(asteroid, 'y', y)
          res[id] = (nx, ny)
        
        return res


    def jump(self, asteroid_observations, agent_data):
        """ Return the id of the asteroid the spaceship should jump/hop onto in the next timestep
        ----------
        self = a reference to the current object, the Spaceship
        asteroid_observations: Same as predict_from_observations method
        agent_data: a dictionary containing agent related data:
        'jump_distance' - a float representing agent jumping distance,
        'ridden_asteroid' - an int representing the ID of the ridden asteroid if available, None otherwise.
        Note: 'agent_pos_start' - A tuple representing the (x, y) position of the agent at t=0 is available in the constructor.

        agent_data format:
        {'ridden_asteroid': None,
         'jump_distance': agent.jump_distance,
         }
        Returns
        -------
        You are to return two items.
        1: idx, this represents the ID of the asteroid on which to jump if a jump should be performed in the next timestep.
        Return None if you do not intend to jump on an asteroid in the next timestep
        2. Return the estimated positions of the asteroids (i.e. the output of 'predict_from_observations method)
        IFF you intend to have them plotted in the visualization. Otherwise return None
        -----
        an example return
        idx to hop onto in the next timestep: 3,
        estimated_results = {1: (x-coordinate, y-coordinate),
          2: (x-coordinate, y-coordinate)}

        return 3, estimated_return

        """
        # FOR STUDENT TODO: Update the idx of the asteroid on which to jump
        next_state = self.predict_from_observations(asteroid_observations)

        curId = agent_data["ridden_asteroid"]
        radius = agent_data["jump_distance"]

        x, y = self.agent_pos_start
        if curId:
          x, y = next_state[curId]

        pq = []
        for id, (nx, ny) in next_state.items():
          dist = ((x - nx)**2 + (y - ny)**2) ** 0.5
          if dist > radius * 0.6:
            continue
          
          if self.x_bounds[1] <= nx or self.x_bounds[0] >= nx:
            continue
          
          if self.y_bounds[1] < ny or self.y_bounds[0] > ny:
            continue 

          vx = self.asteroid_dict[id].position['x'].state[1][0]
          if vx > 0 and (self.x_bounds[1] - nx) < self.x_margin:
            continue
            
          if vx < 0 and (nx - self.x_bounds[0]) < self.x_margin:
            continue

          vy = self.asteroid_dict[id].position['y'].state[1][0]
          if vy > 0 and (self.y_bounds[1] - ny) < self.y_margin:
            continue

          if vy < 0:
            continue

          heappush(pq, (-ny, id))

        if not pq:
          return None, next_state

        _, idx = heappop(pq)

        if idx == curId:
          return None, next_state

        return idx, next_state

def who_am_i():
    # Please specify your GT login ID in the whoami variable (ex: jsmith226).
    whoami = 'dliu123'
    return whoami
