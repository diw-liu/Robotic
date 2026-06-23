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

# These import statements give you access to library functions which you may
# (or may not?) want to use.
import random
import time
from math import *
from body import *
from solar_system import *
from satellite import *

N = 1000

class Particle():
    def __init__(self, source=None):
        if source is None:
            self.x = (random.random() * 8 - 4) * AU 
            self.y = (random.random() * 8 - 4) * AU 
            self.orientation = (atan2(self.y, self.x) + pi / 2) % (2.0 * pi)
        else:
            self.x = source.x
            self.y = source.y
            self.orientation = source.orientation

    def move(self, distance, steering):
        beta = (distance * tan(steering)) / 10.2
        self.orientation = (self.orientation + beta) % (2.0 * pi)
        self.x = self.x + (distance * cos(self.orientation))
        self.y = self.y + (distance * sin(self.orientation))

    def fuzz(self, distance_sigma, steering_sigma):
        distance = random.gauss(0, distance_sigma) * AU
        self.x += distance * cos(self.orientation)
        self.y += distance * sin(self.orientation)
        self.orientation = (self.orientation + random.gauss(0, steering_sigma)) % (2.0 * pi)
        
    def getCoordinate(self):
        return (self.x, self.y)

    def clone(self):
        return Particle(source=self)

def estimate_next_pos(gravimeter_measurement, get_theoretical_gravitational_force_at_point, distance, steering, other=None):
    """
    Estimate the next (x,y) position of the satelite.
    This is the function you will have to write for part A.
    :param gravimeter_measurement: float
        A floating point number representing
        the measured magnitude of the gravitation pull of all the planets
        felt at the target satellite at that point in time.
    :param get_theoretical_gravitational_force_at_point: Func
        A function that takes in (x,y) and outputs a float representing the magnitude of the gravitation pull from
        of all the planets at that (x,y) location at that point in time.
    :param distance: float
        The target satellite's motion distance
    :param steering: float
        The target satellite's motion steering
    :param other: any
        This is initially None, but if you return an OTHER from
        this function call, it will be passed back to you the next time it is
        called, so that you can use it to keep track of important information
        over time. (We suggest you use a dictionary so that you can store as many
        different named values as you want.)
    :return:
        estimate: Tuple[float, float]. The (x,y) estimate of the target satellite at the next timestep
        other: any. Any additional information you'd like to pass between invocations of this function
        optional_points_to_plot: List[Tuple[float, float, float]].
            A list of tuples like (x,y,h) to plot for the visualization
    """
    # time.sleep(1)  # uncomment to pause for the specified seconds each timestep

    # example of how to get the gravity magnitude at a point in the solar system:
    # gravity_magnitude = get_theoretical_gravitational_force_at_point(-1*AU, 1*AU)

    # # TODO - remove this canned answer which makes this template code
    # # pass one test case once you start to write your solution....
    # xy_estimate = (139048139368.39096, -2225218287.6720667)

    # # You may optionally also return a list of (x,y,h) points that you would like
    # # the PLOT_PARTICLES=True visualizer to plot for visualization purposes.
    # # If you include an optional third value, it will be plotted as the heading
    # # of your particle.
    # optional_points_to_plot = [(1*AU, 1*AU), (2*AU, 2*AU), (3*AU, 3*AU)]  # Sample (x,y) to plot
    # optional_points_to_plot = [(1*AU, 1*AU, 0.5), (2*AU, 2*AU, 1.8), (3*AU, 3*AU, 3.2)]  # (x,y,heading)

    if other == None:
        other = []
        while len(other) < N:
            p = Particle()
            if abs(get_theoretical_gravitational_force_at_point(p.x, p.y) - gravimeter_measurement) / gravimeter_measurement < 0.02:
                other.append(p)
    particles = other

    w = []
    for i in range(N):
        error_force = abs(get_theoretical_gravitational_force_at_point(particles[i].x, particles[i].y) - gravimeter_measurement)
        weight = exp((- (error_force ** 2) / (2 * 1e-7 ** 2)))
        w.append(weight)

    p1 = []
    idx = int(random.random() * N)
    beta = 0.0
    mw = max(w)
    for i in range(N):
        beta += random.random() * 2.0 * mw
        while beta > w[idx]:
            beta -= w[idx]
            idx = (idx + 1) % N
        p1.append(particles[idx].clone())
    particles = p1

    for particle in particles:
        particle.move(distance, steering)
        particle.fuzz(1e-7, 0.05)
    other = particles
    
    sum_x = sum(part.x for part in particles)
    sum_y = sum(part.y for part in particles)
    xy_estimate = (sum_x / N, sum_y / N)
    optional_points_to_plot = [(part.x, part.y, part.orientation) for part in particles]

    return xy_estimate, other, optional_points_to_plot

def computeError(particle, percent_illuminated_measurements, percent_illuminated_sense_func):
    x, y = particle.x, particle.y
    percent_illuminated_sense = percent_illuminated_sense_func(x, y)
    error = 0
    for i in range(len(percent_illuminated_measurements)):
        error += abs(percent_illuminated_sense[i] - percent_illuminated_measurements[i])
    return error / len(percent_illuminated_measurements)

def next_angle(solar_system, percent_illuminated_measurements, percent_illuminated_sense_func,
               distance, steering, other=None):
    """
    Gets the next angle at which to send out an sos message to the home planet,
    the last planet in the solar system.
    This is the function you will have to write for part B.
    :param solar_system: SolarSystem
        A model of the solar system containing the sun and planets as Bodys (contains positions, velocities, and masses)
        Planets are listed in order from closest to furthest from the sun
    :param percent_illuminated_measurements: List[float]
        A list of floating point number from 0 to 100 representing
        the measured percent illumination of each planet in order from closest to furthest to sun
        as seen by the target satellite.
    :param percent_illuminated_sense_func: Func
        A function that takes in (x,y) and outputs the list of percent illuminated measurements of each planet
        as would be seen by satellite at that (x,y) location.
    :param distance: float
        The target satellite's motion distance
    :param steering: float
        The target satellite's motion steering
    :param other: any
        This is initially None, but if you return an OTHER from
        this function call, it will be passed back to you the next time it is
        called, so that you can use it to keep track of important information
        over time. (We suggest you use a dictionary so that you can store as many
        different named values as you want.)
    :return:
        bearing: float. The absolute angle from the satellite to send an sos message between -pi and pi
        xy_estimate: Tuple[float, float]. The (x,y) estimate of the target satellite at the next timestep
        other: any. Any additional information you'd like to pass between invocations of this function
        optional_points_to_plot: List[Tuple[float, float, float]].
            A list of tuples like (x,y,h) to plot for the visualization
    """

    # # At what angle to send an SOS message this timestep
    # bearing = 0.0
    # xy_estimate = (110172640485.32968, -66967324464.19617)

    # # You may optionally also return a list of (x,y) or (x,y,h) points that
    # # you would like the PLOT_PARTICLES=True visualizer to plot.
    # optional_points_to_plot = [ (1*AU,1*AU), (2*AU,2*AU), (3*AU,3*AU) ]  # Sample plot points
    if other == None:
        other = []
        while len(other) < N:
            p = Particle()
            if computeError(p, percent_illuminated_measurements, percent_illuminated_sense_func) < 5:
                other.append(p)
    particles = other

    w = []
    for i in range(N):
        error = computeError(particles[i], percent_illuminated_measurements, percent_illuminated_sense_func)
        weight = exp((- (error ** 2) / (2 * 2 ** 2)))
        w.append(weight)

    p1 = []
    idx = int(random.random() * N)
    beta = 0.0
    mw = max(w)
    for i in range(N):
        beta += random.random() * 2.0 * mw
        while beta > w[idx]:
            beta -= w[idx]
            idx = (idx + 1) % N
        p1.append(particles[idx].clone())
    particles = p1

    for particle in particles:
        particle.move(distance, steering)
        particle.fuzz(1e-7, 0.005)
    other = particles
    
    sum_x = sum(part.x for part in particles)
    sum_y = sum(part.y for part in particles)
    xy_estimate = (sum_x / N, sum_y / N)
    optional_points_to_plot = [(part.x, part.y, part.orientation) for part in particles]

    home_planet_x, home_planet_y = solar_system.get_all_bodies()[-1].r
    bearing = atan2(home_planet_y - xy_estimate[1], home_planet_x - xy_estimate[0])

    return bearing, xy_estimate, other, optional_points_to_plot


def who_am_i():
    # Please specify your GT login ID in the whoami variable (ex: jsmith226).
    whoami = 'dliu449'
    return whoami
