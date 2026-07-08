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

def pid_thrust(target_elevation, drone_elevation, tau_p=0, tau_d=0, tau_i=0, data: dict() = {}):
    '''
    Student code for Thrust PID control. Drone's starting x, y position is (0, 0).

    Args:
    target_elevation: The target elevation that the drone has to achieve
    drone_elevation: The drone's elevation at the current time step
    tau_p: Proportional gain
    tau_i: Integral gain
    tau_d: Differential gain
    data: Dictionary that you can use to pass values across calls.
        Reserved keys:
            max_rpm_reached: (True|False) - Whether Drone has reached max RPM in both its rotors.

    Returns:
        Tuple of thrust, data
        thrust - The calculated change in thrust using PID controller
        data - A dictionary containing any values you want to pass to the next
            iteration of this function call.
            Reserved keys:
                max_rpm_reached: (True|False) - Whether Drone has reached max RPM in both its rotors.
    '''
    integral_error = data.get('integral_error', 0.0)
    last_elevation = data.get('last_elevation', drone_elevation)

    derviative_error = last_elevation - drone_elevation
    principal_error = target_elevation - drone_elevation
    if not data.get('max_rpm_reached', False):
        integral_error += principal_error

    thrust = tau_p * principal_error + tau_d * derviative_error + tau_i * integral_error
    data['integral_error'], data['last_elevation'] = integral_error, drone_elevation

    return thrust, data

def pid_roll(target_x, drone_x, tau_p=0, tau_d=0, tau_i=0, data:dict() = {}):
    '''
    Student code for PD control for roll. Drone's starting x,y position is 0, 0.

    Args:
    target_x: The target horizontal displacement that the drone has to achieve
    drone_x: The drone's x position at this time step
    tau_p: Proportional gain, supplied by the test suite
    tau_i: Integral gain, supplied by the test suite
    tau_d: Differential gain, supplied by the test suite
    data: Dictionary that you can use to pass values across calls.

    Returns:
        Tuple of roll, data
        roll - The calculated change in roll using PID controller
        data - A dictionary containing any values you want to pass to the next
            iteration of this function call.

    '''
    integral_error = data.get('integral_error', 0.0)
    last_x = data.get('last_x', drone_x)

    derviative_error = last_x - drone_x
    principal_error = target_x - drone_x
    integral_error += principal_error

    roll = tau_p * principal_error + tau_d * derviative_error + tau_i * integral_error
    data['integral_error'], data['last_x'] = integral_error, drone_x
    
    return roll, data

def compute_error(hover_error, max_vel_allowed, drone_max_vel, max_osc_allowed, total_osc):
    err = hover_error
    if max_vel_allowed and drone_max_vel > max_vel_allowed:
        err += drone_max_vel - max_vel_allowed
    if max_osc_allowed and total_osc > max_osc_allowed:
        err += total_osc - max_osc_allowed
    return err

def find_parameters_thrust(run_callback, tune='thrust', DEBUG=False, VISUALIZE=False):
    '''
    Student implementation of twiddle algorithm will go here. Here you can focus on
    tuning gain values for Thrust test cases only.

    Args:
    run_callback: A handle to DroneSimulator.run() method. You should call it with your
                PID gain values that you want to test with. It returns an error value that indicates
                how well your PID gain values followed the specified path.

    tune: This will be passed by the test harness.
            A value of 'thrust' means you only need to tune gain values for thrust.
            A value of 'both' means you need to tune gain values for both thrust and roll.

    DEBUG: Whether or not to output debugging statements during twiddle runs
    VISUALIZE: Whether or not to output visualizations during twiddle runs

    Returns:
        tuple of the thrust_params, roll_params:
            thrust_params: A dict of gain values for the thrust PID controller
              thrust_params = {'tau_p': 0.0, 'tau_d': 0.0, 'tau_i': 0.0}

            roll_params: A dict of gain values for the roll PID controller
              roll_params   = {'tau_p': 0.0, 'tau_d': 0.0, 'tau_i': 0.0}

    '''

    # Initialize a list to contain your gain values that you want to tune
    params = [2.0, 15.0, 0.0]

    # Create dicts to pass the parameters to run_callback
    thrust_params = {'tau_p': params[0], 'tau_d': params[1], 'tau_i': params[2]}

    # If tuning roll, then also initialize gain values for roll PID controller
    roll_params   = {'tau_p': 0, 'tau_d': 0, 'tau_i': 0}

    # Call run_callback, passing in the dicts of thrust and roll gain values
    # compute_error(run_callback(thrust_params, roll_params, VISUALIZE=VISUALIZE))

    # Calculate best_error from above returned values
    best_error = compute_error(*run_callback(thrust_params, roll_params, VISUALIZE=VISUALIZE))
    # best_error = compute_error(*run_callback(thrust_params, roll_params, VISUALIZE=False))

    # Implement your code to use twiddle to tune the params and find the best_error
    dp = {'tau_p': 1, 'tau_d': 1, 'tau_i': 1}
    tolerance = 0.001

    while sum(dp.values()) > tolerance:
        for key in ['tau_p', 'tau_d', 'tau_i']:
            thrust_params[key] += dp[key]
            error = compute_error(*run_callback(thrust_params, roll_params, VISUALIZE=VISUALIZE))
            # error = compute_error(*run_callback(thrust_params, roll_params, VISUALIZE=False))
            if error < best_error:
                best_error = error
                dp[key] *= 1.1
            else:
                thrust_params[key] -= 2 * dp[key]
                error = compute_error(*run_callback(thrust_params, roll_params, VISUALIZE=VISUALIZE))
                # error = compute_error(*run_callback(thrust_params, roll_params, VISUALIZE=False))
                if error < best_error:
                    best_error = error
                    dp[key] *= 1.1
                else:
                    thrust_params[key] += dp[key]
                    dp[key] *= 0.9

    # if VISUALIZE:
    #     run_callback(thrust_params, roll_params, VISUALIZE=True)

    # Return the dict of gain values that give the best error.
    return thrust_params, roll_params

def find_parameters_with_int(run_callback, tune='thrust', DEBUG=False, VISUALIZE=False):
    '''
    Student implementation of twiddle algorithm will go here. Here you can focus on
    tuning gain values for Thrust test case with Integral error

    Args:
    run_callback: A handle to DroneSimulator.run() method. You should call it with your
                PID gain values that you want to test with. It returns an error value that indicates
                how well your PID gain values followed the specified path.

    tune: This will be passed by the test harness.
            A value of 'thrust' means you only need to tune gain values for thrust.
            A value of 'both' means you need to tune gain values for both thrust and roll.

    DEBUG: Whether or not to output debugging statements during twiddle runs
    VISUALIZE: Whether or not to output visualizations during twiddle runs

    Returns:
        tuple of the thrust_params, roll_params:
            thrust_params: A dict of gain values for the thrust PID controller
              thrust_params = {'tau_p': 0.0, 'tau_d': 0.0, 'tau_i': 0.0}

            roll_params: A dict of gain values for the roll PID controller
              roll_params   = {'tau_p': 0.0, 'tau_d': 0.0, 'tau_i': 0.0}

    '''

        # Initialize a list to contain your gain values that you want to tune
    params = [2.0, 15.0, 0.0]

    # Create dicts to pass the parameters to run_callback
    thrust_params = {'tau_p': params[0], 'tau_d': params[1], 'tau_i': params[2]}

    # If tuning roll, then also initialize gain values for roll PID controller
    roll_params   = {'tau_p': 0, 'tau_d': 0, 'tau_i': 0}

    # Call run_callback, passing in the dicts of thrust and roll gain values
    # compute_error(run_callback(thrust_params, roll_params, VISUALIZE=VISUALIZE))

    # Calculate best_error from above returned values
    best_error = compute_error(*run_callback(thrust_params, roll_params, VISUALIZE=VISUALIZE))

    # Implement your code to use twiddle to tune the params and find the best_error
    dp = {'tau_p': 1, 'tau_d': 1, 'tau_i': 1}
    tolerance = 0.001

    while sum(dp.values()) > tolerance:
        for key in ['tau_p', 'tau_d', 'tau_i']:
            thrust_params[key] += dp[key]
            error = compute_error(*run_callback(thrust_params, roll_params, VISUALIZE=VISUALIZE))
            if error < best_error:
                best_error = error
                dp[key] *= 1.1
            else:
                thrust_params[key] -= 2 * dp[key]
                error = compute_error(*run_callback(thrust_params, roll_params, VISUALIZE=VISUALIZE))
                if error < best_error:
                    best_error = error
                    dp[key] *= 1.1
                else:
                    thrust_params[key] += dp[key]
                    dp[key] *= 0.9

    # Return the dict of gain values that give the best error.
    return thrust_params, roll_params

def find_parameters_with_roll(run_callback, tune='both', DEBUG=False, VISUALIZE=False):
    '''
    Student implementation of twiddle algorithm will go here. Here you will
    find gain values for Thrust as well as Roll PID controllers.

    Args:
    run_callback: A handle to DroneSimulator.run() method. You should call it with your
                PID gain values that you want to test with. It returns an error value that indicates
                how well your PID gain values followed the specified path.

    tune: This will be passed by the test harness.
            A value of 'thrust' means you only need to tune gain values for thrust.
            A value of 'both' means you need to tune gain values for both thrust and roll.

    DEBUG: Whether or not to output debugging statements during twiddle runs
    VISUALIZE: Whether or not to output visualizations during twiddle runs

    Returns:
        tuple of the thrust_params, roll_params:
            thrust_params: A dict of gain values for the thrust PID controller
              thrust_params = {'tau_p': 0.0, 'tau_d': 0.0, 'tau_i': 0.0}

            roll_params: A dict of gain values for the roll PID controller
              roll_params   = {'tau_p': 0.0, 'tau_d': 0.0, 'tau_i': 0.0}

    '''
    # Initialize a list to contain your gain values that you want to tune
    params = [2.0, 15.0, 0.0]

    # Create dicts to pass the parameters to run_callback
    thrust_params = {'tau_p': params[0], 'tau_d': params[1], 'tau_i': params[2]}

    # If tuning roll, then also initialize gain values for roll PID controller
    roll_params   = {'tau_p': 0, 'tau_d': 0, 'tau_i': 0}

    # Call run_callback, passing in the dicts of thrust and roll gain values
    # compute_error(run_callback(thrust_params, roll_params, VISUALIZE=VISUALIZE))

    # Calculate best_error from above returned values
    best_error = compute_error(*run_callback(thrust_params, roll_params, VISUALIZE=VISUALIZE))

    # Implement your code to use twiddle to tune the params and find the best_error
    thrust_dp = {'tau_p': 1, 'tau_d': 1, 'tau_i': 1}
    roll_dp = {'tau_p': 1, 'tau_d': 1, 'tau_i': 1}

    tolerance = 0.001

    while sum(thrust_dp.values()) + sum(roll_dp.values()) > tolerance:
        for motion in ['thrust', 'roll']:
            params, dp = None, None
            if motion == 'thrust':
                params = thrust_params
                dp = thrust_dp
            else:
                params = roll_params
                dp = roll_dp
            for key in ['tau_p', 'tau_d', 'tau_i']:
                params[key] += dp[key]
                error = compute_error(*run_callback(thrust_params, roll_params, VISUALIZE=VISUALIZE))
                if error < best_error:
                    best_error = error
                    dp[key] *= 1.1
                else:
                    params[key] -= 2 * dp[key]
                    error = compute_error(*run_callback(thrust_params, roll_params, VISUALIZE=VISUALIZE))
                    if error < best_error:
                        best_error = error
                        dp[key] *= 1.1
                    else:
                        params[key] += dp[key]
                        dp[key] *= 0.9
                    
    # Return the dict of gain values that give the best error.
    return thrust_params, roll_params

def who_am_i():
    # Please specify your GT login ID in the whoami variable (ex: jsmith226).
    whoami = 'dliu123'
    return whoami
