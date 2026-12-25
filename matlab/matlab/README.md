# MATLAB / Simulink part (optional bonus, Section 5.7)

A MATLAB model of the whole system and a Simulink model of the vehicle with its steering controller.
The MATLAB simulation runs the **same logic as the ROS 2 nodes** (lane lines from the camera, obstacle detection
from the LiDAR, pure pursuit, lane-change state machine, PI speed loop) on a model of the vehicle with the sensor
delays measured in Gazebo, and its results are compared with the Gazebo results.

Needs only base MATLAB (R2018b or later); the Simulink part also needs Simulink. No other toolboxes.

## Files

| File | What it is |
|---|---|
| `run_all.m` | **Start here.** Runs Task 1 and Task 2, speed sweeps and robustness tests, prints the comparison with Gazebo, saves the figures in `figures/` |
| `simulate_task.m` | Closed-loop simulation of one run (vehicle + sensors + controller + evaluation) |
| `mission_init.m`, `mission_step.m` | The controller: port of `mission_core.py` (camera correction, lane-change state machine, pure pursuit, PI speed loop) |
| `camera_measure.m` | Model of the lane detector output (tape line positions and lane direction, field of view, noise) |
| `lidar_scan.m`, `find_obstacles.m` | Simulated LiDAR (ray casting) and obstacle clustering (port of `obstacle_core.py`) |
| `ahmed_params.m` | Robot, sensor and road parameters (same values as the Gazebo model) |
| `plot_path.m`, `smoothstep_s.m`, `wrap_pi.m` | Helpers |
| `ekf_fusion_demo.m`, `ekf_run.m` | Wheel odometry + IMU fusion with the Extended Kalman filter (same filter as the `localization` node): 30 random runs with and without wheel slip, medians, and a representative plot |
| `build_ahmed_simulink.m` | **Builds, saves and runs the Simulink model** `ahmed_lane_following.slx` |
| `simulink_params.m` | Parameters of the Simulink model |
| `check_simulink_equations.m` | The Simulink model's equations as plain code (expected result; works without Simulink) |
| `expected_output.txt` | What the scripts print (for comparison) |

## How to run

    >> cd matlab
    >> run_all                    % about 10 s, prints the tables and saves figures/*.png
    >> ekf_fusion_demo            % sensor fusion
    >> build_ahmed_simulink         % builds ahmed_lane_following.slx, simulates it and plots the result
    >> check_simulink_equations   % same equations without Simulink

## Vehicle model

Differential drive (unicycle), with an acceleration limit and a first-order yaw-rate response:

    x' = v cos(theta)     y' = v sin(theta)     theta' = w
    v = r (wR + wL) / 2   w = r (wR - wL) / L          r = 0.033 m,  L = 0.175 m
    w  follows w_cmd with time constant 0.15 s,  |dv/dt| <= 1 m/s^2

Sensor delays used (calibrated so that the model reproduces the Gazebo behaviour): camera 0.35 s, LiDAR 0.05 s.

## Results: MATLAB model vs Gazebo (ROS 2)

Task 2 at 1.0 m/s: 12.8 s in MATLAB, 12.3 s in Gazebo; 4 tape contacts at the divider in both
(x = 2.96, 3.53, 6.79, 7.48 m in MATLAB; 2.91, 3.5, 6.71, 7.35 m in Gazebo); 0 collisions; closest approach to a
box 17.5 cm (MATLAB) and 16.5 cm (Gazebo). Over all speeds and test cases the completion times agree within
about 0.2 to 0.6 s and the number of contacts is identical. See `expected_output.txt`.

## Simulink model `ahmed_lane_following`

Blocks: Integrators (x, y, theta), Trigonometric Function and Product (kinematics), Transfer Fcn (speed and
yaw-rate responses, smoothing of the lane-change command), Transport Delay (latency of the pose estimate), Fcn
(pure pursuit), Saturation, Sum/Gain/Integrator (PI speed loop), Mux and To Workspace (logging).
The lane-change command is a step at t = 4 s (0.4 m = one lane); the obstacle-triggered decision of Task 2 is in
the MATLAB simulation. With the robot starting 8 cm off the lane centre and rotated 5.7 degrees at 0.8 m/s, the
lateral error settles below 1 cm before the lane change and to 0.1 cm after it.

Note on the delay: steering uses the fused odometry + IMU pose (latency about 0.1 s) and the camera only corrects
it slowly. Feeding the controller the raw 0.35 s camera delay instead makes the loop oscillate (about 3.5 cm).

## What was tested

The scripts use only the MATLAB-compatible core language and were run and checked in GNU Octave 8.4 (all numbers
above come from these runs). The Simulink builder was checked for consistent wiring (every block present, every
input connected once, valid port numbers) and its equations were simulated in `check_simulink_equations.m`.

## Sensor fusion result (`ekf_fusion_demo.m`)

The robot weaves left and right for 60 s; the gyro has an unknown bias of 0.015 rad/s, the wheels have a 3 % rotation
scale error, and in the second scenario they also slip for 6 s. Medians of 30 random runs:

| Scenario | Heading error, odometry to EKF | Final position error, odometry to EKF |
|---|---|---|
| No slip | 3.1 to 3.1 degrees | 0.79 to 0.59 m |
| Wheel slip for 6 s | 8.7 to 7.7 degrees | 1.54 to 0.79 m (better in 30 of 30 runs) |

The filter estimates the gyro bias (0.0151 rad/s without slip, true 0.015), which turns a useless gyro (about 30
degrees of error) into a usable one. It helps most when the wheels slip (the position error halves), and it is
neutral on heading when they do not, because the wheel heading is its only absolute reference. A slip event also
disturbs the bias estimate (0.020). In the full system the camera adds an absolute heading reference (the lane
direction), and in Gazebo the wheels do not slip, so the fused pose is as good as the odometry there.
