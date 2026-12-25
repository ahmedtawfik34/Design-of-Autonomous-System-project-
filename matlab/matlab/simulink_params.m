function P = simulink_params()
% SIMULINK_PARAMS  Parameters of the Simulink model (same robot and sensor delays as the ROS 2 / MATLAB simulation).
P.T       = 20;       % simulation time [s]
P.v_ref   = 0.8;      % cruise speed [m/s]
P.Ld      = 0.9;      % pure-pursuit look-ahead [m]     (0.5 + 1.0 * (v_ref - 0.4), see mission_init.m)
P.tau_w   = 0.15;     % yaw-rate response [s]
P.tau_v   = 0.20;     % speed response (acceleration limit of the drive, as a lag) [s]
P.delay   = 0.10;     % latency of the fused pose (odometry + IMU) used for steering [s]
P.w_max   = 2.0;      % yaw-rate limit [rad/s]
P.kp_v    = 0.8;  P.ki_v = 0.5;                    % PI speed loop
P.y0      = 0.08;     % start: 8 cm to the left of the lane centre [m]
P.phi0    = 0.10;     % start: rotated 5.7 degrees [rad]
P.lc_time = 4;        % lane-change command at this time [s]
P.lc_amp  = 0.4;      % lateral shift: 0.4 m = one lane to the left (0 = plain lane following)
P.tau_r   = 0.4;      % smoothing of the lane-change command (two first-order lags) [s]
end
