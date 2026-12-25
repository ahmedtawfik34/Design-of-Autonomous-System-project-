function p = ahmed_params()
% AMR_PARAMS  Parameters of the robot, the sensors and the road (same values as the ROS 2 / Gazebo model).
%   p = ahmed_params();

% --- robot (differential drive, rear axle at the origin of the robot frame) ---
p.r        = 0.033;      % wheel radius [m]
p.L        = 0.175;      % wheel separation [m]
p.len      = 0.25;       % body length [m]   (from -0.04 to +0.21 m around the rear axle)
p.width    = 0.20;       % overall width incl. wheels [m]
p.a_max    = 1.0;        % linear acceleration limit of the drive [m/s^2]
p.tau_w    = 0.15;       % yaw-rate response time constant [s]   (calibrated against Gazebo)

% --- sensors ---
p.cam_rate    = 15;      % camera [Hz]
p.cam_delay   = 0.35;    % camera + processing + bridge delay [s]   (calibrated against Gazebo)
p.lidar_rate  = 10;      % LiDAR [Hz]
p.lidar_delay = 0.05;    % [s]
p.lidar_x     = 0.12;    % LiDAR position ahead of the rear axle [m]
p.lidar_fov   = 1.047;   % half field of view [rad]
p.lidar_n     = 240;     % rays
p.lidar_rmin  = 0.05;    p.lidar_rmax = 3.0;
p.cam_sigma_c   = 0.003; % camera noise: line position [m]
p.cam_sigma_psi = 0.003; % camera noise: lane direction [rad]
p.yaw_sigma     = 0.002; % noise of the fused heading [rad]
p.roi = [0.30 1.10];     % floor region used by the lane detector (distance ahead of the rear axle) [m]

% --- road (lane frame: x along the road, y = 0 is the centre of the RIGHT lane) ---
p.lane_w   = 0.40;       % lane width [m]
p.road_len = 10.0;       % [m]
p.tape_w   = 0.02;       % tape width [m]
p.box      = 0.15;       % obstacle size [m]
end
