function res = simulate_task(task, v_ref, varargin)
% SIMULATE_TASK  Closed-loop simulation of Task 1 or Task 2 (the same logic as the ROS 2 nodes).
%   res = simulate_task('task2', 1.0)
%   res = simulate_task('task2', 1.0, 'y0', 0.06, 'phi0', 0.15, 'boxes', [3 0; 6.5 0.4], 'noise', true)
% Lane frame: x along the road, y = 0 is the centre of the RIGHT lane (the robot starts in it).
% Plant: differential drive (unicycle) with an acceleration limit and a first-order yaw-rate lag;
% sensors: camera (15 Hz, delayed, noisy), LiDAR (10 Hz, delayed), heading with noise, ideal wheel odometry.
p = ahmed_params();
o.y0 = 0;  o.phi0 = 0;  o.boxes = [4 0; 8 0.4];  o.noise = false;  o.seed = 1;
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
if strcmp(task, 'task1'), o.boxes = zeros(0, 2); tape = [-0.2 0.2]; else, tape = [-0.2 0.2 0.6]; end
rng(o.seed);

dt = 0.01;  Tmax = 90;
st = mission_init(task, v_ref);
x = 0;  y = o.y0;  phi = o.phi0;  v = 0;  w = 0;               % TRUE pose in the lane frame
cp = cos(o.phi0); sp_ = sin(o.phi0);                            % odometry frame = the start pose
cam_q = {};  lid_q = {};  obs_now = zeros(0, 3);
next_cam = 0;  next_lid = 0;  next_ctl = 0;
v_cmd = 0;  w_cmd = 0;
wheels = [-0.033 0.075; 0.033 0.075; 0.033 0.100; -0.033 0.100];     % left wheel corners (robot frame)
body = [-0.04 -0.07; 0.21 -0.07; 0.21 0.07; -0.04 0.07];
n_max = round(Tmax / dt);
T = zeros(n_max, 1);  S = zeros(n_max, 6);  YR = zeros(n_max, 1);
tape_active = false(1, numel(tape));  tape_events = zeros(0, 2);  collisions = 0;  col_active = false(1, size(o.boxes, 1));
min_clear = inf;  done = false;  n = 0;  t_end = NaN;
for step = 1:n_max
    t = (step - 1) * dt;
    % ---- sensors ----
    if t >= next_cam
        ln = camera_measure([x y phi], task, p, o.noise);
        cam_q{end + 1} = {t + p.cam_delay, ln};  next_cam = next_cam + 1 / p.cam_rate;      %#ok<AGROW>
    end
    if t >= next_lid
        rg = lidar_scan([x y phi], o.boxes, p);
        lid_q{end + 1} = {t + p.lidar_delay, find_obstacles(rg, p)};  next_lid = next_lid + 1 / p.lidar_rate; %#ok<AGROW>
    end
    % ---- controller (20 Hz) ----
    if t >= next_ctl
        new = [];
        while ~isempty(cam_q) && cam_q{1}{1} <= t
            if ~isempty(cam_q{1}{2}), new = cam_q{1}{2}; end
            cam_q(1) = [];
        end
        while ~isempty(lid_q) && lid_q{1}{1} <= t
            obs_now = lid_q{1}{2};  lid_q(1) = [];
        end
        dxw = x; dyw = y - o.y0;                                 % odometry: ideal wheels, frame of the start pose
        xo = dxw * cp + dyw * sp_;  yo = -dxw * sp_ + dyw * cp;
        yawo = phi - o.phi0 + o.noise * p.yaw_sigma * randn();
        [v_cmd, w_cmd, st] = mission_step(st, t, new, obs_now, xo, yo, yawo, v);
        next_ctl = next_ctl + 0.05;
        if st.x_road >= p.road_len && ~done, done = true; t_end = t; end
    end
    if done, n = step - 1; break; end
    % ---- plant ----
    v = v + min(max(v_cmd - v, -p.a_max * dt), p.a_max * dt);
    w = w + (w_cmd - w) * min(1, dt / p.tau_w);
    x = x + v * cos(phi) * dt;  y = y + v * sin(phi) * dt;  phi = phi + w * dt;
    % ---- logging ----
    T(step) = t;  S(step, :) = [x y phi v w st.lane];  YR(step) = path_value(st, x);
    n = step;
    % ---- evaluation (true pose): wheel-on-tape contacts and collisions ----
    cph = cos(phi); sph = sin(phi);
    touch = false(1, numel(tape));
    for side = [1 -1]                                                    % left and right wheel
        wy = y + wheels(:, 1) * sph + side * wheels(:, 2) * cph;        % lateral world position of the wheel corners
        touch = touch | (tape > min(wy) - p.tape_w / 2 & tape < max(wy) + p.tape_w / 2);
    end
    for k = find(touch & ~tape_active)                                   % rising edge = a new contact
        tape_events(end + 1, :) = [x, tape(k)];                          %#ok<AGROW>
    end
    tape_active = touch;
    bw = [body(:, 1) * cph - body(:, 2) * sph + x, body(:, 1) * sph + body(:, 2) * cph + y];
    for k = 1:size(o.boxes, 1)
        px = bw(:, 1); py = bw(:, 2);
        % distance from the body corners/edges to the box (Chebyshev, sampled along the edges)
        sx = []; sy = [];
        for e = 1:4
            e2 = mod(e, 4) + 1;
            tt = linspace(0, 1, 12)';
            sx = [sx; px(e) + tt * (px(e2) - px(e))];  sy = [sy; py(e) + tt * (py(e2) - py(e))]; %#ok<AGROW>
        end
        clear_k = min(max(abs(sx - o.boxes(k, 1)), abs(sy - o.boxes(k, 2)))) - p.box / 2;
        min_clear = min(min_clear, clear_k);
        hit = clear_k < 0;
        if hit && ~col_active(k), collisions = collisions + 1; end
        col_active(k) = hit;
    end
end
T = T(1:n);  S = S(1:n, :);  YR = YR(1:n);
res.task = task;  res.v_ref = v_ref;  res.t = T;
res.x = S(:, 1);  res.y = S(:, 2);  res.phi = S(:, 3);  res.v = S(:, 4);  res.w = S(:, 5);  res.lane = S(:, 6);
res.y_ref = YR;  res.time = t_end;  res.finished = done;
res.tape_events = tape_events;  res.contacts = size(tape_events, 1);
res.collisions = collisions;  res.min_clear = min_clear;
res.events = st.events;  res.boxes = o.boxes;  res.tape = tape;
res.err = res.y - res.y_ref;                                     % true tracking error w.r.t. the reference path
end

function y = path_value(st, x)
if isempty(st.change)
    y = st.lane * st.W;
else
    y = st.change(2) + (st.change(3) - st.change(2)) * smoothstep_s((x - st.change(1)) / st.D);
end
end
