function [v_cmd, w_cmd, st] = mission_step(st, t, lines, obstacles, x_odom, y_odom, yaw, v_meas)
% MISSION_STEP  One control step: lane keeping (camera), obstacle-triggered lane change (LiDAR),
%               pure pursuit steering and a PI speed loop (encoders). Port of MissionController.step.
%   lines     : struct(psi, c) from the camera, or [] if no new camera result
%   obstacles : K-by-3 [x_near y_mean width] from the LiDAR (robot frame)
%   x_odom, y_odom, yaw : filtered odometry;  v_meas : encoder speed
if isempty(st.t_prev), dt = 0.05; else, dt = max(1e-3, t - st.t_prev); end
st.t_prev = t;

if ~isempty(lines)
    new_h = yaw + lines.psi;                                   % lane direction seen by the camera
    if isempty(st.lane_heading)
        st.lane_heading = new_h;
    else
        st.lane_heading = wrap_pi(st.lane_heading + 0.6 * wrap_pi(new_h - st.lane_heading));
    end
    st.t_lane = t;
    if isempty(st.rho), st.rho = new_h; end                    % road direction = the FIRST camera frame
end
if isempty(st.lane_heading)
    v_cmd = 0; w_cmd = 0; return;
end

% odometry -> road frame (x along the road, y to its left)
c0 = cos(st.rho); s0 = sin(st.rho);
x_r    =  x_odom * c0 + y_odom * s0;
y_road = -x_odom * s0 + y_odom * c0;
st.x_road = x_r;

if ~isempty(lines)                                             % lateral position from the tape lines
    prior = y_road + st.off;
    est = [];
    for c = lines.c(:)'
        y_line = prior + c * cos(lines.psi);                   % where this line is in the road frame
        [~, i] = min(abs(st.known - y_line));
        if abs(st.known(i) - y_line) < 0.12                    % it is one of the known tape lines
            est(end + 1) = st.known(i) - c * cos(lines.psi);   %#ok<AGROW>
        end
    end
    if ~isempty(est)
        st.off = st.off + 0.3 * (mean(est) - (y_road + st.off));
        st.t_pos = t;
    end
end
if strcmp(st.state, 'WAIT'), st.state = 'FOLLOW'; end
st.y_hat = y_road + st.off;
if (t - st.t_pos) < st.fresh, st.mode = 'CAMERA'; else, st.mode = 'ODOM'; end
theta = -wrap_pi(st.lane_heading - yaw);                       % robot heading relative to the road
ct = cos(theta); sn = sin(theta);

% obstacles: robot frame -> road frame; [distance ahead, y, lane]
obs = zeros(size(obstacles, 1), 3);
for k = 1:size(obstacles, 1)
    xn = obstacles(k, 1); ym = obstacles(k, 2);
    px = x_r + xn * ct - ym * sn;
    py = st.y_hat + xn * sn + ym * ct;
    obs(k, :) = [px - x_r, py, double(py >= 0.5 * st.W)];
end

% ---- state machine ----
if strcmp(st.state, 'FOLLOW') && strncmp(st.task, 'task2', 5)
    other = 1 - st.lane;
    if ~isempty(obs)
        mine = obs(obs(:, 3) == st.lane & obs(:, 1) > 0 & obs(:, 1) <= st.trigger, 1);
    else
        mine = [];
    end
    if ~isempty(mine)
        blocked = ~isempty(obs) && any(obs(:, 3) == other & obs(:, 1) > -0.35 & obs(:, 1) < st.trigger + 1.5);
        if ~blocked
            st.change = [x_r, st.lane * st.W, other * st.W];
            names = {'right', 'left'};
            st.events{end + 1} = sprintf('t=%.1f s  x=%.2f m  OBSTACLE in %s lane, %.2f m ahead -> changing to the %s lane', ...
                t, x_r, names{st.lane + 1}, min(mine), names{other + 1});
            st.lane = other;  st.state = 'CHANGE';
        end
    end
elseif strcmp(st.state, 'CHANGE')
    if x_r >= st.change(1) + st.D && abs(st.y_hat - st.change(3)) < 0.05
        st.events{end + 1} = sprintf('t=%.1f s  x=%.2f m  lane change finished', t, x_r);
        st.change = [];  st.state = 'FOLLOW';
    end
end

% ---- pure pursuit on the reference path ----
dx = st.Ld;
dy = path_ref(st, x_r + dx) - st.y_hat;
st.y_L = -sn * dx + ct * dy;
kappa = 2 * st.y_L / (dx^2 + dy^2);

% ---- speed: slower in curves, PI on the encoder speed, emergency stop before a collision ----
v_des = st.v_ref * max(0.6, 1 - abs(st.y_L) / 0.6);
if ~isempty(obs) && any(obs(:, 1) > 0 & obs(:, 1) < 0.35 & abs(obs(:, 2) - st.y_hat) < 0.17)
    v_des = 0;  st.mode = 'STOP';
end
err = v_des - v_meas;
st.int_v = min(max(st.int_v + err * dt, -0.3), 0.3);
v_cmd = min(max(v_des + st.kp_v * err + st.ki_v * st.int_v, 0), 1.2 * st.v_ref);
if v_des == 0, v_cmd = 0; end
w_cmd = min(max(v_cmd * kappa, -st.w_max), st.w_max);
end

function y = path_ref(st, x)
% reference lateral position of the path at distance x along the road
if isempty(st.change)
    y = st.lane * st.W;
else
    y = st.change(2) + (st.change(3) - st.change(2)) * smoothstep_s((x - st.change(1)) / st.D);
end
end
