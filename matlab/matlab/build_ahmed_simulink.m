% BUILD_AMR_SIMULINK  Builds, saves and runs the Simulink model "ahmed_lane_following".
%   Run:  >> build_ahmed_simulink            (needs MATLAB + Simulink, no other toolboxes)
%
% The model is the closed loop of the robot with its lane-following controller:
%   PLANT       unicycle (differential drive):  x' = v cos(theta),  y' = v sin(theta),  theta' = w
%               speed responds like a first-order lag (acceleration limit of the drive),
%               yaw rate responds like a first-order lag (tau_w)
%   SENSING     the position y and heading theta reach the controller through a transport delay
%               (latency of the fused odometry + IMU pose)
%   CONTROLLER  pure pursuit:  w = v * 2 * y_L / (Ld^2 + dy^2),   y_L = -sin(theta)*Ld + cos(theta)*dy,
%               dy = y_ref - y;   PI loop on the speed;   yaw-rate saturation
%   REFERENCE   a lateral step (lane change command) smoothed by two first-order lags
% The obstacle-triggered decision logic of Task 2 is in the MATLAB simulation (simulate_task.m, mission_step.m);
% here the lane-change command is a step at a fixed time, to study the vehicle and the steering loop only.
clear; close all;
here = fileparts(mfilename('fullpath'));
figdir = fullfile(here, 'figures');  if ~exist(figdir, 'dir'), mkdir(figdir); end
P = simulink_params();
mdl = 'ahmed_lane_following';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);

% helper: add a block at grid position (column, row)
blk = @(type, name, col, row, varargin) add_block(type, [mdl '/' name], ...
        'Position', [40 + 150 * col, 30 + 80 * row, 40 + 150 * col + 90, 30 + 80 * row + 40], varargin{:});
S = 'simulink/';

% ---- speed loop ----
blk([S 'Sources/Constant'],               'v_ref',      0, 0, 'Value', num2str(P.v_ref));
blk([S 'Math Operations/Sum'],            'speed_error',1, 0, 'Inputs', '+-');
blk([S 'Math Operations/Gain'],           'kp',         2, 0, 'Gain', num2str(P.kp_v));
blk([S 'Math Operations/Gain'],           'ki',         2, 1, 'Gain', num2str(P.ki_v));
blk([S 'Continuous/Integrator'],          'I',          3, 1);
blk([S 'Math Operations/Sum'],            'sum_v',      4, 0, 'Inputs', '+++');
blk([S 'Discontinuities/Saturation'],     'v_sat',      5, 0, 'UpperLimit', num2str(1.2 * P.v_ref), 'LowerLimit', '0');
blk([S 'Continuous/Transfer Fcn'],        'v_lag',      6, 0, 'Numerator', '[1]', 'Denominator', sprintf('[%g 1]', P.tau_v));

% ---- reference: lane-change command ----
blk([S 'Sources/Step'],                   'lane_change',0, 3, 'Time', num2str(P.lc_time), 'Before', '0', 'After', num2str(P.lc_amp));
blk([S 'Continuous/Transfer Fcn'],        'ref_lag1',   1, 3, 'Numerator', '[1]', 'Denominator', sprintf('[%g 1]', P.tau_r));
blk([S 'Continuous/Transfer Fcn'],        'ref_lag2',   2, 3, 'Numerator', '[1]', 'Denominator', sprintf('[%g 1]', P.tau_r));

% ---- sensing and steering controller ----
blk([S 'Continuous/Transport Delay'],     'delay_y',    1, 5, 'DelayTime', num2str(P.delay), 'InitialOutput', num2str(P.y0));
blk([S 'Continuous/Transport Delay'],     'delay_theta',1, 6, 'DelayTime', num2str(P.delay), 'InitialOutput', num2str(P.phi0));
blk([S 'Signal Routing/Mux'],             'mux_ctrl',   3, 4, 'Inputs', '4');
pp = sprintf('u(4)*2*(-sin(u(2))*%g + cos(u(2))*(u(3)-u(1)))/(%g^2 + (u(3)-u(1))^2)', P.Ld, P.Ld);
blk([S 'User-Defined Functions/Fcn'],     'pure_pursuit',4, 4, 'Expr', pp);
blk([S 'Discontinuities/Saturation'],     'w_sat',      5, 4, 'UpperLimit', num2str(P.w_max), 'LowerLimit', num2str(-P.w_max));
blk([S 'Continuous/Transfer Fcn'],        'w_lag',      6, 4, 'Numerator', '[1]', 'Denominator', sprintf('[%g 1]', P.tau_w));

% ---- vehicle kinematics ----
blk([S 'Continuous/Integrator'],          'theta',      7, 6, 'InitialCondition', num2str(P.phi0));
blk([S 'Math Operations/Trigonometric Function'], 'cos_theta', 6, 7, 'Operator', 'cos');
blk([S 'Math Operations/Trigonometric Function'], 'sin_theta', 6, 8, 'Operator', 'sin');
blk([S 'Math Operations/Product'],        'x_dot',      7, 7);
blk([S 'Math Operations/Product'],        'y_dot',      7, 8);
blk([S 'Continuous/Integrator'],          'x_int',      8, 7, 'InitialCondition', '0');
blk([S 'Continuous/Integrator'],          'y_int',      8, 8, 'InitialCondition', num2str(P.y0));

% ---- logging ----
blk([S 'Signal Routing/Mux'],             'mux_out',    9, 4, 'Inputs', '6');
blk([S 'Sinks/To Workspace'],             'log',       10, 4, 'VariableName', 'ahmed_out', 'SaveFormat', 'Array', 'MaxDataPoints', 'inf');

% ---- connections ----
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');
L('v_ref/1', 'speed_error/1');   L('v_lag/1', 'speed_error/2');
L('speed_error/1', 'kp/1');      L('speed_error/1', 'ki/1');     L('ki/1', 'I/1');
L('v_ref/1', 'sum_v/1');         L('kp/1', 'sum_v/2');           L('I/1', 'sum_v/3');
L('sum_v/1', 'v_sat/1');         L('v_sat/1', 'v_lag/1');
L('lane_change/1', 'ref_lag1/1');  L('ref_lag1/1', 'ref_lag2/1');
L('y_int/1', 'delay_y/1');       L('theta/1', 'delay_theta/1');
L('delay_y/1', 'mux_ctrl/1');    L('delay_theta/1', 'mux_ctrl/2');
L('ref_lag2/1', 'mux_ctrl/3');   L('v_lag/1', 'mux_ctrl/4');
L('mux_ctrl/1', 'pure_pursuit/1');  L('pure_pursuit/1', 'w_sat/1');  L('w_sat/1', 'w_lag/1');
L('w_lag/1', 'theta/1');
L('theta/1', 'cos_theta/1');     L('theta/1', 'sin_theta/1');
L('v_lag/1', 'x_dot/1');         L('cos_theta/1', 'x_dot/2');
L('v_lag/1', 'y_dot/1');         L('sin_theta/1', 'y_dot/2');
L('x_dot/1', 'x_int/1');         L('y_dot/1', 'y_int/1');
L('x_int/1', 'mux_out/1');  L('y_int/1', 'mux_out/2');  L('theta/1', 'mux_out/3');
L('v_lag/1', 'mux_out/4');  L('w_lag/1', 'mux_out/5');  L('ref_lag2/1', 'mux_out/6');
L('mux_out/1', 'log/1');

set_param(mdl, 'StopTime', num2str(P.T), 'Solver', 'ode45', 'MaxStep', '0.01');
save_system(mdl, fullfile(here, [mdl '.slx']));
fprintf('Model saved: %s\n', fullfile(here, [mdl '.slx']));

% ---- run and plot ----
out = sim(mdl);
A = out.ahmed_out;  t = out.tout;                    % columns: x, y, theta, v, w, y_ref
fprintf('Simulation done: final speed %.2f m/s, distance %.1f m, final lateral error %.1f cm\n', A(end, 4), A(end, 1), 100 * (A(end, 2) - A(end, 6)));
f = figure('Position', [100 100 900 650]);
subplot(3, 1, 1); plot(t, A(:, 2), t, A(:, 6), '--', 'LineWidth', 1.2); grid on; ylabel('y [m]');
legend('robot', 'reference'); title('Simulink model: lane following with a lane-change command');
subplot(3, 1, 2); plot(t, A(:, 4), 'LineWidth', 1.2); grid on; ylabel('speed [m/s]');
subplot(3, 1, 3); plot(t, A(:, 5), 'LineWidth', 1.2); grid on; ylabel('yaw rate [rad/s]'); xlabel('time [s]');
print(f, fullfile(figdir, 'simulink_lane_following.png'), '-dpng', '-r150');
