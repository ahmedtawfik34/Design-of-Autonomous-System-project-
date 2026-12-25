% RUN_ALL  MATLAB simulation of the AMR project: Task 1 and Task 2, speed sweeps, robustness tests,
%          figures, and a comparison with the Gazebo / ROS 2 results.
%   Run it from this folder:  >> run_all
%   Needs only base MATLAB (no toolboxes).  Figures are saved in the folder "figures".
clear; clc; close all;
here = fileparts(mfilename('fullpath'));
figdir = fullfile(here, 'figures');
if ~exist(figdir, 'dir'), mkdir(figdir); end
save_fig = @(f, name) print(f, fullfile(figdir, name), '-dpng', '-r150');

fprintf('\n================ AMR simulation in MATLAB ================\n');

%% 1. Task 2 at 1.0 m/s: the full run -------------------------------------------------------------
r2 = simulate_task('task2', 1.0);
fprintf('\n[1] Task 2 at 1.0 m/s\n');
fprintf('    finished in %.1f s | tape contacts %d | collisions %d | closest approach %.1f cm\n', ...
        r2.time, r2.contacts, r2.collisions, 100 * r2.min_clear);
for k = 1:numel(r2.events), fprintf('    %s\n', r2.events{k}); end
fprintf('    tape contacts at x = %s m\n', mat2str(round(r2.tape_events(:, 1)' * 100) / 100));
f1 = plot_path(r2, 'Task 2: obstacle avoidance with lane switching (1.0 m/s)');
save_fig(f1, 'task2_path.png');

f2 = figure('Position', [100 100 900 700]);
subplot(4, 1, 1); plot(r2.t, 100 * r2.err, 'LineWidth', 1.2); grid on;
ylabel('path error [cm]'); title('Task 2 at 1.0 m/s: tracking error, speed and yaw rate');
subplot(4, 1, 2); plot(r2.t, r2.v, 'LineWidth', 1.2); grid on; ylabel('speed [m/s]');
subplot(4, 1, 3); plot(r2.t, r2.w, 'LineWidth', 1.2); grid on; ylabel('yaw rate [rad/s]');
subplot(4, 1, 4); plot(r2.t, r2.y, 'b', r2.t, r2.y_ref, 'r--', 'LineWidth', 1.2); grid on;
ylabel('y [m]'); xlabel('time [s]'); legend('true position', 'reference path');
save_fig(f2, 'task2_signals.png');

%% 2. Task 1: lane following, also from a bad start -------------------------------------------------
r1 = simulate_task('task1', 1.2);
r1b = simulate_task('task1', 1.2, 'y0', 0.08, 'phi0', 0.20, 'noise', true);
fprintf('\n[2] Task 1 at 1.2 m/s\n');
fprintf('    centred start:        %.1f s, max path error %.1f cm, contacts %d\n', r1.time, 100 * max(abs(r1.err)), r1.contacts);
fprintf('    8 cm off, 11.5 deg:   %.1f s, error after 2 s: max %.1f cm, contacts %d\n', r1b.time, ...
        100 * max(abs(r1b.err(r1b.t > 2))), r1b.contacts);
f3 = plot_path(r1b, 'Task 1: lane following from a bad start (8 cm off, rotated 11.5 deg, noisy sensors)');
save_fig(f3, 'task1_path.png');

%% 3. Speed sweeps and comparison with Gazebo ---------------------------------------------------------
gaz1 = [0.4 25.1; 0.6 16.7; 0.8 12.7; 1.0 10.4; 1.2 8.9];                       % Gazebo: speed, time
gaz2 = [0.6 19.2 4 22.1; 0.8 15.1 4 17.9; 1.0 12.3 4 14.9; 1.2 10.8 4 12.9];     % speed, time, contacts, closest [cm]
fprintf('\n[3] Task 1 speed sweep (MATLAB model vs Gazebo)\n');
fprintf('    speed [m/s] | MATLAB time [s] | Gazebo time [s] | contacts\n');
t1m = zeros(size(gaz1, 1), 1);
for i = 1:size(gaz1, 1)
    r = simulate_task('task1', gaz1(i, 1));  t1m(i) = r.time;
    fprintf('    %9.1f   | %13.1f   | %13.1f   | %d\n', gaz1(i, 1), r.time, gaz1(i, 2), r.contacts);
end
fprintf('\n    Task 2 speed sweep (MATLAB model vs Gazebo)\n');
fprintf('    speed | time MATLAB / Gazebo [s] | contacts M / G | collisions | closest M / G [cm]\n');
t2m = zeros(size(gaz2, 1), 1);
for i = 1:size(gaz2, 1)
    r = simulate_task('task2', gaz2(i, 1));  t2m(i) = r.time;
    fprintf('    %4.1f  | %9.1f / %-9.1f      | %4d / %-4d     | %6d     | %6.1f / %.1f\n', gaz2(i, 1), ...
            r.time, gaz2(i, 2), r.contacts, gaz2(i, 3), r.collisions, 100 * r.min_clear, gaz2(i, 4));
end
f4 = figure('Position', [100 100 800 380]);
plot(gaz1(:, 1), gaz1(:, 2), 'bo-', gaz1(:, 1), t1m, 'b^--', gaz2(:, 1), gaz2(:, 2), 'rs-', gaz2(:, 1), t2m, 'rv--', 'LineWidth', 1.2);
grid on; xlabel('cruise speed [m/s]'); ylabel('completion time [s]');
legend('Task 1 Gazebo', 'Task 1 MATLAB', 'Task 2 Gazebo', 'Task 2 MATLAB');
title('Completion time: MATLAB model vs Gazebo simulation');
save_fig(f4, 'speed_sweep.png');

%% 4. Robustness: other obstacle positions, off-centre and rotated starts (1.0 m/s) --------------------
cases = {
  'boxes 3 m right, 6.5 m left',                [3 0; 6.5 0.4],  0,     0,     12.4, 4;
  'boxes 3 m left, 6 m right',                  [3 0.4; 6 0],    0,     0,     11.6, 2;
  'start 6 cm off, rot 8.6 deg (boxes 4/8)',    [4 0; 8 0.4],    0.06,  0.15,  12.4, 4;
  'start -7 cm, rot -11.5 deg (boxes 3/6.5)',   [3 0; 6.5 0.4], -0.07, -0.20,  12.1, 4;
  'start 5 cm, rot 5.7 deg (boxes 3 left/6 r)', [3 0.4; 6 0],    0.05,  0.10,  12.1, 2 };
fprintf('\n[4] Robustness at 1.0 m/s (with sensor noise)\n');
fprintf('    case                                         | time M / G [s] | contacts M / G | collisions\n');
for i = 1:size(cases, 1)
    r = simulate_task('task2', 1.0, 'boxes', cases{i, 2}, 'y0', cases{i, 3}, 'phi0', cases{i, 4}, 'noise', true);
    fprintf('    %-44s | %5.1f / %-6.1f  | %4d / %-4d    | %d\n', cases{i, 1}, r.time, cases{i, 5}, r.contacts, cases{i, 6}, r.collisions);
end
fprintf('\nFigures saved in %s\n\n', figdir);
