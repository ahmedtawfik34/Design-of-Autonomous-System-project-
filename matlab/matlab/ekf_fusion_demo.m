% EKF_FUSION_DEMO  Sensor fusion of the wheel odometry and the IMU gyro (same Extended Kalman filter as the ROS 2
%   node "localization"). Two scenarios, 30 random runs each, results are medians:
%     1) no slip: the wheels only have a 3 % rotation scale error
%     2) wheel slip: in addition the wheels slip for 6 s (40 % extra rotation)
%   The gyro has an unknown bias (0.015 rad/s) that the filter has to estimate.
%   Run:  >> ekf_fusion_demo
clear; close all;
here = fileparts(mfilename('fullpath'));
figdir = fullfile(here, 'figures');  if ~exist(figdir, 'dir'), mkdir(figdir); end
nruns = 30;
names = {'no slip (3 % scale error)', 'wheel slip for 6 s'};
rep = cell(1, 2);
fprintf('\nEKF sensor fusion: %d random runs per scenario (medians)\n', nruns);
fprintf('  %-28s | heading RMS [deg]   | final position error [m] | EKF better (heading / position) | gyro bias\n', 'scenario');
fprintf('  %-28s | odo -> EKF (gyro)   | odo -> EKF               |                                 | estimate\n', '');
for s = 1:2
    M = zeros(nruns, 7);
    for k = 1:nruns
        r = ekf_run(k, s - 1);
        M(k, :) = [r.rms_odo r.rms_ekf r.rms_gyr r.pos_odo r.pos_ekf r.bias_end 0];
    end
    fprintf('  %-28s | %4.1f -> %4.1f (%4.1f) | %5.2f -> %5.2f          | %2d / %2d of %d                  | %.4f\n', names{s}, ...
        median(M(:, 1)), median(M(:, 2)), median(M(:, 3)), median(M(:, 4)), median(M(:, 5)), ...
        sum(M(:, 2) < M(:, 1)), sum(M(:, 5) < M(:, 4)), nruns, median(M(:, 6)));
    [~, order] = sort(M(:, 5));  rep{s} = ekf_run(order(ceil(nruns / 2)), s - 1);     % the run with the median EKF position error
end
fprintf('  (true gyro bias 0.015 rad/s; the gyro alone, without the bias estimate, is off by about 30 degrees)\n\n');

f = figure('Position', [100 100 1100 700]);
for s = 1:2
    r = rep{s};
    subplot(3, 2, s);     plot(r.t, r.e_odo, r.t, r.e_gyr, r.t, r.e_ekf, 'LineWidth', 1.2); grid on;
    ylabel('heading error [deg]'); title(['Representative run: ' names{s}]); if s == 1, legend('wheel odometry', 'gyro only', 'EKF'); end
    subplot(3, 2, 2 + s); plot(r.t, r.p_odo, r.t, r.p_ekf, 'LineWidth', 1.2); grid on; ylabel('position error [m]');
    if s == 1, legend('wheel odometry', 'EKF'); end
    subplot(3, 2, 4 + s); plot(r.t, r.b_est, 'LineWidth', 1.2); hold on; plot([0 60], [0.015 0.015], 'r--'); grid on;
    ylabel('gyro bias [rad/s]'); xlabel('time [s]'); if s == 1, legend('estimate', 'true'); end
end
print(f, fullfile(figdir, 'ekf_fusion.png'), '-dpng', '-r150');
