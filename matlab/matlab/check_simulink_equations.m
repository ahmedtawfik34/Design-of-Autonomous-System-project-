% CHECK_SIMULINK_EQUATIONS  Simulates the SAME equations as the Simulink model "ahmed_lane_following"
%   (plain MATLAB code, fixed step). Use it to see the expected result, or when Simulink is not available.
%   Run:  >> check_simulink_equations
clear; close all;
P = simulink_params();
dt = 0.001;  N = round(P.T / dt);  nd = round(P.delay / dt);
x = 0; y = P.y0; th = P.phi0; vv = 0; ww = 0; I = 0; r1 = 0; r2 = 0;
ybuf = P.y0 * ones(nd + 1, 1);  thbuf = P.phi0 * ones(nd + 1, 1);       % transport delays
out = zeros(N, 7);
for k = 1:N
    t = (k - 1) * dt;
    ym = ybuf(1);  thm = thbuf(1);                                      % delayed measurements (camera)
    ystep = P.lc_amp * (t >= P.lc_time);                                % lane change command (step)
    yref = r2;                                                          % smoothed by two first-order lags
    % controller (pure pursuit) and speed loop
    e_y = yref - ym;
    kappa_v = vv * 2 * (-sin(thm) * P.Ld + cos(thm) * e_y) / (P.Ld^2 + e_y^2);
    w_cmd = min(max(kappa_v, -P.w_max), P.w_max);
    e_v = P.v_ref - vv;
    v_cmd = min(max(P.v_ref + P.kp_v * e_v + I, 0), 1.2 * P.v_ref);
    % plant
    x = x + vv * cos(th) * dt;  y = y + vv * sin(th) * dt;  th = th + ww * dt;
    vv = vv + (v_cmd - vv) / P.tau_v * dt;
    ww = ww + (w_cmd - ww) / P.tau_w * dt;
    I = I + P.ki_v * e_v * dt;
    r1 = r1 + (ystep - r1) / P.tau_r * dt;  r2 = r2 + (r1 - r2) / P.tau_r * dt;
    ybuf = [ybuf(2:end); y];  thbuf = [thbuf(2:end); th];
    out(k, :) = [t x y th vv ww yref];
end
t = out(:, 1); y = out(:, 3); yref = out(:, 7);
fprintf('\nSimulink equations: v_ref %.1f m/s, start %.0f cm off and rotated %.1f deg, lane change of %.1f m at t = %.0f s\n', ...
        P.v_ref, 100 * P.y0, P.phi0 * 180 / pi, P.lc_amp, P.lc_time);
fprintf('  lateral error before the lane change (t = 3..4 s): max %.1f cm\n', 100 * max(abs(y(t >= 3 & t < 4) - yref(t >= 3 & t < 4))));
fprintf('  after the lane change (t > %.0f s):                  max %.1f cm\n', P.lc_time + 6, 100 * max(abs(y(t > P.lc_time + 6) - yref(t > P.lc_time + 6))));
fprintf('  final speed %.2f m/s, distance travelled %.1f m\n\n', out(end, 5), out(end, 2));
figure; subplot(2, 1, 1); plot(t, y, t, yref, '--'); grid on; ylabel('y [m]'); legend('robot', 'reference');
title('Equations of the Simulink model'); subplot(2, 1, 2); plot(t, out(:, 5), t, out(:, 6)); grid on;
xlabel('time [s]'); legend('speed [m/s]', 'yaw rate [rad/s]');
