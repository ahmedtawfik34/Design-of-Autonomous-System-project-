function r = ekf_run(seed, slip)
% EKF_RUN  One run of the wheel odometry + IMU fusion test (Extended Kalman filter, same as ekf_core.py).
%   r = ekf_run(seed, slip)      slip = 0: wheels with a 3 % rotation scale error only
%                                slip = 1: additionally the wheels slip for 6 s (40 % extra rotation)
% The robot weaves left and right at 0.4 m/s for 60 s. The gyro has an unknown bias of 0.015 rad/s.
% State x = [X Y theta b]: position, heading, gyro bias. Prediction: encoder speed + gyro yaw rate.
% Correction: heading computed from the wheels.
rng(seed);
wrap = @(a) mod(a + pi, 2 * pi) - pi;
dt = 0.02;  T = 60;  N = round(T / dt);
gyro_sigma = 0.002;  odom_sigma = 0.05;  bias = 0.015;  v = 0.4;  step_noise = 0.0005;
R = odom_sigma^2;
x = [0; 0; 0; 0];  P = diag([1e-4 1e-4 1e-3 1e-4]);
Xt = 0; Yt = 0; tht = 0;  oth = 0; Xo = 0; Yo = 0;  gth = 0;
r.t = (1:N)' * dt;
r.e_odo = zeros(N, 1); r.e_gyr = r.e_odo; r.e_ekf = r.e_odo; r.p_odo = r.e_odo; r.p_ekf = r.e_odo; r.b_est = r.e_odo;
for k = 1:N
    t = k * dt;  w = 0.6 * sin(2 * pi * t / 15);                   % true yaw rate
    Xt = Xt + v * cos(tht) * dt;  Yt = Yt + v * sin(tht) * dt;  tht = tht + w * dt;
    gyro = w + bias + gyro_sigma * randn();                        % IMU
    sc = 1.03;  if slip && t > 20 && t < 26, sc = 1.40; end       % wheels over-count the rotation
    oth = oth + w * dt * sc + step_noise * randn();
    gth = gth + gyro * dt;
    Xo = Xo + v * cos(oth) * dt;  Yo = Yo + v * sin(oth) * dt;
    % --- EKF prediction (encoder speed + gyro) ---
    X = x(1); Y = x(2); th = x(3); b = x(4);
    x = [X + v * cos(th) * dt; Y + v * sin(th) * dt; wrap(th + (gyro - b) * dt); b];
    F = eye(4);  F(1, 3) = -v * sin(th) * dt;  F(2, 3) = v * cos(th) * dt;  F(3, 4) = -dt;
    Q = diag([(0.005 * dt)^2, (0.005 * dt)^2, (gyro_sigma * dt)^2, 1e-10 * dt]);
    P = F * P * F' + Q;
    % --- EKF correction with the wheel heading (every second step) ---
    if mod(k, 2) == 0
        innov = wrap(wrap(oth) - x(3));
        S = P(3, 3) + R;  K = P(:, 3) / S;
        x = x + K * innov;  x(3) = wrap(x(3));
        P = (eye(4) - K * [0 0 1 0]) * P;
    end
    r.e_odo(k) = wrap(oth - tht) * 180 / pi;  r.e_gyr(k) = wrap(gth - tht) * 180 / pi;  r.e_ekf(k) = wrap(x(3) - tht) * 180 / pi;
    r.p_odo(k) = hypot(Xo - Xt, Yo - Yt);  r.p_ekf(k) = hypot(x(1) - Xt, x(2) - Yt);  r.b_est(k) = x(4);
end
rms = @(a) sqrt(mean(a .^ 2));
r.rms_odo = rms(r.e_odo);  r.rms_gyr = rms(r.e_gyr);  r.rms_ekf = rms(r.e_ekf);
r.pos_odo = r.p_odo(end);  r.pos_ekf = r.p_ekf(end);  r.bias_end = r.b_est(end);  r.bias_true = bias;
end
