function lines = camera_measure(pose, task, p, noisy)
% CAMERA_MEASURE  What the lane detector would output for the true robot pose (tape lines in the robot frame).
%   pose = [x y phi] in the lane frame.  lines = struct('psi', .., 'c', ..) or [] if no line is visible.
%   psi = lane direction relative to the robot, c = lateral positions of the visible lines at X = 0 (left +).
%   A line is visible if it falls inside the camera's field of view somewhere in the ROI (width ~ 0.52 * distance).
y = pose(2); phi = pose(3);
if strcmp(task, 'task1'), tape = [-0.2 0.2]; else, tape = [-0.2 0.2 0.6]; end
psi = -phi;
c = (tape - y) ./ cos(phi);                       % line positions at X = 0 in the robot frame
X = linspace(p.roi(1), p.roi(2), 30);
vis = false(size(c));
for k = 1:numel(c)
    Yk = c(k) + X * tan(psi);                     % the line seen at distances X
    vis(k) = any(abs(Yk) <= 0.52 * X);
end
if ~any(vis), lines = []; return; end
c = sort(c(vis), 'descend');
if noisy
    c = c + p.cam_sigma_c * randn(size(c));
    psi = psi + p.cam_sigma_psi * randn();
end
lines.psi = psi;  lines.c = c;
end
