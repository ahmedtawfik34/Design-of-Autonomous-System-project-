function f = plot_path(r, ttl)
% PLOT_PATH  Top view of a run: tape lines, obstacles, the robot's path and its footprint every second.
f = figure('Position', [100 100 1000 360]);
hold on;
for ly = r.tape, plot([-0.5 10.5], [ly ly], 'k-', 'LineWidth', 2); end
for k = 1:size(r.boxes, 1)
    rectangle('Position', [r.boxes(k, 1) - 0.075, r.boxes(k, 2) - 0.075, 0.15, 0.15], 'FaceColor', [0.8 0.55 0.2]);
end
plot(r.x, r.y, 'b-', 'LineWidth', 1.5);
body = [-0.04 -0.07; 0.21 -0.07; 0.21 0.07; -0.04 0.07];
for tt = 0:1:r.t(end)
    i = find(r.t >= tt, 1);
    c = cos(r.phi(i)); s = sin(r.phi(i));
    px = r.x(i) + body(:, 1) * c - body(:, 2) * s;
    py = r.y(i) + body(:, 1) * s + body(:, 2) * c;
    patch(px, py, [0.6 0.8 1.0], 'EdgeColor', 'b', 'FaceAlpha', 0.5);
end
axis equal; xlim([-0.5 10.5]); ylim([-0.5 0.8]); grid on;
xlabel('x along the road [m]'); ylabel('y [m]  (0 = centre of the right lane)');
title(ttl);
end
