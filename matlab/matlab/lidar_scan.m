function ranges = lidar_scan(pose, boxes, p)
% LIDAR_SCAN  Simulated 2D LiDAR: ray casting against square obstacles.
%   pose  = [x y phi] of the robot (rear axle) in the lane frame
%   boxes = N-by-2 centres [x y] of the 15 cm obstacles
%   ranges: 1-by-p.lidar_n, Inf where nothing is hit (like Gazebo)
x = pose(1); y = pose(2); phi = pose(3);
ang = linspace(-p.lidar_fov, p.lidar_fov, p.lidar_n);
ox = x + p.lidar_x * cos(phi);  oy = y + p.lidar_x * sin(phi);
dx = cos(phi + ang);  dy = sin(phi + ang);
best = inf(1, p.lidar_n);
h = p.box / 2;
for k = 1:size(boxes, 1)
    bx = boxes(k, 1);  by = boxes(k, 2);
    t1x = (bx - h - ox) ./ dx;  t2x = (bx + h - ox) ./ dx;     % slab method
    t1y = (by - h - oy) ./ dy;  t2y = (by + h - oy) ./ dy;
    tmin = max(min(t1x, t2x), min(t1y, t2y));
    tmax = min(max(t1x, t2x), max(t1y, t2y));
    hit = (tmax >= tmin) & (tmax > 0);
    t = inf(1, p.lidar_n);
    t(hit) = max(tmin(hit), 0);
    best = min(best, t);
end
best(best < p.lidar_rmin | best > p.lidar_rmax) = inf;
ranges = best;
end
