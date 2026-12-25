function obs = find_obstacles(ranges, p)
% FIND_OBSTACLES  Cluster the LiDAR hits into obstacles (port of obstacle_core.py).
%   obs: K-by-3 [x_near y_mean width] in the robot frame (x forward from the rear axle, y left),
%        sorted by distance. Empty (0-by-3) if nothing is seen.
gap = 0.08;  min_points = 3;  max_width = 0.6;  y_lim = 0.9;
n = numel(ranges);
a = linspace(-p.lidar_fov, p.lidar_fov, n);
X = p.lidar_x + ranges .* cos(a);
Y = ranges .* sin(a);
ok = isfinite(ranges) & ranges >= p.lidar_rmin & ranges <= p.lidar_rmax & abs(Y) <= y_lim;
idx = find(ok);
obs = zeros(0, 3);
cur = [];
for ii = 1:numel(idx)
    i = idx(ii);
    if ~isempty(cur) && ((i - cur(end)) > 2 || hypot(X(i) - X(cur(end)), Y(i) - Y(cur(end))) > gap)
        obs = add_cluster(obs, cur, X, Y, min_points, max_width);
        cur = [];
    end
    cur(end + 1) = i;                                            %#ok<AGROW>
end
if ~isempty(cur)
    obs = add_cluster(obs, cur, X, Y, min_points, max_width);
end
if ~isempty(obs), obs = sortrows(obs); end
end

function obs = add_cluster(obs, c, X, Y, min_points, max_width)
if numel(c) < min_points, return; end
w = max(Y(c)) - min(Y(c));
if w > max_width, return; end                                     % a wall, not a box or a bag
obs(end + 1, :) = [min(X(c)), mean(Y(c)), w];
end
