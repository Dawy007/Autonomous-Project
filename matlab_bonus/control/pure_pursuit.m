function [delta, goal, Ld] = pure_pursuit(X, Y, psi, v, path, veh, ctrl)
%% pure_pursuit.m - steering angle from the ESTIMATED pose (rear-axle reference)
Ld = min(max(ctrl.Ld0 + ctrl.k_v*v, ctrl.Ld_min), ctrl.Ld_max);
xq = X + linspace(0, 3*Ld, 200);
yq = lane_path(xq, path);
k = find(hypot(xq - X, yq - Y) >= Ld, 1);
if isempty(k), k = numel(xq); end
goal = [xq(k); yq(k)];
alpha = atan2(goal(2) - Y, goal(1) - X) - psi;
dist  = hypot(goal(1) - X, goal(2) - Y);
delta = atan2(2*veh.L*sin(alpha), dist);
delta = min(max(delta, -veh.max_steer), veh.max_steer);
end
