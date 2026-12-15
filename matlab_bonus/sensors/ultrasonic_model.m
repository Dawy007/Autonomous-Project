function z = ultrasonic_model(x, obstacles, U)
%% ultrasonic_model.m - simulated HC-SR04 reading [m]; NaN = no echo
% x = true state [X;Y;psi;v]. A cylinder is seen when any part of it is inside
% the cone. The reading is the distance to the nearest visible surface.
sx = x(1) + U.x*cos(x(3));
sy = x(2) + U.x*sin(x(3));
d = inf;
for i = 1:numel(obstacles)
    dx = obstacles(i).x - sx;  dy = obstacles(i).y - sy;
    D  = hypot(dx, dy);
    bearing = atan2(dy, dx) - x(3);
    bearing = atan2(sin(bearing), cos(bearing));
    halfw = asin(min(obstacles(i).radius/max(D, 1e-6), 1));
    if abs(bearing) - halfw < U.half_angle
        d = min(d, D - obstacles(i).radius);
    end
end

if rand < U.p_dropout
    z = NaN;  return;
end
if rand < U.p_spurious
    z = U.min_range + rand*(U.max_range - U.min_range);  return;
end
if d < U.min_range || d > U.max_range
    z = NaN;  return;
end

% Time of flight: the echo travels at the REAL speed of sound,
% the firmware converts it with the ASSUMED speed of sound.
c_true = 331.3 + 0.606*U.temp_true;
c_fw   = 331.3 + 0.606*U.temp_fw;
tof = 2*d/c_true;
z = c_fw*tof/2 + U.noise_std*randn;
z = round(z/U.resolution)*U.resolution;
end
