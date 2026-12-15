function dxdt = ackermann_model(~, x, u, veh)
%% ackermann_model.m — kinematic Ackermann steering model with actuator limits
%  x = [X; Y; psi; v]   global X, global Y, heading psi, forward speed v
%  u = [delta; a]       average front steering angle (rad), acceleration (m/s^2)
%
%  Ackermann condition: cot(delta_outer) - cot(delta_inner) = track_w / L
%  The state update uses the average front angle, consistent with the
%  Ackermann linkage geometry.

    psi   = x(3);
    v     = x(4);
    delta = max(min(u(1), veh.max_steer), -veh.max_steer);   % steering saturation
    a     = max(min(u(2), 1.0), -1.0);                       % accel/decel limit

    % --- Ackermann geometry: average angle -> inner/outer wheel angles ---
    if abs(delta) > 1e-6
        R           = veh.L / tan(delta);                    % turning radius (rear axle)
        delta_inner = atan(veh.L / (R - veh.track_w/2));     % tighter-radius wheel
        delta_outer = atan(veh.L / (R + veh.track_w/2));     % wider-radius wheel
    else
        delta_inner = 0;
        delta_outer = 0;
    end
    delta_eff = 0.5*(delta_inner + delta_outer);             % effective steering angle

    % --- Kinematic state update ---
    dxdt = [ v*cos(psi);
             v*sin(psi);
             v/veh.L * tan(delta_eff);
             a ];
end
