function ekf = ekf_init(Y0, gyro_bias0)
%% ekf_init.m - state x = [X; Y; psi; v; bg]  (bg = leftover gyro bias)
ekf.x = [0; Y0; 0; 0; gyro_bias0];
ekf.P = diag([0.01, 0.10, deg2rad(8), 0.01, deg2rad(0.5)].^2);
% Process noise (per second)
ekf.Qc = diag([1e-5, 1e-5, deg2rad(0.3)^2, 0.05^2, deg2rad(0.02)^2]);
% Measurement noise
ekf.R_enc = 0.02^2;                          % encoder speed [m/s]
ekf.R_cam = diag([0.010^2, deg2rad(1.0)^2]); % camera [Y; psi]
end
