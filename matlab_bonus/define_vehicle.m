%% define_vehicle.m — vehicle parameters from the RC car URDF + actuator specs
% Run this FIRST. Geometry (wheelbase, track, wheel radius, size, steering limit,
% sensor positions) is read from the URDF through cad_config.m.

% ---- Defaults (overwritten by the URDF below) ----
veh.L         = 0.23;            % wheelbase [m]
veh.track_w   = 0.188;           % front track width [m]
veh.width     = 0.221;           % car width [m]   (project max: 0.30 m)
veh.length    = 0.334;           % car length [m]
veh.wheel_r   = 0.034;           % wheel radius [m]
veh.max_steer = deg2rad(35);     % max AVERAGE front steering angle [rad]
veh.max_v     = 1.0;             % max speed [m/s]
veh.v_nom     = 0.4;             % nominal cruise speed for tasks [m/s]

% Steering servo dynamics (first-order lag, measured/assumed)
veh.steer_tau = 0.05;            % servo time constant [s]

% ---- Read the real geometry from the URDF ----
addpath('models');
cad = cad_config();
[veh, vehMesh] = urdf_to_vehicle(cad, veh);

if ~exist('parameters','dir'), mkdir('parameters'); end
save('parameters/vehicle.mat','veh','vehMesh');
disp('Vehicle parameters saved.');
