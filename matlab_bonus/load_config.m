function [veh, trk, ctrl] = load_config(taskId)
%% load_config.m - vehicle, track and controller parameters
% Uses parameters/vehicle.mat (from define_vehicle.m, i.e. your URDF) when it
% exists. Otherwise it uses the same numbers measured from your URDF, so the
% simulation also runs without Robotics System Toolbox or the STL meshes.
root = fileparts(mfilename('fullpath'));
vfile = fullfile(root, 'parameters', 'vehicle.mat');
if exist(vfile, 'file')
    S = load(vfile, 'veh');  veh = S.veh;
else
    veh = struct('L',0.230, 'track_w',0.188, 'width',0.221, 'length',0.3345, ...
        'wheel_r',0.034, 'max_steer',deg2rad(35), 'max_v',1.0, 'v_nom',0.4, ...
        'steer_tau',0.05, 'rear_overhang',0.034, 'front_overhang',0.070, ...
        'sensor_x',0.301, 'sensor_z',0.046);
end

% ---- Track (same geometry as define_track.m) ----
if taskId == 1
    trk.lineY  = [0.00 0.40];          % painted line positions [m]
    trk.dashed = [false false];
    trk.right_center_y = 0.20;
    trk.lane_center_y  = 0.20;
    trk.obstacles = struct('name', {}, 'x', {}, 'lane', {}, 'radius', {});
else
    trk.lineY  = [0.00 0.40 0.80];
    trk.dashed = [false true false];
    trk.right_center_y = 0.20;  trk.left_center_y = 0.60;
    trk.obstacles = struct('name', {'obstacle_1','obstacle_2'}, ...
        'x', {4.0, 8.0}, 'lane', {'right','left'}, 'radius', {0.10, 0.10});
end
trk.lane_width = 0.40;
trk.length     = 10;
trk.lineWidth  = 0.02;

% ---- Controller ----
ctrl.Kp_v = 0.8;  ctrl.Ki_v = 0.5;  ctrl.Kd_v = 0.05;
ctrl.v_target = veh.v_nom;
ctrl.Ld0 = 0.25;  ctrl.k_v = 0.3;          % look-ahead Ld = Ld0 + k_v*v
ctrl.Ld_min = 0.20;  ctrl.Ld_max = 0.60;
ctrl.Lc = 1.0;               % length of a lane change along X [m]
ctrl.detect_dist = 1.0;      % lane-change trigger range [m]; see the PDF, section 8
ctrl.confirm_n   = 3;        % consecutive ultrasonic samples needed
ctrl.estop_dist  = 0.20;     % emergency stop range [m]
ctrl.stop_x      = 9.2;      % stop when the estimated rear axle reaches this X
end
