function S = sensor_config(veh)
%% sensor_config.m - every sensor number in one place.
% Replace these with values from your datasheets and your own calibration.

S.dt = 0.01;                       % base step: IMU, encoders, EKF (100 Hz)

% ---------------- HC-SR04 ultrasonic ----------------
S.us.period     = 0.05;            % one ping every 50 ms
S.us.x          = veh.sensor_x;    % ahead of the rear axle [m]
S.us.half_angle = deg2rad(15);     % beam half angle
S.us.min_range  = 0.02;
S.us.max_range  = 4.0;
S.us.noise_std  = 0.004;           % [m]
S.us.resolution = 0.003;           % [m]
S.us.p_dropout  = 0.02;            % no echo
S.us.p_spurious = 0.01;            % random false echo
S.us.temp_true  = 28;              % real air temperature [degC]
S.us.temp_fw    = 25;              % temperature assumed by the firmware
S.us.median_n   = 5;

% ---------------- MPU6050 (gyro +-250 dps, accel +-2 g, DLPF 44 Hz) ----------------
S.imu.gyro_lsb    = 131;           % LSB per deg/s
S.imu.acc_lsb     = 16384;         % LSB per g
S.imu.gyro_noise  = 0.05;          % rms [deg/s]
S.imu.acc_noise   = 0.004;         % rms [g]
S.imu.gyro_bias   = 1.8;           % turn-on bias [deg/s]
S.imu.acc_bias    = 0.030;         % turn-on bias [g]
S.imu.gyro_walk   = 0.01;          % bias random walk [deg/s per sqrt(s)]
S.imu.gyro_scale  = 1.01;          % scale-factor error
S.imu.calib_time  = 2.0;           % car stands still this long at start [s]

% ---------------- Rear-wheel quadrature encoders ----------------
S.enc.cpr        = 360;            % counts per WHEEL revolution (after x4 and gearbox)
S.enc.r_nominal  = veh.wheel_r;    % radius used by the software
S.enc.r_err_L    = 1.010;          % true/nominal radius, left
S.enc.r_err_R    = 1.006;          % true/nominal radius, right
S.enc.slip_std   = 0.01;           % random slip (fraction of speed)
S.enc.track      = veh.track_w;

% ---------------- Camera ----------------
S.cam.period = 0.05;               % 20 frames per second processed
S.cam.W = 160;  S.cam.H = 120;     % processing resolution
S.cam.hfov = deg2rad(62);
S.cam.fx = (S.cam.W/2)/tan(S.cam.hfov/2);
S.cam.fy = S.cam.fx;
S.cam.cx = (S.cam.W+1)/2;  S.cam.cy = (S.cam.H+1)/2;
% Pose from your URDF with the tilt joint set to 25 deg down
S.cam.x     = 0.336;               % ahead of the rear axle [m]
S.cam.h     = 0.169;               % height above the ground [m]
S.cam.pitch = deg2rad(25);         % downward
S.cam.yaw   = 0;
% Mounting errors: the true camera differs from what the software assumes
S.cam.err_pitch = deg2rad(0.4);
S.cam.err_yaw   = deg2rad(0.3);
S.cam.err_h     = 0.002;
S.cam.noise     = 0.04;            % pixel noise, image range 0..1
% Detector settings
S.cam.roi_min = 0.05;              % use ground from here ... [m ahead of camera]
S.cam.roi_max = 0.90;              % ... to here
S.cam.thresh  = 0.22;              % brightness above the row median
S.cam.gate    = 0.12;              % line association gate [m]
end
