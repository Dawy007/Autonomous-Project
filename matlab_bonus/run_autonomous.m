function R = run_autonomous(taskId, opts)
%% run_autonomous.m - sensor-driven autonomous car simulation
%   run_autonomous(1)   Task 1: lane keeping
%   run_autonomous(2)   Task 2: obstacle avoidance and lane switching
% Options (struct): animate (true), plots (true), seed (1), useCamera (true)
%
% The controller NEVER reads the true state. Truth is used only to (a) feed the
% sensor models and (b) score the result.
if nargin < 1, taskId = 2; end
if nargin < 2, opts = struct(); end
opts = defaults(opts);

root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'models'), fullfile(root,'sensors'), ...
        fullfile(root,'perception'), fullfile(root,'localization'), ...
        fullfile(root,'control'), fullfile(root,'sim'));
set_seed(opts.seed);

[veh, trk, ctrl] = load_config(taskId);
S  = sensor_config(veh);
dt = S.dt;
for i = 1:numel(trk.obstacles)            % world positions (SIMULATOR ONLY)
    if strcmp(trk.obstacles(i).lane, 'right')
        trk.obstacles(i).y = trk.right_center_y;
    else
        trk.obstacles(i).y = trk.left_center_y;
    end
end
Gtrue = camera_geometry(S.cam, S.cam.pitch + S.cam.err_pitch, ...
                        S.cam.yaw + S.cam.err_yaw, S.cam.h + S.cam.err_h);
Gnom  = camera_geometry(S.cam, S.cam.pitch, S.cam.yaw, S.cam.h);

% ---- True initial state: deliberately off-centre, controller does not know ----
x = [0; trk.right_center_y + 0.05; deg2rad(3); 0];
delta_act = 0;

% ---- Stationary IMU calibration ----
imu = [];  n = round(S.imu.calib_time/dt);  g = zeros(n,1);  a = g;
for k = 1:n
    [g(k), a(k), imu] = mpu6050_model(0, 0, imu, S.imu, dt);
end
gyro_off = mean(g);  acc_off = mean(a);

ekf = ekf_init(trk.right_center_y, 0);
enc = [];  usf = [];  pid = [];
B   = behavior_fsm([], inf, 0, 0, trk, ctrl, taskId);
range = S.us.max_range;  usRaw = NaN;  delta_cmd = 0;  a_cmd = 0;
odo = [0; ekf.x(2); 0];                   % encoder-only dead reckoning
god = [0; ekf.x(2); 0];                   % encoder + gyro odometry
img = [];  cam = [];

nMax = round(40/dt);
nUS  = round(S.us.period/dt);  nCam = round(S.cam.period/dt);
F = {'t','X','Y','psi','v','Xe','Ye','psie','ve','bg','sigY','Xodo','Yodo', ...
     'Xgod','Ygod','range','usRaw','camY','camPsi','camOK','delta','state','yref'};
for i = 1:numel(F), R.(F{i}) = nan(nMax,1); end
R.minClear = inf;
if opts.animate, V = live_view([], veh, trk, root); end

for k = 1:nMax
    t = (k-1)*dt;

    % ================= 1. PLANT (the real world) =================
    delta_act = delta_act + (delta_cmd - delta_act)*(1 - exp(-dt/veh.steer_tau));
    u = [delta_act; a_cmd];
    k1 = ackermann_model(0, x,           u, veh);
    k2 = ackermann_model(0, x + dt/2*k1, u, veh);
    k3 = ackermann_model(0, x + dt/2*k2, u, veh);
    k4 = ackermann_model(0, x + dt*k3,   u, veh);
    x_new = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    if x_new(4) < 0, x_new(4) = 0; end            % brakes do not reverse
    a_true = (x_new(4) - x(4))/dt;
    w_true = atan2(sin(x_new(3)-x(3)), cos(x_new(3)-x(3)))/dt;
    x = x_new;

    % ================= 2. SENSORS =================
    [gz, ax, imu]   = mpu6050_model(w_true, a_true, imu, S.imu, dt);
    [dL, dR, enc]   = encoder_model(x(4), w_true, enc, S.enc, dt);
    gz = gz - gyro_off;  ax = ax - acc_off;

    m = 2*pi*S.enc.r_nominal/S.enc.cpr;            % metres per count
    ds = (dL + dR)*m/2;  v_enc = ds/dt;
    dpsi_enc = (dR - dL)*m/S.enc.track;
    odo = odo + [ds*cos(odo(3)); ds*sin(odo(3)); dpsi_enc];
    god = god + [ds*cos(god(3)); ds*sin(god(3)); gz*dt];

    % ================= 3. LOCALIZATION (EKF) =================
    ekf = ekf_predict(ekf, gz, ax, dt);
    ekf = ekf_update(ekf, v_enc, [0 0 0 1 0], ekf.R_enc, false, inf);

    camRow = [NaN NaN 0];
    if mod(k-1, nCam) == 0 && opts.useCamera
        img = camera_model(x, trk, Gtrue, S.cam);
        cam = lane_detect(img, Gnom, S.cam, trk.lineY, ekf.x(1:3));
        if cam.valid
            H = [0 1 0 0 0; 0 0 1 0 0];
            [ekf, ok] = ekf_update(ekf, [cam.Y; cam.psi], H, ekf.R_cam, ...
                                   [false; true], 13.8);
            cam.accepted = ok;
            camRow = [cam.Y, cam.psi, ok];
        end
    end

    % ================= 4. OBSTACLE SENSING =================
    newPing = mod(k-1, nUS) == 0;
    if newPing
        usRaw = ultrasonic_model(x, trk.obstacles, S.us);
        [range, usf] = ultrasonic_filter(usRaw, usf, S.us);
        % ============= 5. BEHAVIOUR (once per new ping) =============
        B = behavior_fsm(B, range, ekf.x(1), ekf.x(2), trk, ctrl, taskId);
    end

    % ================= 6. CONTROL (50 Hz) =================
    if mod(k-1, 2) == 0
        delta_cmd = pure_pursuit(ekf.x(1), ekf.x(2), ekf.x(3), ekf.x(4), ...
                                 B.path, veh, ctrl);
        vref = ctrl.v_target;  if B.state == 5, vref = 0; end
        [a_cmd, pid] = speed_pid(vref, ekf.x(4), pid, ctrl, 2*dt);
    end

    % ================= 7. LOG and SCORE =================
    vals = [t, x', ekf.x', sqrt(ekf.P(2,2)), odo(1), odo(2), god(1), god(2), ...
            range, NaN, camRow, delta_act, B.state, lane_path(ekf.x(1), B.path)];
    if newPing, vals(17) = usRaw; end
    for i = 1:numel(F), R.(F{i})(k) = vals(i); end
    R.minClear = min(R.minClear, clearance(x, veh, trk.obstacles));

    if opts.animate && mod(k-1, 10) == 0
        live_view(V, veh, trk, root, x, delta_act, ekf, img, range, B.state, 10*dt, ...
                  cam, Gnom, S.cam);
    end
    if opts.saveFrame > 0 && x(1) >= opts.saveFrame && ~isfield(R,'frame') && ~isempty(img)
        R.frame = img;  R.framePts = [cam.px; cam.py];  R.frameG = Gnom;
    end
    if B.state == 5 && x(4) < 0.01, break; end
end
for i = 1:numel(F), R.(F{i}) = R.(F{i})(1:k); end

% ---- Summary ----
mv = R.t > 1;
R.rmsY   = sqrt(mean((R.Ye(mv)  - R.Y(mv)).^2));
R.rmsPsi = sqrt(mean((R.psie(mv)- R.psi(mv)).^2))*180/pi;
R.rmsV   = sqrt(mean((R.ve(mv)  - R.v(mv)).^2));
R.errX   = R.Xe(end) - R.X(end);
R.finalX = R.X(end);
R.outside = max(max(abs(R.Y - 0.20) + veh.width/2 - 0.20, 0));   % Task 1
R.trk = trk;  R.veh = veh;  R.task = taskId;

fprintf('\nTask %d finished in %.1f s at X = %.2f m\n', taskId, R.t(end), R.finalX);
fprintf('  EKF RMS error : Y %.1f mm | heading %.2f deg | speed %.3f m/s\n', ...
        1000*R.rmsY, R.rmsPsi, R.rmsV);
fprintf('  Final X drift : %.0f mm (no absolute X sensor)\n', 1000*R.errX);
if taskId == 2
    fprintf('  Min clearance to obstacles : %.0f mm\n', 1000*R.minClear);
else
    fprintf('  Max excursion outside lane : %.0f mm\n', 1000*R.outside);
end
outDir = fullfile(root, 'logs');
if ~exist(outDir, 'dir'), mkdir(outDir); end
write_log(fullfile(outDir, sprintf('task%d_log.csv', taskId)), R, F);
if opts.plots, plot_results(R); end
end

% ------------------------------------------------------------------
function o = defaults(o)
d = struct('animate', true, 'plots', true, 'seed', 1, 'useCamera', true, 'saveFrame', 0);
f = fieldnames(d);
for i = 1:numel(f)
    if ~isfield(o, f{i}), o.(f{i}) = d.(f{i}); end
end
end

function set_seed(s)
if exist('rng') > 0 %#ok<EXIST>
    rng(s);
else                      % Octave
    rand('state', s);  randn('state', s);
end
end

function c = clearance(x, veh, obs)
% distance from each obstacle circle to the car's rectangular footprint
c = inf;
x1 = -veh.rear_overhang;  x2 = veh.L + veh.front_overhang;  hw = veh.width/2;
for i = 1:numel(obs)
    dx = obs(i).x - x(1);  dy = obs(i).y - x(2);
    bx =  cos(x(3))*dx + sin(x(3))*dy;
    by = -sin(x(3))*dx + cos(x(3))*dy;
    ex = max([x1 - bx, 0, bx - x2]);
    ey = max([-hw - by, 0, by - hw]);
    c = min(c, hypot(ex, ey) - obs(i).radius);
end
end

function write_log(file, R, F)
fid = fopen(file, 'w');
fprintf(fid, '%s,', F{1:end-1});  fprintf(fid, '%s\n', F{end});
M = zeros(numel(R.t), numel(F));
for i = 1:numel(F), M(:,i) = R.(F{i}); end
fmt = [repmat('%.6f,', 1, numel(F)-1), '%.6f\n'];
fprintf(fid, fmt, M.');
fclose(fid);
end
