function [veh, vehMesh] = urdf_to_vehicle(cad, veh)
%% urdf_to_vehicle.m — fill the veh struct from your URDF (RC car)
%  Requires Robotics System Toolbox (importrobot). All names come from cad_config.m.
%
%  Sets:  L, track_w, wheel_r, max_steer, length, width, height,
%         rear_overhang, front_overhang   (distances measured from the axles)
%         sensor_x, sensor_z   ultrasonic sensor position from the rear-axle center / ground
%         cam_x, cam_z         webcam position (same reference)
%  vehMesh (optional 2nd output): decimated chassis mesh, origin at the rear axle.

    robot = importrobot(cad.urdfFile, 'DataFormat', 'column', 'MeshPath', cad.meshPath);
    q0    = homeConfiguration(robot);
    pos   = @(b) tform2trvec(getTransform(robot, q0, b));
    L     = cad.links;

    rl = pos(L.rearLeftWheel);   rr = pos(L.rearRightWheel);
    fl = pos(L.frontLeftWheel);  fr = pos(L.frontRightWheel);
    rearC  = (rl + rr)/2;
    frontC = (fl + fr)/2;

    % ---------- Ackermann geometry ----------
    veh.L       = norm(frontC(1:2) - rearC(1:2));       % wheelbase
    veh.track_w = norm(fl(1:2) - fr(1:2));              % front track width
    veh.wheel_r = cad.wheel_r;
    jt = getBody(robot, L.steerLink).Joint;
    if ~strcmp(jt.Type, 'fixed')
        veh.max_steer = min(abs(jt.PositionLimits));     % steering joint limit [rad]
    end

    % ---------- Footprint from the measured extents ----------
    e = cad.extents;
    veh.rear_overhang  = rearC(1)  - e.xmin;            % rear axle -> back of the car
    veh.front_overhang = e.xmax - frontC(1);            % front axle -> front of the car
    veh.length = e.xmax - e.xmin;
    veh.width  = 2*e.ymax;
    veh.height = e.zmax - e.zmin;

    % ---------- Sensor positions (x from the rear-axle center, z above the ground) ----------
    groundZ = rearC(3) - veh.wheel_r;
    us  = pos(L.ultrasonicFrame);   cam = pos(L.cameraFrame);
    veh.sensor_x = us(1)  - rearC(1);   veh.sensor_z = us(3)  - groundZ;
    veh.cam_x    = cam(1) - rearC(1);   veh.cam_z    = cam(3) - groundZ;

    % ---------- Optional chassis mesh, re-origined at the rear-axle center ----------
    vehMesh = [];
    if nargout > 1 && isfile(cad.chassisSTL)
        TR = stlread(cad.chassisSTL);
        [f, v] = reducepatch(TR.ConnectivityList, TR.Points*cad.meshScale, 8000);
        V = v + cad.visualXYZ;
        V(:,1:2) = V(:,1:2) - rearC(1:2);
        V(:,3)   = V(:,3) - groundZ;
        vehMesh  = extendedObjectMesh(V, f);
    end

    fprintf(['URDF -> L = %.3f m | track = %.3f m | wheel r = %.3f m | max steer = %.1f deg\n' ...
             '        size = %.3f x %.3f x %.3f m | ultrasonic %.3f m ahead of rear axle\n'], ...
             veh.L, veh.track_w, veh.wheel_r, rad2deg(veh.max_steer), ...
             veh.length, veh.width, veh.height, veh.sensor_x);
    if veh.width > 0.30
        warning('Car width %.2f m exceeds the 0.30 m project limit.', veh.width);
    end
end
