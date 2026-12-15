function cad = cad_config()
%% cad_config.m — RC car URDF configuration (used by every CAD script)
%
% FOLDER LAYOUT (relative to the project root)
%   cad/RC_car_steerable.urdf
%   cad/meshes/base_link.stl, front_left_wheel_link.stl, front_right_wheel_link.stl,
%               rear_left_wheel_link.stl, rear_right_wheel_link.stl,
%               ultrasonic_yoke_link.stl, webcam_slider_link.stl, webcam_tilt_link.stl
%
% Your original RC_car.urdf has NO steering joints (the front wheels are fixed
% to base_link and only spin). RC_car_steerable.urdf is the same car with two
% added revolute steering joints (+-35 deg, vertical axis) in front of the
% front wheels, so the model can steer in the animation and in Simscape.

cad.urdfFile = 'cad/RC_car_steerable.urdf';
% After running decimate_meshes.m (recommended, the STLs are very detailed) use:
% cad.urdfFile = 'cad/RC_car_steerable_fast.urdf';

% The URDF references "meshes/xxx.stl", so MeshPath is the folder CONTAINING "meshes"
cad.meshPath = {'cad'};

% ---------------- Links ----------------
cad.links.baseLink        = 'base_link';
cad.links.rearLeftWheel   = 'rear_left_wheel_link';
cad.links.rearRightWheel  = 'rear_right_wheel_link';
cad.links.frontLeftWheel  = 'front_left_wheel_link';
cad.links.frontRightWheel = 'front_right_wheel_link';
cad.links.steerLink       = 'front_left_steer_link';      % moved by the steering joint
cad.links.ultrasonicFrame = 'ultrasonic_sensor_frame';    % range sensor position
cad.links.cameraFrame     = 'camera_link';                % webcam position

% ---------------- Joints ----------------
cad.joints.steerLeft  = 'front_left_steer_joint';
cad.joints.steerRight = 'front_right_steer_joint';
cad.joints.wheels     = {'rear_left_wheel_joint',  'rear_right_wheel_joint', ...
                         'front_left_wheel_joint', 'front_right_wheel_joint'};

% Flip to -1 if a joint turns the wrong way in the animation.
% (Wheel joints use axis +y and steering joints axis +z, so +1 is correct.)
cad.steerSign = 1;
cad.wheelSign = 1;

% ---------------- Measured from the STL files (meters, base_link frame) ----------------
cad.wheel_r    = 0.034;     % wheel STL: 68 mm diameter
cad.wheelWidth = 0.0325;    % wheel STL: 32.5 mm wide
% Footprint that matters for ground obstacles (wheels + ultrasonic yoke).
% The webcam sticks out further forward (x = 0.21) but sits above 15 cm, so it
% cannot hit the 15 cm obstacles.
cad.extents.xmin = -0.1490;   % back of the rear wheels
cad.extents.xmax =  0.1855;   % front of the ultrasonic yoke
cad.extents.ymax =  0.1106;   % outer face of the wheels (width = 0.221 m)
cad.extents.zmin = -0.0085;   % ground (wheel bottom) in the base_link frame
cad.extents.zmax =  0.2154;   % top of the webcam

% ---------------- Chassis mesh (optional, for the scenario mesh) ----------------
cad.chassisSTL = 'cad/meshes/base_link.stl';
cad.meshScale  = 1;           % your URDF uses scale="1 1 1" and the STLs are in meters
cad.visualXYZ  = [0 0 0];
end
