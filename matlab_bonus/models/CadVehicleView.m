classdef CadVehicleView < handle
%% CadVehicleView — Option 1: your URDF CAD model driven by the simulation
%  The URDF is wrapped in a planar base (x, y, yaw joints) so the whole car
%  can be placed at the simulated pose. Every timestep:
%    chassis  <- X, Y, psi
%    steering <- Ackermann inner/outer angles computed from delta
%    wheels   <- spin angle integrated from v / wheel radius
%  Requires Robotics System Toolbox.

    properties
        tree        % rigidBodyTree: planar base + your URDF
        ax
        q           % configuration vector
        ix; iy; iyaw; isl; isr; iw
        wheelAngle = 0
        veh; cad
        view = "chase"   % "chase" or "top"
    end

    methods
        function obj = CadVehicleView(cad, veh, trk, obstacles, ax)
            obj.cad = cad;  obj.veh = veh;  obj.ax = ax;

            robot = importrobot(cad.urdfFile, 'DataFormat', 'column', ...
                                'MeshPath', cad.meshPath);
            q0  = homeConfiguration(robot);
            pos = @(b) tform2trvec(getTransform(robot, q0, b));
            rearC = (pos(cad.links.rearLeftWheel) + pos(cad.links.rearRightWheel))/2;

            % ---------- planar base: world -> x -> y -> yaw ----------
            T = rigidBodyTree('DataFormat', 'column');
            T.BaseName = 'sim_world';
            obj.addJoint(T, 'sim_x',   'prismatic', [1 0 0], 'sim_world');
            obj.addJoint(T, 'sim_y',   'prismatic', [0 1 0], 'sim_x');
            obj.addJoint(T, 'sim_yaw', 'revolute',  [0 0 1], 'sim_y');

            % ---------- copy the URDF in, rear-axle center at the yaw origin ----------
            base = copy(robot.Base);
            jb   = rigidBodyJoint([base.Name '_mount'], 'fixed');
            setFixedTransform(jb, trvec2tform([-rearC(1), -rearC(2), veh.wheel_r - rearC(3)]));
            base.Joint = jb;
            addBody(T, base, 'sim_yaw');
            for i = 1:robot.NumBodies
                b = copy(robot.Bodies{i});
                addBody(T, b, robot.Bodies{i}.Parent.Name);
            end
            obj.tree = T;

            % ---------- configuration indices ----------
            jn = {};
            for i = 1:T.NumBodies
                if ~strcmp(T.Bodies{i}.Joint.Type, 'fixed')
                    jn{end+1} = T.Bodies{i}.Joint.Name; %#ok<AGROW>
                end
            end
            idx = @(n) find(strcmp(jn, n));
            obj.ix = idx('sim_x_joint');  obj.iy = idx('sim_y_joint');  obj.iyaw = idx('sim_yaw_joint');
            obj.isl = idx(cad.joints.steerLeft);
            obj.isr = idx(cad.joints.steerRight);
            obj.iw  = cell2mat(cellfun(idx, cad.joints.wheels, 'UniformOutput', false));
            obj.q   = homeConfiguration(T);

            % ---------- draw robot, then the track around it ----------
            show(T, obj.q, 'Parent', ax, 'Frames', 'off', 'PreservePlot', false, 'FastUpdate', true);
            hold(ax, 'on');
            obj.drawTrack(trk, obstacles);
            axis(ax, 'equal');
            xlim(ax, [-0.5, trk.length + 0.5]);
            ylim(ax, [-0.3, 1.1]);  zlim(ax, [0, 0.6]);
            camproj(ax, 'perspective');  camva(ax, 35);
            lighting(ax, 'gouraud');  camlight(ax, 'headlight');
            ax.Color = [0.75 0.85 0.95];
        end

        function update(obj, X, Y, psi, delta, v, dt)
            veh = obj.veh;  c = obj.cad;
            obj.wheelAngle = obj.wheelAngle + v/veh.wheel_r*dt;

            % Ackermann split of the average angle (same geometry as ackermann_model)
            if abs(delta) > 1e-6
                R  = veh.L/tan(delta);
                dl = atan(veh.L/(R - veh.track_w/2));     % left wheel
                dr = atan(veh.L/(R + veh.track_w/2));     % right wheel
            else
                dl = 0; dr = 0;
            end

            q = obj.q;
            q(obj.ix) = X;  q(obj.iy) = Y;  q(obj.iyaw) = psi;
            if ~isempty(obj.isl), q(obj.isl) = c.steerSign*dl; end
            if ~isempty(obj.isr), q(obj.isr) = c.steerSign*dr; end
            q(obj.iw) = c.wheelSign*obj.wheelAngle;
            obj.q = q;

            show(obj.tree, q, 'Parent', obj.ax, 'Frames', 'off', ...
                 'PreservePlot', false, 'FastUpdate', true);

            if obj.view == "chase"
                campos(obj.ax,    [X - 0.9*cos(psi), Y - 0.9*sin(psi), 0.40]);
                camtarget(obj.ax, [X + 0.6*cos(psi), Y + 0.6*sin(psi), 0.05]);
            else
                campos(obj.ax,    [X, Y, 3]);  camtarget(obj.ax, [X, Y, 0]);
                camup(obj.ax, [1 0 0]);
            end
        end
    end

    methods (Access = private)
        function addJoint(~, T, name, type, axisVec, parent)
            b = rigidBody(name);
            j = rigidBodyJoint([name '_joint'], type);
            j.JointAxis = axisVec;
            if strcmp(type, 'prismatic'), j.PositionLimits = [-100 100];
            else,                         j.PositionLimits = [-20*pi 20*pi]; end
            b.Joint = j;
            addBody(T, b, parent);
        end

        function drawTrack(obj, trk, obstacles)
            ax = obj.ax;
            if isfield(trk, 'left_center_y')
                yEdges = [0 0.40 0.80];  dashed = [false true false];
            else
                yEdges = trk.lane_center_y + [-1 1]*trk.lane_width/2;  dashed = [false false];
            end
            y0 = min(yEdges) - 0.15;  y1 = max(yEdges) + 0.15;
            patch(ax, [0 trk.length trk.length 0], [y0 y0 y1 y1], [0 0 0 0], ...
                  [0.55 0.55 0.55], 'EdgeColor', 'none');
            w = 0.01;
            for i = 1:numel(yEdges)
                if dashed(i), xs = 0:0.6:trk.length; segL = 0.3;
                else,         xs = 0;                segL = trk.length; end
                for xk = xs
                    patch(ax, xk + [0 segL segL 0], yEdges(i) + [-w -w w w], 0.001*[1 1 1 1], ...
                          'w', 'EdgeColor', 'none');
                end
            end
            [cx, cy, cz] = cylinder(1, 30);
            for i = 1:numel(obstacles)
                r = obstacles(i).radius;
                surf(ax, obstacles(i).x + r*cx, obstacles(i).y + r*cy, 0.15*cz, ...
                     'FaceColor', [0.85 0.3 0.3], 'EdgeColor', 'none');
            end
        end
    end
end
