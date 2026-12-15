function V = live_view(V, veh, trk, root, x, delta, ekf, img, range, state, dt, cam, G, C)
%% live_view.m - animation: 3D URDF view (or 2D top view) + camera + status
% Call with V = [] once to create the figure.
names = {'LANE KEEP','RIGHT LANE','CHANGING LEFT','LEFT LANE','CHANGING RIGHT','STOP'};
if isempty(V)
    V.fig = figure('Name','Autonomous car','Color','w','Position',[60 60 1200 700]);
    V.axW = axes('Position', [0.05 0.08 0.50 0.86]);
    V.axC = axes('Position', [0.57 0.36 0.41 0.58]);
    V.axM = axes('Position', [0.60 0.04 0.36 0.26]);
    V.cad = [];
    try                                   % needs Robotics System Toolbox + STLs
        cad = cad_config();
        cad.urdfFile = fullfile(root, cad.urdfFile);
        cad.meshPath = {fullfile(root, 'cad')};
        V.cad = CadVehicleView(cad, veh, trk, trk.obstacles, V.axW);
    catch err
        fprintf('3D CAD view unavailable (%s). Using 2D view.\n', err.message);
        cla(V.axW); hold(V.axW,'on'); axis(V.axW,'equal');
        for i = 1:numel(trk.lineY)
            st = '-'; if trk.dashed(i), st = '--'; end
            plot(V.axW, [0 trk.length], trk.lineY(i)*[1 1], ['k' st], 'LineWidth', 1.5);
        end
        a = linspace(0, 2*pi, 40);
        for i = 1:numel(trk.obstacles)
            o = trk.obstacles(i);
            patch(V.axW, o.x + o.radius*cos(a), o.y + o.radius*sin(a), [0.85 0.3 0.3]);
        end
        V.hCar  = patch(V.axW, 0, 0, [0.3 0.55 0.85]);
        V.hEst  = plot(V.axW, 0, 0, 'm+', 'MarkerSize', 10);
        V.hBeam = patch(V.axW, 0, 0, [1 0.8 0.2], 'FaceAlpha', 0.25, 'EdgeColor','none');
        ylim(V.axW, [-0.6 1.4]);
    end
    return;
end
X = x(1); Y = x(2); psi = x(3);
if ~isempty(V.cad)
    V.cad.update(X, Y, psi, delta, x(4), dt);
else
    bx = [-veh.rear_overhang, veh.L+veh.front_overhang, veh.L+veh.front_overhang, -veh.rear_overhang];
    by = veh.width/2*[-1 -1 1 1];
    set(V.hCar, 'XData', X + cos(psi)*bx - sin(psi)*by, 'YData', Y + sin(psi)*bx + cos(psi)*by);
    set(V.hEst, 'XData', ekf.x(1), 'YData', ekf.x(2));
    sx = X + veh.sensor_x*cos(psi);  sy = Y + veh.sensor_x*sin(psi);
    a = psi + linspace(-deg2rad(15), deg2rad(15), 9);
    r = min(range, 1.5);
    set(V.hBeam, 'XData', [sx, sx + r*cos(a)], 'YData', [sy, sy + r*sin(a)]);
    xlim(V.axW, X + [-0.8 2.2]);
end
if ~isempty(img)
    draw_lane_overlay(V.axC, img, cam, G, C, trk.lineY);
end
cla(V.axM); axis(V.axM, 'off');
text(0, 0.8, ['State: ' names{state+1}], 'Parent', V.axM, 'Color', 'r');
text(0, 0.6, sprintf('Range: %.2f m', range), 'Parent', V.axM, 'Color', 'r');
text(0, 0.4, sprintf('Speed est: %.2f m/s', ekf.x(4)), 'Parent', V.axM, 'Color', 'r');
text(0, 0.2, sprintf('Y est %.3f | true %.3f', ekf.x(2), Y), 'Parent', V.axM, 'Color', 'r');
drawnow;
end
