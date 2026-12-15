function draw_lane_overlay(ax, img, M, G, C, lineY)
%% draw_lane_overlay.m - camera frame annotated with the output of lane_detect
% dots = points used (one colour per lane line) | red x = rejected outliers
% solid = fitted lines | dashed yellow = limits of the search region
cols = [0 0.9 0;  0 0.8 1;  1 0.2 1];
cla(ax);
image(repmat(img, [1 1 3]), 'Parent', ax);          % true grey, no colormap
hold(ax, 'on');
set(ax, 'YDir', 'reverse', 'XLim', [0.5 C.W+0.5], 'YLim', [0.5 C.H+0.5], ...
        'DataAspectRatio', [1 1 1]);
axis(ax, 'off');

% ---- search region ----
rows = find(G.ground(:,1) & G.ahead(:,1) >= C.roi_min & G.ahead(:,1) <= C.roi_max);
for r = [rows(1), rows(end)]
    plot(ax, [1 C.W], [r r], '--', 'Color', [1 0.85 0], 'LineWidth', 1);
end

if isempty(M)
    title(ax, 'Camera: no detection yet');  return;
end

% ---- detected points ----
for j = 1:numel(lineY)
    sel = M.inlier & M.id == j;
    if any(sel)
        plot(ax, M.u(sel), M.v(sel), '.', 'Color', cols(j,:), 'MarkerSize', 9);
    end
end
out = ~M.inlier;
if any(out), plot(ax, M.u(out), M.v(out), 'rx', 'MarkerSize', 6); end

% ---- fitted lines, projected from the ground back into the image ----
if M.valid
    xb = linspace(G.ahead(rows(end),1), G.ahead(rows(1),1), 80) + C.x;
    for j = find(~isnan(M.off))
        yb = M.slope*xb + M.off(j);
        [u, v] = ground_to_pixel(xb, yb, C);
        in = u >= 1 & u <= C.W & v >= 1 & v <= C.H;
        if ~any(in), continue; end
        ui = u(in);  vi = v(in);
        plot(ax, ui, vi, '-', 'Color', cols(j,:), 'LineWidth', 1.5);
        k = round(numel(ui)/2);
        text(ui(k)+3, vi(k), sprintf('Y=%.2f', lineY(j)), 'Parent', ax, ...
             'Color', cols(j,:), 'FontSize', 9, 'FontWeight', 'bold');
    end
    status = 'FIT OK';
    if isfield(M, 'accepted') && ~M.accepted, status = 'REJECTED BY EKF GATE'; end
    title(ax, sprintf('%s | Y=%.3f m, psi=%.1f deg, n=%d', ...
          status, M.Y, M.psi*180/pi, M.n));
else
    title(ax, sprintf('NO LANE FIT (%d candidate points)', numel(M.u)));
end
end

function [u, v] = ground_to_pixel(xb, yb, C)
% inverse of camera_geometry.m, using the NOMINAL calibration
dx = xb - C.x;
xc =  cos(C.yaw)*dx + sin(C.yaw)*yb;
yc = -sin(C.yaw)*dx + cos(C.yaw)*yb;
depth = xc*cos(C.pitch) + C.h*sin(C.pitch);
u = C.cx + C.fx*(-yc ./ depth);
v = C.cy + C.fy*((-xc*sin(C.pitch) + C.h*cos(C.pitch)) ./ depth);
end
