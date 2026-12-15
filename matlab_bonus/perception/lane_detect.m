function M = lane_detect(img, G, C, lineY, pose)
%% lane_detect.m - lane lines -> measurement of lateral position and heading
% img   : camera frame            G    : NOMINAL camera geometry (calibration)
% lineY : mapped line positions   pose : predicted [X;Y;psi] from the EKF
% M.valid, M.Y (rear axle), M.psi, M.n (points used), M.px/M.py (body points)
% For the overlay: M.u/M.v (pixel of every associated point), M.id (its line
% number), M.inlier (kept by the fit), M.slope and M.off (fit y = slope*x + off(j))
M = struct('valid', false, 'Y', 0, 'psi', 0, 'n', 0, 'px', [], 'py', [], ...
           'u', [], 'v', [], 'id', [], 'inlier', [], 'slope', 0, ...
           'off', nan(1, numel(lineY)));
pu = zeros(1, 600);  pv = pu;
px = zeros(1, 600);  py = px;  id = px;  n = 0;

for row = 1:C.H
    ahead = G.ahead(row, 1);
    if ~G.ground(row, 1) || ahead < C.roi_min || ahead > C.roi_max
        continue;
    end
    % 1) threshold relative to the row median (robust to exposure changes)
    line = img(row, :);
    med = median(line);                    % road brightness in this row
    on = line > med + C.thresh;
    % 2) runs of bright pixels
    d = diff([0, on, 0]);
    first = find(d == 1);  last = find(d == -1) - 1;
    for k = 1:numel(first)
        if first(k) == 1 || last(k) == C.W, continue; end      % cut by image edge
        cols = first(k):last(k);
        width = abs(G.yg(row, last(k)) - G.yg(row, first(k)));
        if width > 0.06, continue; end                          % too wide for a line
        w = line(cols) - med;
        uc = sum(cols.*w)/sum(w);                               % sub-pixel centre
        i0 = min(floor(uc), C.W - 1);  f = uc - i0;             % 3) back-project
        xb = G.xg(row, i0) + f*(G.xg(row, i0+1) - G.xg(row, i0));
        yb = G.yg(row, i0) + f*(G.yg(row, i0+1) - G.yg(row, i0));
        % 4) which mapped line is it? use the predicted pose
        Yw = pose(2) + sin(pose(3))*xb + cos(pose(3))*yb;
        [err, j] = min(abs(Yw - lineY));
        if err < C.gate && n < numel(px)
            n = n + 1;  px(n) = xb;  py(n) = yb;  id(n) = j;
            pu(n) = uc;  pv(n) = row;
        end
    end
end
M.u = pu(1:n);  M.v = pv(1:n);  M.id = id(1:n);
M.inlier = false(1, n);                 % stays false if no fit is produced
if n < 8, return; end
px = px(1:n);  py = py(1:n);  id = id(1:n);

% 5) fit parallel lines: y = m*x + c_j (one slope, one offset per line)
keep = true(1, n);
for pass = 1:2
    used = unique(id(keep));
    A = zeros(sum(keep), 1 + numel(used));
    A(:, 1) = px(keep)';
    idk = id(keep);
    for j = 1:numel(used), A(:, 1+j) = (idk == used(j))'; end
    if rank(A) < size(A, 2), return; end
    p = A \ py(keep)';
    res = inf(1, n);
    for j = 1:numel(used)
        sel = id == used(j);
        res(sel) = abs(py(sel) - (p(1)*px(sel) + p(1+j)));
    end
    keep = res < 0.03;
    if sum(keep) < 8, return; end
end
if max(px(keep)) - min(px(keep)) < 0.15, return; end

% 6) line y = m*x + c  <=>  psi = -atan(m),  Y = Yline - c*cos(psi)
psi = -atan(p(1));
Ysum = 0;  wsum = 0;
for j = 1:numel(used)
    w = sum(id(keep) == used(j));
    Ysum = Ysum + w*(lineY(used(j)) - p(1+j)*cos(psi));
    wsum = wsum + w;
end
M.valid = true;  M.psi = psi;  M.Y = Ysum/wsum;  M.n = sum(keep);
M.px = px(keep);  M.py = py(keep);
M.inlier = keep;  M.slope = p(1);
for j = 1:numel(used), M.off(used(j)) = p(1+j); end
end
