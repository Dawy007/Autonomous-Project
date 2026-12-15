function img = camera_model(x, trk, G, C)
%% camera_model.m - synthetic grayscale frame (0..1) from the TRUE camera pose
% Every ground pixel is moved into the world and checked against the painted
% lines. Obstacles are drawn as dark footprints (their height is ignored).
c = cos(x(3));  s = sin(x(3));
Xw = x(1) + c*G.xg - s*G.yg;
Yw = x(2) + s*G.xg + c*G.yg;

img = 0.75*ones(C.H, C.W);                 % sky / wall
road = 0.30*ones(C.H, C.W);
for k = 1:numel(trk.lineY)
    on = abs(Yw - trk.lineY(k)) <= trk.lineWidth/2;
    if trk.dashed(k)
        on = on & mod(Xw, 0.6) < 0.3;
    end
    road(on) = 0.90;
end
for i = 1:numel(trk.obstacles)
    o = trk.obstacles(i);
    road((Xw - o.x).^2 + (Yw - o.y).^2 < o.radius^2) = 0.10;
end
img(G.ground) = road(G.ground);
gain = 1 + 0.05*randn;                     % exposure flicker
img = min(max(img*gain + C.noise*randn(C.H, C.W), 0), 1);
end
