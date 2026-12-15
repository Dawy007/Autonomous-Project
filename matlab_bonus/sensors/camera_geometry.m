function G = camera_geometry(C, pitch, yaw, h)
%% camera_geometry.m - ground point seen by every pixel (flat-ground model)
% G.xg, G.yg : position in the body frame (x from the REAR AXLE, y to the left)
% G.ground   : true where the pixel ray hits the ground within 6 m
[u, v] = meshgrid(1:C.W, 1:C.H);
a = (u - C.cx)/C.fx;               % right
b = (v - C.cy)/C.fy;               % down
dx = cos(pitch) - b*sin(pitch);    % forward component of the ray
dy = -a;                           % left
dz = -sin(pitch) - b*cos(pitch);   % up
t = h ./ max(-dz, 1e-9);
xc = t.*dx;  yc = t.*dy;
G.ground = (dz < 0) & (xc > 0) & (xc < 6);
G.xg = C.x + cos(yaw)*xc - sin(yaw)*yc;
G.yg = sin(yaw)*xc + cos(yaw)*yc;
G.ahead = xc;
end
