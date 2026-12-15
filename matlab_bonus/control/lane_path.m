function y = lane_path(x, P)
%% lane_path.m - reference Y(x): quintic blend from P.y0 to P.y1 starting at P.xs
s = min(max((x - P.xs)/P.Lc, 0), 1);
s = s.^3 .* (10 - 15*s + 6*s.^2);
y = P.y0 + (P.y1 - P.y0).*s;
end
