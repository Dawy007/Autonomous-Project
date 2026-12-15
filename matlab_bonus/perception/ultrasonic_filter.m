function [range, st] = ultrasonic_filter(z, st, U)
%% ultrasonic_filter.m - median filter that survives dropouts and false echoes
% "No echo" is stored as max_range so that a cleared path is noticed.
if isempty(st), st = U.max_range*ones(1, U.median_n); end
if isnan(z), z = U.max_range; end
st = [st(2:end), z];
range = median(st);
end
