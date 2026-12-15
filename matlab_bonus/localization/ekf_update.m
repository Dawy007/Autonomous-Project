function [ekf, accepted] = ekf_update(ekf, z, H, R, isAngle, gate)
%% ekf_update.m - generic Kalman correction with innovation gating
% isAngle : logical vector, wraps those innovations to [-pi, pi]
% gate    : chi-square limit; inf disables the test
nu = z - H*ekf.x;
nu(isAngle) = atan2(sin(nu(isAngle)), cos(nu(isAngle)));
S = H*ekf.P*H' + R;
accepted = (nu' / S * nu) < gate;
if ~accepted, return; end
K = ekf.P*H' / S;
ekf.x = ekf.x + K*nu;
I = eye(numel(ekf.x));
ekf.P = (I - K*H)*ekf.P*(I - K*H)' + K*R*K';     % Joseph form
end
