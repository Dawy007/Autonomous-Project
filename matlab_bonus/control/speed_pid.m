function [a, st] = speed_pid(v_ref, v_est, st, ctrl, dt)
%% speed_pid.m - PID on estimated speed with anti-windup; output = accel command
if isempty(st), st = struct('i', 0, 'e', v_ref - v_est, 'd', 0); end
e = v_ref - v_est;
st.d = 0.9*st.d + 0.1*(e - st.e)/dt;          % filtered derivative
a_raw = ctrl.Kp_v*e + ctrl.Ki_v*st.i + ctrl.Kd_v*st.d;
a = min(max(a_raw, -1), 1);
if a == a_raw, st.i = st.i + e*dt; end
st.e = e;
end
