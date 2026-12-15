function [gyro_z, acc_x, st] = mpu6050_model(w_true, a_true, st, I, dt)
%% mpu6050_model.m - simulated MPU6050 yaw rate [rad/s] and forward accel [m/s^2]
% st holds the slowly drifting bias. Call with st = [] the first time.
g = 9.81;
if isempty(st)
    st.bg = I.gyro_bias*(1 + 0.1*randn);     % deg/s
    st.ba = I.acc_bias*(1 + 0.1*randn);      % g
end
st.bg = st.bg + I.gyro_walk*sqrt(dt)*randn;

gz_dps = I.gyro_scale*w_true*180/pi + st.bg + I.gyro_noise*randn;
ax_g   = a_true/g + st.ba + I.acc_noise*randn;

% 16-bit quantisation and saturation, exactly like the raw registers
gz_raw = min(max(round(gz_dps*I.gyro_lsb), -32768), 32767);
ax_raw = min(max(round(ax_g*I.acc_lsb),    -32768), 32767);

gyro_z = gz_raw/I.gyro_lsb*pi/180;
acc_x  = ax_raw/I.acc_lsb*g;
end
