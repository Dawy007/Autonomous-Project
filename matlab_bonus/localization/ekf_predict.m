function ekf = ekf_predict(ekf, gyro_z, acc_x, dt)
%% ekf_predict.m - propagate the state with the IMU as input
x = ekf.x;
psi = x(3);  v = x(4);
w = gyro_z - x(5);                     % bias-corrected yaw rate
ekf.x = [x(1) + v*cos(psi)*dt;
         x(2) + v*sin(psi)*dt;
         psi + w*dt;
         v + acc_x*dt;
         x(5)];
F = eye(5);                            % Jacobian d f / d x
F(1,3) = -v*sin(psi)*dt;   F(1,4) = cos(psi)*dt;
F(2,3) =  v*cos(psi)*dt;   F(2,4) = sin(psi)*dt;
F(3,5) = -dt;
ekf.P = F*ekf.P*F' + ekf.Qc*dt;
end
