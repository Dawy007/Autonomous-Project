function plot_results(R)
%% plot_results.m - trajectory, estimation error and sensor signals
figure('Name', sprintf('Task %d results', R.task), 'Color', 'w');
subplot(4,1,1); hold on; grid on;
plot(R.X, R.Y, 'k', R.Xe, R.Ye, 'm--', R.Xgod, R.Ygod, 'g:', 'LineWidth', 1.2);
for i = 1:numel(R.trk.lineY), plot([0 R.trk.length], R.trk.lineY(i)*[1 1], 'Color', [0.6 0.6 0.6]); end
a = linspace(0, 2*pi, 40);
for i = 1:numel(R.trk.obstacles)
    o = R.trk.obstacles(i);
    plot(o.x + o.radius*cos(a), o.y + o.radius*sin(a), 'r', 'LineWidth', 1.5);
end
legend('true', 'EKF', 'encoder+gyro only'); ylabel('Y [m]'); ylim([-0.2 1.0]);
subplot(4,1,2);
plot(R.t, 1000*(R.Ye - R.Y), R.t, 1000*R.sigY*[2 -2], 'k:'); grid on;
ylabel('Y error [mm]'); title('EKF lateral error with 2-sigma bounds');
subplot(4,1,3);
plot(R.t, R.usRaw, '.', R.t, R.range, 'LineWidth', 1.2); grid on; ylabel('range [m]');
legend('raw ultrasonic', 'filtered');
subplot(4,1,4);
plot(R.t, R.v, R.t, R.ve, '--', R.t, R.state/5, R.t, R.delta); grid on; xlabel('t [s]');
legend('v true', 'v est', 'state/5', 'steer [rad]');
end
