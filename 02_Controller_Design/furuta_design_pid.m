%% Phase 2 Step 4: Dual-Loop PD/PID Design & 3-Way Linear Comparison (PID vs PP vs LQR)
clear; clc; close all;

cd('C:\furuta_simscape');
load('furuta_linear_plant.mat');
load('furuta_controllers_phase2.mat');

% Dual-Loop PD gains (u = Kp1*th1 + Kd1*dth1 + Kp0*th0 + Kd0*dth0)
% Positive sign because B_up(4) = -29.95 < 0 (positive u pulls +th1 back to 0)
Kp1 = 40.0;   Ki1 = 0.0;   Kd1 = 3.2;   % Pendulum loop
Kp0 = 6.0;    Ki0 = 0.0;   Kd0 = 2.5;   % Arm centering loop

% Equivalent state-feedback vector K_pid such that u = -K_pid * x
K_pid = -[Kp0, Kp1, Kd0, Kd1];
A_cl_pid   = A_up - B_up * K_pid;
eig_cl_pid = eig(A_cl_pid);

fprintf('=== Dual-Loop PD/PID Design ===\n');
fprintf('Pendulum: Kp1 = %.2f, Ki1 = %.2f, Kd1 = %.2f\n', Kp1, Ki1, Kd1);
fprintf('Arm:      Kp0 = %.2f, Ki0 = %.2f, Kd0 = %.2f\n', Kp0, Ki0, Kd0);
disp('Closed-loop eigenvalues (PID):'); disp(eig_cl_pid);

% 3-Way Comparison on x0 = [0; 0.08; 0; 0] (~4.6 deg tilt)
t_sim = 0:0.005:3.0;
x0    = [0; 0.08; 0; 0];

sys_pid = ss(A_cl_pid,          zeros(4,1), [eye(4); -K_pid], zeros(5,1));
sys_pp  = ss(A_up - B_up*K_pp,  zeros(4,1), [eye(4); -K_pp],  zeros(5,1));
sys_lqr = ss(A_up - B_up*K_lqr, zeros(4,1), [eye(4); -K_lqr], zeros(5,1));

[~, t_out, x_pid] = initial(sys_pid, x0, t_sim);
[~, ~,     x_pp]  = initial(sys_pp,  x0, t_sim);
[~, ~,     x_lqr] = initial(sys_lqr, x0, t_sim);

u_pid = -x_pid * K_pid.';
u_pp  = -x_pp  * K_pp.';
u_lqr = -x_lqr * K_lqr.';

fprintf('\n=== 3-Way Peak Control Voltage (x0 = 4.6 deg) ===\n');
fprintf('PID: %.2f V | Pole Placement: %.2f V | LQR: %.2f V\n', ...
    max(abs(u_pid)), max(abs(u_pp)), max(abs(u_lqr)));

figure('Name', 'Phase 2: PID vs Pole Placement vs LQR');
subplot(3,1,1);
plot(t_out, rad2deg(x_pid(:,2)), 'LineWidth', 1.5); hold on;
plot(t_out, rad2deg(x_pp(:,2)),  '--', 'LineWidth', 1.5);
plot(t_out, rad2deg(x_lqr(:,2)), ':',  'LineWidth', 1.8);
grid on; ylabel('\theta_1 [deg]');
legend('Dual-Loop PD/PID', 'Pole Placement', 'LQR', 'Location', 'best');
title('Pendulum Angle \theta_1');

subplot(3,1,2);
plot(t_out, rad2deg(x_pid(:,1)), 'LineWidth', 1.5); hold on;
plot(t_out, rad2deg(x_pp(:,1)),  '--', 'LineWidth', 1.5);
plot(t_out, rad2deg(x_lqr(:,1)), ':',  'LineWidth', 1.8);
grid on; ylabel('\theta_0 [deg]');
title('Arm Angle \theta_0');

subplot(3,1,3);
plot(t_out, u_pid, 'LineWidth', 1.5); hold on;
plot(t_out, u_pp,  '--', 'LineWidth', 1.5);
plot(t_out, u_lqr, ':',  'LineWidth', 1.8);
grid on; xlabel('Time [s]'); ylabel('V_{cmd} [V]');
title('Control Effort V_{cmd}');

save('furuta_controllers_phase2.mat', ...
     'Kp1', 'Ki1', 'Kd1', 'Kp0', 'Ki0', 'Kd0', 'K_pid', 'eig_cl_pid', '-append');