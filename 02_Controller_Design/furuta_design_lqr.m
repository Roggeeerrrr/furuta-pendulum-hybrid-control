%% Phase 2 Step 3: LQR Controller Design & Comparison with Pole Placement
clear; clc; close all;

cd('C:\furuta_simscape');
load('furuta_linear_plant.mat');
load('furuta_controllers_phase2.mat');

% Bryson-style starting weights: penalize pendulum angle theta1 strongly,
% allow moderate arm angle theta0 excursion, and weight control effort R
Q = diag([10, 400, 1, 20]);
R = 1.0;

[K_lqr, S_lqr, eig_cl_lqr] = lqr(A_up, B_up, Q, R); %#ok<ASGLU>

fprintf('=== LQR Design ===\n');
disp('Q ='); disp(diag(Q).');
fprintf('R = %.4f\n', R);
disp('Gain K_lqr ='); disp(K_lqr);
disp('Closed-loop eigenvalues (LQR):'); disp(eig_cl_lqr);

% Compare both controllers on x0 = [0; 0.08; 0; 0] (~4.6 deg tilt)
t_sim = 0:0.005:3.0;
x0    = [0; 0.08; 0; 0];

sys_pp  = ss(A_up - B_up*K_pp,  zeros(4,1), [eye(4); -K_pp],  zeros(5,1));
sys_lqr = ss(A_up - B_up*K_lqr, zeros(4,1), [eye(4); -K_lqr], zeros(5,1));

[~, t_out, x_pp]  = initial(sys_pp,  x0, t_sim);
[~, ~,     x_lqr] = initial(sys_lqr, x0, t_sim);

u_pp  = -x_pp  * K_pp.';
u_lqr = -x_lqr * K_lqr.';

fprintf('Peak |u_pp|  = %.2f V | Peak |u_lqr| = %.2f V\n', max(abs(u_pp)), max(abs(u_lqr)));

figure('Name', 'Pole Placement vs LQR');
subplot(2,1,1);
plot(t_out, rad2deg(x_pp(:,2)), 'LineWidth', 1.5); hold on;
plot(t_out, rad2deg(x_lqr(:,2)), '--', 'LineWidth', 1.5);
grid on; xlabel('Time [s]'); ylabel('\theta_1 [deg]');
legend('Pole Placement', 'LQR', 'Location', 'best');
title('Pendulum Angle \theta_1 Response');

subplot(2,1,2);
plot(t_out, u_pp, 'LineWidth', 1.5); hold on;
plot(t_out, u_lqr, '--', 'LineWidth', 1.5);
grid on; xlabel('Time [s]'); ylabel('V_{cmd} [V]');
legend('Pole Placement', 'LQR', 'Location', 'best');
title('Control Effort V_{cmd}');

save('furuta_controllers_phase2.mat', 'p_des', 'K_pp', 'eig_cl_pp', ...
     'Q', 'R', 'K_lqr', 'eig_cl_lqr', '-append');