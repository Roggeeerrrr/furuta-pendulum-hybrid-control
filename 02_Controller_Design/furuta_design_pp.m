%% Phase 2 Step 2: Pole Placement Controller Design & Linear Closed-Loop Check
clear; clc; close all;

cd('C:\furuta_simscape');
load('furuta_linear_plant.mat');

% Choose desired closed-loop poles in Left Half-Plane
p_des = [-14, -18, -8 + 6j, -8 - 6j];

K_pp = place(A_up, B_up, p_des);
A_cl_pp = A_up - B_up * K_pp;
eig_cl_pp = eig(A_cl_pp);

fprintf('=== Pole Placement Design ===\n');
disp('Desired poles:'); disp(p_des.');
disp('Gain K_pp ='); disp(K_pp);
disp('Actual closed-loop eigenvalues:'); disp(eig_cl_pp);

% Simulate initial disturbance response: x0 = [0; 0.08; 0; 0] (~4.6 deg tilt)
t_sim = 0:0.005:3.0;
x0    = [0; 0.08; 0; 0];
sys_cl = ss(A_cl_pp, zeros(4,1), [eye(4); -K_pp], zeros(5,1));
[~, t_out, x_resp] = initial(sys_cl, x0, t_sim);

th0_deg = rad2deg(x_resp(:,1));
th1_deg = rad2deg(x_resp(:,2));
u_pp    = -x_resp * K_pp.';

fprintf('Peak |u_pp| for x0 = [0, 4.6 deg, 0, 0]: %.2f V\n', max(abs(u_pp)));

figure('Name', 'Pole Placement Linear Response');
subplot(2,1,1);
plot(t_out, th1_deg, 'LineWidth', 1.5); hold on;
plot(t_out, th0_deg, '--', 'LineWidth', 1.5);
grid on; xlabel('Time [s]'); ylabel('Angle [deg]');
legend('\theta_1 (pendulum)', '\theta_0 (arm)', 'Location', 'best');
title('Closed-Loop Angles (Pole Placement)');

subplot(2,1,2);
plot(t_out, u_pp, 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('V_{cmd} [V]');
title('Control Voltage u_{pp} = -K_{pp} x');

save('furuta_controllers_phase2.mat', 'p_des', 'K_pp', 'eig_cl_pp');