%% Phase 1: Open-Loop Validation (Simscape vs Analytical Euler-Lagrange)
% + Linearized State-Space Model around Upright Equilibrium (theta1 = 0)
clear; clc; close all;
furuta_params;   % Load SolidWorks SI parameters into Workspace

%% 1. Derived Exact 3D Rigid-Body Inertial Constants
x_cm_motor = r_motor_to_pend(1) + CoM_pend(3);           % [m] ~0.008625 m

p.g      = g;
p.m1     = m1;
p.l1     = l1;
p.b0     = b0;                                           % [estimated]
p.b1     = b1;                                           % [estimated]
p.J0_hat = J0 + MoI_pend(1) + m1 * x_cm_motor^2;         % [kg*m^2]
p.J1_hat = J1 + m1 * l1^2;                               % [kg*m^2]
p.J_sin2 = (MoI_pend(2) + m1 * l1^2) - MoI_pend(1);      % [kg*m^2]
p.C_coup = m1 * x_cm_motor * l1 - PoI_pend(2);           % [kg*m^2]

%% 2. Run Open-Loop Simscape Simulation (tau = 0, small upright tilt)
theta1_0 = 0.05;                                         % [rad] (~2.86 deg)
assignin('base', 'theta1_0', theta1_0);

out = sim('furuta_simscape', 'StopTime', '5');
if any(strcmp(out.who, 'sim_x'))
    ts = out.get('sim_x');
else
    ts = evalin('base', 'sim_x');
end

t_sim = ts.Time;
x_sim = squeeze(ts.Data);
if size(x_sim, 2) ~= 4
    x_sim = x_sim';
end

%% 3. Solve Analytical Nonlinear Euler-Lagrange ODE at Identical Timestamps
x0   = [0; theta1_0; 0; 0];                              % [theta0; theta1; dtheta0; dtheta1]
opts = odeset('RelTol', 1e-8, 'AbsTol', 1e-10);
[~, x_ode] = ode45(@(t, x) furuta_ode(t, x, 0, p), t_sim, x0, opts);

%% 4. Quantitative Validation (RMS Error)
err_rms = sqrt(mean((x_sim - x_ode).^2, 1));
fprintf('=== Phase 1 Open-Loop Validation (Simscape vs Analytical ODE) ===\n');
fprintf('RMS Error theta0  : %.6f rad\n',   err_rms(1));
fprintf('RMS Error theta1  : %.6f rad\n',   err_rms(2));
fprintf('RMS Error dtheta0 : %.6f rad/s\n', err_rms(3));
fprintf('RMS Error dtheta1 : %.6f rad/s\n', err_rms(4));

%% 5. Plot Comparison (Ready for Phase 1 Report)
figure('Name', 'Phase 1: Open-Loop Validation', 'Color', 'w', 'Position', [100 100 900 650]);
labels = {'\theta_0 (rad)', '\theta_1 (rad)', 'd\theta_0/dt (rad/s)', 'd\theta_1/dt (rad/s)'};
for k = 1:4
    subplot(2, 2, k);
    plot(t_sim, x_sim(:, k), 'b-', 'LineWidth', 1.6); hold on;
    plot(t_sim, x_ode(:, k), 'r--', 'LineWidth', 1.4);
    grid on; xlabel('Time (s)'); ylabel(labels{k});
    title(sprintf('%s (RMS err = %.2e)', labels{k}, err_rms(k)));
    if k == 1
        legend('Simscape Multibody', 'Analytical ODE', 'Location', 'best');
    end
end

%% 6. Linearized State-Space Model around Upright Equilibrium (x = 0)
M0 = [p.J0_hat, -p.C_coup;
     -p.C_coup,  p.J1_hat];
K0 = [0,  0;
      0, -p.m1 * p.g * p.l1];
D0 = [p.b0, 0;
      0,    p.b1];

A = [zeros(2), eye(2);
    -M0\K0,   -M0\D0];
B = [0; 0; M0 \ [1; 0]];
C = eye(4);
D = zeros(4, 1);

poles_ol = eig(A);
Co_rank  = rank(ctrb(A, B));

fprintf('\n=== Linearized Plant Around Upright Equilibrium ===\n');
disp('Open-Loop Poles (rad/s):');
disp(poles_ol);
fprintf('Controllability Matrix Rank: %d / 4\n', Co_rank);

save('furuta_linear_plant.mat', 'A', 'B', 'C', 'D', 'p');