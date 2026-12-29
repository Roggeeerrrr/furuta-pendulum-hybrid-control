%% Phase 2 Step 1: Linearized State-Space Around Upright Equilibrium (theta1 = 0)
clear; clc;

cd('C:\furuta_simscape');
furuta_params;
load('motor_physical_params.mat');   % Loads J_m, b_eff, K_v, J0, K_dc, tau_m1, tau_m2

% Effective arm-side inertia including reflected motor inertia J_m and coupling m1*L0_eff^2
J0_eff = J_m + J0 + m1 * (L0_eff^2);  % [derived] [kg*m^2]
J1_eff = J1 + m1 * (l1^2);            % [derived] [kg*m^2] (= J1_pivot)
C_coup = m1 * L0_eff * l1;            % [derived] [kg*m^2] Inertia coupling term

% Mass matrix M around upright equilibrium (theta1 = 0)
M = [ J0_eff,  C_coup;
      C_coup,  J1_eff ];

% Damping matrix D (motor+gearbox effective damping on theta0; b1 [estimated] on theta1)
D = [ b_eff,   0;
      0,       b1 ];

% Gravity linearized stiffness around upright equilibrium (d(tau_g)/d(theta1) at theta1=0)
% Upright is unstable open-loop: positive tilt theta1 creates toppling torque m1*g*l1*theta1
K_grav = [ 0,  0;
           0, -m1 * g * l1 ];

% Input torque vector per unit V_cmd: tau = [K_v * V_cmd; 0]
B_tau = [ K_v;
          0 ];

% State x = [theta0; theta1; dtheta0; dtheta1], input u = V_cmd
A_up = [ zeros(2,2),       eye(2);
        -M \ K_grav,     -M \ D ];

B_up = [ zeros(2,1);
          M \ B_tau ];

% Measure both angles [theta0; theta1]
C_up = [ 1, 0, 0, 0;
         0, 1, 0, 0 ];
D_up = zeros(2, 1);

eig_A_up = eig(A_up);
fprintf('=== Upright Linearized State-Space (x = [th0; th1; dth0; dth1], u = V_cmd) ===\n');
disp('A_up ='); disp(A_up);
disp('B_up ='); disp(B_up);
disp('Open-loop eigenvalues around upright (theta1 = 0):');
disp(eig_A_up);

save('furuta_linear_plant.mat', 'A_up', 'B_up', 'C_up', 'D_up', 'J0_eff', 'J1_eff', 'eig_A_up');