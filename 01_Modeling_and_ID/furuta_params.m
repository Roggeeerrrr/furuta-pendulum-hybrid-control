%% Furuta Pendulum Parameters (SI Units)
% Source: SolidWorks Mass Properties (Positive Tensor Notation)
% Note: Simscape Multibody uses NEGATED products of inertia [Iyz Izx Ixy]

g = 9.81;                     % [m/s^2] Gravity

%% 1. Rotating Arm (measured from SolidWorks relative to csmotor)
m_arm   = 0.305790;           % [kg]
CoM_arm = [-0.018812, -0.000635, 0.020926]; % [m] in csmotor frame
MoI_arm = [0.000180,  0.000407,  0.000414]; % [kg*m^2] [Lxx Lyy Lzz] at CoM
PoI_arm = [0.000006,  0.000110, -0.000008]; % [kg*m^2] Negated [Lyz Lzx Lxy]
J0      = 0.000522;           % [kg*m^2] Arm Izz about csmotor Z-axis

%% 2. Pendulum + 8x8mm Rigid Coupler (measured/derived relative to cspendulum, upright along +X)
m1       = 0.023260;          % [kg]
l1       = 0.008975;          % [m] CoM perpendicular distance from pivot axis
CoM_pend = [0.008975, 0, -0.059856];        % [m] in upright cspendulum frame
MoI_pend = [0.000043, 0.000053, 0.000012];  % [kg*m^2] [Ixx Iyy Izz] at CoM
PoI_pend = [0, -0.0000153, 0];              % [kg*m^2] Negated [Iyz Izx Ixy] (critical for L0 coupling)
J1       = 0.000012;          % [kg*m^2] Pendulum inertia about CoM (pivot axis)
J1_pivot = 0.000014;          % [kg*m^2] Pendulum inertia about pivot (J1 + m1*l1^2)

%% 3. Frame Transform: csmotor -> cspendulum (derived exactly from SolidWorks CoM frames)
r_motor_to_pend = [0.068481, 0, 0.038001];  % [m] [dx dy dz] in csmotor frame
L0_eff          = 0.0814;                   % [m] Effective coupling arm length (derived from SolidWorks Ixy = 0.000017)

%% 4. Joint Damping (ESTIMATED for Phase 1/2 simulation; identify experimentally in Phase 3)
b0 = 1e-4;                    % [N*m*s/rad] Estimated motor shaft viscous damping
b1 = 1e-5;                    % [N*m*s/rad] Estimated pendulum encoder viscous damping

%% 5. Initial Pendulum Angle for Open-Loop Tests
theta1_0 = 0.05;              % [rad] (~2.9 deg from upright; use pi + 0.1 for hanging test)