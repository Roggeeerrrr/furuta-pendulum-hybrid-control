%% Step 2: Parse Loaded (Motor + Arm) Data & Separate b_eff, J_m, K_v
clear; clc; close all;

cd('C:\furuta_simscape');
furuta_params;

% Locate Arm inertia J0 in workspace (adjust only if your variable uses another name)
assert(exist('J0', 'var') == 1, ...
    'Variable J0 not found. Run `whos` in Command Window and check Arm inertia name in furuta_params.m.');

%% 1. Parse motor_arm_only.txt
lines = readlines('motor_arm_only.txt');
data = [];
for i = 1:numel(lines)
    str = strtrim(lines(i));
    if contains(str, '->')
        str = strtrim(extractAfter(str, '->'));
    end
    vals = sscanf(str, '%f,%f,%f');
    if numel(vals) == 3
        data(end+1, :) = vals'; %#ok<SAGROW>
    end
end

assert(~isempty(data), 'No valid rows found in motor_arm_only.txt');
fprintf('Loaded %d samples from motor_arm_only.txt.\n', size(data, 1));

%% 2. Convert to SI Units
CPR_out = 1967;                          % [measured] 9835 ticks / 5 rev
t_arm   = (data(:,1) - data(1,1)) / 1000;
th_arm  = data(:,3) * (2*pi / CPR_out);  % [rad]

%% 3. Fit 1st-Order Response to Each Step on Angle theta(t)
step_starts = [0.2, 2.2, 4.2];
w2_steps    = zeros(1, 3);
tau2_steps  = zeros(1, 3);

fprintf('\n=== Per-Step Loaded (Motor + Arm) Fit Results ===\n');
for k = 1:3
    idx = (t_arm >= step_starts(k)) & (t_arm <= step_starts(k) + 1.15);
    tk  = t_arm(idx) - t_arm(find(idx, 1, 'first'));
    thk = th_arm(idx) - th_arm(find(idx, 1, 'first'));

    w0 = (thk(end) - thk(round(end*0.6))) / (tk(end) - tk(round(end*0.6)));
    cost = @(par) sum((thk - par(1) * (tk - par(2)*(1 - exp(-tk/par(2))))).^2) ...
                  + 1e9*(par(2) <= 1e-4) + 1e9*(par(1) <= 0);
    par_opt = fminsearch(cost, [w0, 0.08]);

    w2_steps(k)   = par_opt(1);
    tau2_steps(k) = par_opt(2);
    fprintf('Step %d: w_ss = %6.2f rad/s | tau_m2 = %.4f s (%.1f ms)\n', ...
        k, w2_steps(k), tau2_steps(k), tau2_steps(k)*1000);
end

%% 4. Separate Physical Parameters Using Known Arm Inertia J0
tau_m1 = 0.0457;            % [derived] Unloaded motor time constant [s]
tau_m2 = mean(tau2_steps);  % [derived] Loaded (Motor + Arm) time constant [s]
K_dc   = 1.4651;            % [derived] Linear speed gain across 0-12V [rad/(s*V)]

fprintf('\nComparison: tau_m1 = %.4f s (%.1f ms) vs. tau_m2 = %.4f s (%.1f ms)\n', ...
    tau_m1, tau_m1*1000, tau_m2, tau_m2*1000);

assert(tau_m2 > tau_m1 + 1e-4, ...
    'tau_m2 is not noticeably larger than tau_m1. Check J0 units/value or mechanical coupling.');

b_eff = J0 / (tau_m2 - tau_m1);  % [derived] Effective damping (gearbox + Back-EMF) [N*m*s/rad]
J_m   = b_eff * tau_m1;          % [derived] Reflected motor + gearbox inertia [kg*m^2]
K_v   = K_dc * b_eff;            % [derived] Torque constant per commanded volt [N*m/V]

fprintf('\n=== Separated Physical Parameters (Output Shaft Frame) ===\n');
fprintf('J0 (CAD/known) = %.6e kg*m^2\n', J0);
fprintf('b_eff          = %.6f N*m*s/rad\n', b_eff);
fprintf('J_m            = %.6e kg*m^2\n', J_m);
fprintf('K_v            = %.6f N*m/V\n', K_v);

save('motor_physical_params.mat', ...
    'tau_m1', 'tau_m2', 'tau2_steps', 'w2_steps', 'K_dc', 'b_eff', 'J_m', 'K_v', 'J0', 'CPR_out');