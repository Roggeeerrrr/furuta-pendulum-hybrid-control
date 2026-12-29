%% Step 1: Parse Arduino Multi-Step Data & Extract Unloaded Motor Parameters
clear; clc; close all;

%% 1. Parse raw Serial Monitor text (handles 'HH:MM:SS ->' timestamps automatically)
filename = 'motor_unloaded.txt';
lines = readlines(filename);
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

assert(~isempty(data), 'No valid rows found. Check motor_unloaded.txt content.');
fprintf('Loaded %d samples cleanly.\n', size(data, 1));

%% 2. Convert to SI Units
CPR_out  = 1967;                    % [measured] 9835 ticks / 5 rev
V_supply = 12.0;                    % [estimated/nominal] 12V supply (no multimeter)

t     = (data(:,1) - data(1,1)) / 1000;   % [s]
pwm   = data(:,2);
theta = data(:,3) * (2*pi / CPR_out);     % [rad]
V_cmd = V_supply * (pwm / 255);           % [V] Commanded input to (L298N + Motor)

dt = diff(t);
dt(dt <= 0) = 5e-3;
omega_raw = [0; diff(theta) ./ dt];       % [rad/s] Unfiltered speed
omega_sm  = movmean(omega_raw, 5);        % [rad/s] Light smoothing for plotting only

%% 3. Fit 1st-Order Response to Each Step Directly on Angle theta(t)
% Integrating omega(t) = w_ss*(1 - exp(-t/tau)) avoids differentiation noise:
% dtheta(t) = w_ss * (t - tau*(1 - exp(-t/tau)))
step_starts = [0.2, 2.2, 4.2];            % [s] Scheduled step times in Arduino code
step_pwms   = [120, 180, 255];
V_steps     = V_supply * (step_pwms / 255);

w_ss_est = zeros(1, 3);
tau_est  = zeros(1, 3);
omega_fit_full = zeros(size(t));

fprintf('\n=== Per-Step Unloaded Fit Results ===\n');
for k = 1:3
    idx = (t >= step_starts(k)) & (t <= step_starts(k) + 1.15);
    tk  = t(idx) - t(find(idx, 1, 'first'));
    thk = theta(idx) - theta(find(idx, 1, 'first'));

    % Initial guess from last 0.4s slope
    w0 = (thk(end) - thk(round(end*0.6))) / (tk(end) - tk(round(end*0.6)));

    cost = @(par) sum((thk - par(1) * (tk - par(2)*(1 - exp(-tk/par(2))))).^2) ...
                  + 1e9*(par(2) <= 1e-4) + 1e9*(par(1) <= 0);
    par_opt = fminsearch(cost, [w0, 0.04]);

    w_ss_est(k) = par_opt(1);
    tau_est(k)  = par_opt(2);
    omega_fit_full(idx) = w_ss_est(k) * (1 - exp(-tk / tau_est(k)));

    fprintf('Step %d (PWM=%3d, V_cmd=%5.2f V): w_ss = %6.2f rad/s (%5.1f RPM) | tau_m1 = %.4f s (%.1f ms)\n', ...
        k, step_pwms(k), V_steps(k), w_ss_est(k), w_ss_est(k)*60/(2*pi), tau_est(k), tau_est(k)*1000);
end

%% 4. Linear Fit for K_dc and Effective Deadzone V_dz: w_ss = K_dc * (V_cmd - V_dz)
p_lin  = polyfit(V_steps, w_ss_est, 1);
K_dc   = p_lin(1);                  % [rad/(s*V_cmd)]
V_dz   = -p_lin(2) / K_dc;          % [V_cmd]
tau_m1 = mean(tau_est);             % [s]

fprintf('\n=== Unloaded Motor+L298N Summary (Input = V_cmd) ===\n');
fprintf('K_dc   = %.4f rad/(s*V)\n', K_dc);
fprintf('V_dz   = %.4f V (effective deadzone + L298N drop)\n', V_dz);
fprintf('tau_m1 = %.4f s (%.1f ms)\n', tau_m1, tau_m1*1000);

save('motor_unloaded_id.mat', 't', 'V_cmd', 'theta', 'omega_raw', 'K_dc', 'V_dz', 'tau_m1', 'CPR_out');

%% 5. Plots for Visual Verification
figure('Name', 'Unloaded Motor Identification', 'Color', 'w', 'Position', [100 100 950 600]);

subplot(2,2,[1 2]);
plot(t, omega_raw, 'Color', [0.75 0.85 1], 'DisplayName', 'Raw \omega (from ticks)'); hold on;
plot(t, omega_sm,  'b-', 'LineWidth', 1.3, 'DisplayName', 'Smoothed \omega');
plot(t, omega_fit_full, 'r--', 'LineWidth', 1.8, 'DisplayName', '1st-Order Fit (each step)');
grid on; xlabel('Time (s)'); ylabel('\omega (rad/s)');
title('Unloaded GA25-370 Multi-Step Speed Response');
legend('Location', 'best');

subplot(2,2,3);
plot(V_steps, w_ss_est, 'bo', 'MarkerSize', 8, 'MarkerFaceColor', 'b'); hold on;
V_plot = linspace(0, 12.5, 100);
plot(V_plot, max(0, K_dc*(V_plot - V_dz)), 'r-', 'LineWidth', 1.6);
grid on; xlabel('V_{cmd} (V)'); ylabel('\omega_{ss} (rad/s)');
title(sprintf('Steady-State Gain: K_{dc}=%.3f, V_{dz}=%.2f V', K_dc, V_dz));

subplot(2,2,4);
plot(t, V_cmd, 'k-', 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('V_{cmd} (V)');
title('Commanded Voltage Steps');