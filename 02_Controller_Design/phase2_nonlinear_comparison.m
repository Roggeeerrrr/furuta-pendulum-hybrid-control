%% Phase 2 Final: Nonlinear Simscape Comparison (PID vs Pole Placement vs LQR)
clear; clc; close all;

cd('C:\furuta_simscape');
furuta_params;
load('motor_physical_params.mat');
load('furuta_controllers_phase2.mat');

% Initial tilt (~4.6 deg) & Simscape pendulum-axis sign convention
theta1_0  = 0.08;
sign_corr = [1, -1, 1, -1];

controllers = {
    'Dual-Loop PD/PID', K_pid .* sign_corr;
    'Pole Placement',   K_pp  .* sign_corr;
    'LQR',              K_lqr .* sign_corr
};

results = struct();

for i = 1:size(controllers, 1)
    name     = controllers{i, 1};
    K_active = controllers{i, 2};
    assignin('base', 'K_active', K_active);
    assignin('base', 'theta1_0', theta1_0);

    fprintf('Running Simscape for: %s ...\n', name);
    out = sim('furuta_closedloop_simscape', 'StopTime', '3.0');

    % Extract logged states (outsim_x) and voltage (outsim_u)
    x_ts = out.sim_x;
    t    = x_ts.Time;
    x    = squeeze(x_ts.Data);
    if size(x, 1) == 4 && size(x, 2) ~= 4, x = x.'; end

    u_ts = out.outsim_u;
    t_u  = u_ts.Time;
    u    = squeeze(u_ts.Data);

    th0_deg = rad2deg(x(:,1));
    th1_deg = rad2deg(x(:,2));

    % Settling time (|theta1| stays within 0.2 deg)
    idx_out = find(abs(th1_deg) > 0.2, 1, 'last');
    if isempty(idx_out), ts_val = 0; else, ts_val = t(idx_out); end

    results(i).name    = name;
    results(i).t       = t;
    results(i).th0_deg = th0_deg;
    results(i).th1_deg = th1_deg;
    results(i).t_u     = t_u;
    results(i).u       = u;
    results(i).ts      = ts_val;
    results(i).max_th0 = max(abs(th0_deg));
    results(i).min_th1 = min(th1_deg);
    results(i).peak_u  = max(abs(u));
end

% Print summary table
fprintf('\n=== Phase 2 Nonlinear Simscape Comparison (theta1_0 = 4.6 deg) ===\n');
fprintf('%-18s | %-10s | %-12s | %-12s | %-10s\n', ...
    'Controller', 'Ts [s]', 'Undershoot', 'Max |th0|', 'Peak |V|');
fprintf('%s\n', repmat('-', 1, 72));
for i = 1:numel(results)
    fprintf('%-18s | %8.3f s | %9.2f deg | %9.2f deg | %7.2f V\n', ...
        results(i).name, results(i).ts, results(i).min_th1, ...
        results(i).max_th0, results(i).peak_u);
end

% Plot 3-way comparison
styles = {'-', '--', ':'};
figure('Name', 'Phase 2 Nonlinear Simscape Comparison');
subplot(3,1,1); hold on; grid on;
for i = 1:numel(results)
    plot(results(i).t, results(i).th1_deg, styles{i}, 'LineWidth', 1.6);
end
ylabel('\theta_1 [deg]'); title('Pendulum Angle \theta_1 (Nonlinear Simscape)');
legend({results.name}, 'Location', 'best');

subplot(3,1,2); hold on; grid on;
for i = 1:numel(results)
    plot(results(i).t, results(i).th0_deg, styles{i}, 'LineWidth', 1.6);
end
ylabel('\theta_0 [deg]'); title('Arm Angle \theta_0');

subplot(3,1,3); hold on; grid on;
for i = 1:numel(results)
    plot(results(i).t_u, results(i).u, styles{i}, 'LineWidth', 1.6);
end
xlabel('Time [s]'); ylabel('V_{cmd} [V]'); title('Control Effort V_{cmd} (Saturated \pm12 V)');