%% Phase 2 Rubric Completion Script (Sections 4.2 & 4.7)
% 1) Downward vs Upright Equilibrium Eigenvalues
% 2) PID Loop Gain & Phase Margins
% 3) Nonlinear Simscape 3-Way Comparison at theta1_0 = 0.08 rad (with IAE/ISE/ITAE/RMS)
clear; clc; close all;

cd('C:\furuta_simscape');
furuta_params;
load('motor_physical_params.mat');
load('furuta_linear_plant.mat');       % A_up, B_up
load('furuta_controllers_phase2.mat'); % K_pid, K_pp, K_lqr

%% ========================================================================
%  PART 1: Open-Loop Stability (Upright vs Downward Equilibrium)
%  ========================================================================
% At theta1 = pi (downward), cos(pi) = -1 flips M12 and gravity torque sign:
% A_down(4,2) = -A_up(4,2), A_down(3,4) = -A_up(3,4), A_down(4,3) = -A_up(4,3)
A_down = A_up;
A_down(4,2) = -A_up(4,2);
A_down(3,4) = -A_up(3,4);
A_down(4,3) = -A_up(4,3);

eig_up   = eig(A_up);
eig_down = eig(A_down);

fprintf('=== PART 1: Open-Loop Eigenvalues (Section 4.2) ===\n');
fprintf('Upright  (theta1 = 0)  :\n'); disp(eig_up.');
fprintf('Downward (theta1 = pi) :\n'); disp(eig_down.');

%% ========================================================================
%  PART 2: Dual-Loop PD/PID Stability Margins (Loop broken at plant input u)
%  ========================================================================
% Loop transfer function L(s) = K_pid * (sI - A_up)^(-1) * B_up
sys_L_pid = ss(A_up, B_up, K_pid, 0);
[Gm, Pm, Wcg, Wcp] = margin(sys_L_pid);
Gm_dB = 20*log10(Gm);

fprintf('=== PART 2: Dual-Loop PD/PID Stability Margins (Section 4.2) ===\n');
fprintf('Gain Margin  : %.2f dB (at Wcg = %.2f rad/s)\n', Gm_dB, Wcg);
fprintf('Phase Margin : %.2f deg (at Wcp = %.2f rad/s)\n\n', Pm, Wcp);

figure('Name', 'PID Loop Gain and Phase Margins');
margin(sys_L_pid); grid on;
title('Open-Loop Frequency Response L(s) for Dual-Loop PD/PID');

%% ========================================================================
%  PART 3: Nonlinear Simscape Comparison at theta1_0 = 0.08 rad (4.6 deg)
%  ========================================================================
% Fix InitFcn so furuta_params does not overwrite theta1_0 = 0.08
init_safe = sprintf(['if exist(''theta1_0'',''var''), th1_keep = theta1_0; end\n' ...
    'furuta_params;\n' ...
    'if exist(''th1_keep'',''var''), theta1_0 = th1_keep; clear th1_keep; end\n' ...
    'load(''motor_physical_params.mat'');\n' ...
    'load(''furuta_controllers_phase2.mat'');\n' ...
    'if ~exist(''K_active'',''var''), K_active = K_pp .* [1,-1,1,-1]; end']);
load_system('furuta_closedloop_simscape');
set_param('furuta_closedloop_simscape', 'InitFcn', init_safe);
save_system('furuta_closedloop_simscape');

theta1_0  = 0.08;             % 4.58 deg (matches linear test)
sign_corr = [1, -1, 1, -1];   % Simscape pendulum-axis sign convention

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

    x_ts = out.sim_x;
    t    = x_ts.Time;
    x    = squeeze(x_ts.Data);
    if size(x, 1) == 4 && size(x, 2) ~= 4, x = x.'; end

    u_ts = out.outsim_u;
    t_u  = u_ts.Time;
    u    = squeeze(u_ts.Data);

    th0_rad = x(:,1);
    th1_rad = x(:,2);
    th0_deg = rad2deg(th0_rad);
    th1_deg = rad2deg(th1_rad);

    % Settling time (|theta1| stays within 0.2 deg)
    idx_out = find(abs(th1_deg) > 0.2, 1, 'last');
    if isempty(idx_out), ts_val = 0; else, ts_val = t(idx_out); end

    % Error-integral indices on theta1 [rad] & Control effort
    iae_val  = trapz(t, abs(th1_rad));
    ise_val  = trapz(t, th1_rad.^2);
    itae_val = trapz(t, t .* abs(th1_rad));
    rms_u    = sqrt(trapz(t_u, u.^2) / (t_u(end) - t_u(1)));

    results(i).name    = name;
    results(i).t       = t;
    results(i).th0_deg = th0_deg;
    results(i).th1_deg = th1_deg;
    results(i).t_u     = t_u;
    results(i).u       = u;
    results(i).ts      = ts_val;
    results(i).min_th1 = min(th1_deg);
    results(i).max_th0 = max(abs(th0_deg));
    results(i).iae     = iae_val;
    results(i).ise     = ise_val;
    results(i).itae    = itae_val;
    results(i).peak_u  = max(abs(u));
    results(i).rms_u   = rms_u;
end

% Print complete Section 4.7 benchmark table
fprintf('\n=== PART 3: Nonlinear Simscape Benchmark (theta1_0 = 0.08 rad / 4.58 deg) ===\n');
fprintf('%-17s | %6s | %10s | %9s | %7s | %7s | %7s | %7s | %6s\n', ...
    'Controller', 'Ts[s]', 'Undershoot', 'Max|th0|', 'IAE', 'ISE', 'ITAE', 'Peak|V|', 'RMS|V|');
fprintf('%s\n', repmat('-', 1, 96));
for i = 1:numel(results)
    fprintf('%-17s | %6.3f | %7.2f deg | %6.2f deg | %7.4f | %7.5f | %7.4f | %6.2f V | %5.2f V\n', ...
        results(i).name, results(i).ts, results(i).min_th1, results(i).max_th0, ...
        results(i).iae, results(i).ise, results(i).itae, results(i).peak_u, results(i).rms_u);
end

% Plot 3-way nonlinear comparison
styles = {'-', '--', ':'};
figure('Name', 'Phase 2 Final Nonlinear Simscape Comparison (0.08 rad)');
subplot(3,1,1); hold on; grid on;
for i = 1:numel(results)
    plot(results(i).t, results(i).th1_deg, styles{i}, 'LineWidth', 1.6);
end
ylabel('\theta_1 [deg]'); title('Pendulum Angle \theta_1 (Nonlinear Simscape, \theta_{1,0} = 4.58^\circ)');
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