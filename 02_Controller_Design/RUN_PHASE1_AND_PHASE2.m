%% MASTER EXECUTION SCRIPT: Furuta Pendulum - Phase 1 & Phase 2
% Faculty of Engineering, Ain Shams University - Mechatronics Department
% MCT411 / MCT413s / MCT414 - Fall 2026
clear; clc; close all;

% 1) Clean portable path setup (avoids backup folder shadowing)
rootDir = fileparts(mfilename('fullpath'));
if isempty(rootDir), rootDir = pwd; end
cd(rootDir);

addpath(fullfile(rootDir, '01_Modeling_and_ID'), ...
        fullfile(rootDir, '02_Controller_Design'), ...
        fullfile(rootDir, '03_Simulink_Models'));

figDir = fullfile(rootDir, '04_Figures');
if ~exist(figDir, 'dir'), mkdir(figDir); end

fprintf('=================================================================\n');
fprintf('  FURUTA PENDULUM PROJECT - PHASE 1 & PHASE 2 MASTER RUNNER\n');
fprintf('=================================================================\n\n');

%% 2) Load Phase 1 Parameters & Regenerate Upright Linear Model
furuta_params;
load('motor_physical_params.mat');
furuta_linearize_upright;              % Contains 'clear' inside
figDir = fullfile(pwd, '04_Figures');  % Re-define after clear
if ~exist(figDir, 'dir'), mkdir(figDir); end
load('furuta_controllers_phase2.mat');
%% 3) PART 1: Open-Loop Stability (Upright vs Downward Equilibrium)
A_down = A_up;
A_down(4,2) = -A_up(4,2);
A_down(3,4) = -A_up(3,4);
A_down(4,3) = -A_up(4,3);

fprintf('--- [Phase 2] Open-Loop Eigenvalues ---\n');
fprintf('Upright  (theta1 = 0)  :\n'); disp(eig(A_up).');
fprintf('Downward (theta1 = pi) :\n'); disp(eig(A_down).');

fprintf('Controllability Rank : %d / 4\n', rank(ctrb(A_up, B_up)));
fprintf('Observability Rank   : %d / 4\n\n', rank(obsv(A_up, eye(4))));

%% 4) PART 2: Dual-Loop PD/PID Stability Margins
sys_L_pid = ss(A_up, B_up, K_pid, 0);
[Gm, Pm, Wcg, Wcp] = margin(sys_L_pid);
Gm_dB = 20*log10(Gm);

fprintf('--- [Phase 2] Dual-Loop PD/PID Stability Margins ---\n');
fprintf('Gain Margin  : %.2f dB (at Wcg = %.2f rad/s)\n', Gm_dB, Wcg);
fprintf('Phase Margin : %.2f deg (at Wcp = %.2f rad/s)\n\n', Pm, Wcp);

f1 = figure('Name', 'PID Loop Gain and Phase Margins');
margin(sys_L_pid); grid on;
title('Open-Loop Frequency Response L(s) for Dual-Loop PD/PID');
exportgraphics(f1, fullfile(figDir, 'fig_pid_margins.png'), 'Resolution', 300);

%% 5) PART 3: Nonlinear Simscape 3-Way Benchmark (theta1_0 = 0.08 rad)
init_safe = sprintf(['if exist(''theta1_0'',''var''), th1_keep = theta1_0; end\n' ...
    'furuta_params;\n' ...
    'if exist(''th1_keep'',''var''), theta1_0 = th1_keep; clear th1_keep; end\n' ...
    'load(''motor_physical_params.mat'');\n' ...
    'load(''furuta_controllers_phase2.mat'');\n' ...
    'if ~exist(''K_active'',''var''), K_active = K_pp .* [1,-1,1,-1]; end']);
load_system('furuta_closedloop_simscape');
set_param('furuta_closedloop_simscape', 'InitFcn', init_safe);
save_system('furuta_closedloop_simscape');

theta1_0  = 0.08;             % 4.58 deg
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

    fprintf('Running Nonlinear Simscape for: %s ...\n', name);
    out = sim('furuta_closedloop_simscape', 'StopTime', '3.0');

    x_ts = out.sim_x;
    t    = x_ts.Time;
    x    = squeeze(x_ts.Data);
    if size(x, 1) == 4 && size(x, 2) ~= 4, x = x.'; end

    u_ts = out.outsim_u;
    t_u  = u_ts.Time;
    u    = squeeze(u_ts.Data);

    th0_rad = x(:,1); th1_rad = x(:,2);
    th0_deg = rad2deg(th0_rad); th1_deg = rad2deg(th1_rad);

    idx_out = find(abs(th1_deg) > 0.2, 1, 'last');
    if isempty(idx_out), ts_val = 0; else, ts_val = t(idx_out); end

    results(i).name    = name;
    results(i).t       = t;
    results(i).th0_deg = th0_deg;
    results(i).th1_deg = th1_deg;
    results(i).t_u     = t_u;
    results(i).u       = u;
    results(i).ts      = ts_val;
    results(i).min_th1 = min(th1_deg);
    results(i).max_th0 = max(abs(th0_deg));
    results(i).iae     = trapz(t, abs(th1_rad));
    results(i).ise     = trapz(t, th1_rad.^2);
    results(i).itae    = trapz(t, t .* abs(th1_rad));
    results(i).peak_u  = max(abs(u));
    results(i).rms_u   = sqrt(trapz(t_u, u.^2) / (t_u(end) - t_u(1)));
end

fprintf('\n--- [Phase 2] Nonlinear Simscape Benchmark (theta1_0 = 0.08 rad / 4.58 deg) ---\n');
fprintf('%-17s | %6s | %10s | %9s | %7s | %7s | %7s | %7s | %6s\n', ...
    'Controller', 'Ts[s]', 'Undershoot', 'Max|th0|', 'IAE', 'ISE', 'ITAE', 'Peak|V|', 'RMS|V|');
fprintf('%s\n', repmat('-', 1, 96));
for i = 1:numel(results)
    fprintf('%-17s | %6.3f | %7.2f deg | %6.2f deg | %7.4f | %7.5f | %7.4f | %6.2f V | %5.2f V\n', ...
        results(i).name, results(i).ts, results(i).min_th1, results(i).max_th0, ...
        results(i).iae, results(i).ise, results(i).itae, results(i).peak_u, results(i).rms_u);
end

styles = {'-', '--', ':'};
f2 = figure('Name', 'Phase 2 Nonlinear Simscape Comparison (0.08 rad)');
subplot(3,1,1); hold on; grid on;
for i = 1:numel(results), plot(results(i).t, results(i).th1_deg, styles{i}, 'LineWidth', 1.6); end
ylabel('\theta_1 [deg]'); title('Pendulum Angle \theta_1 (Nonlinear Simscape, \theta_{1,0} = 4.58^\circ)');
legend({results.name}, 'Location', 'best');

subplot(3,1,2); hold on; grid on;
for i = 1:numel(results), plot(results(i).t, results(i).th0_deg, styles{i}, 'LineWidth', 1.6); end
ylabel('\theta_0 [deg]'); title('Arm Angle \theta_0');

subplot(3,1,3); hold on; grid on;
for i = 1:numel(results), plot(results(i).t_u, results(i).u, styles{i}, 'LineWidth', 1.6); end
xlabel('Time [s]'); ylabel('V_{cmd} [V]'); title('Control Effort V_{cmd} (Saturated \pm12 V)');
exportgraphics(f2, fullfile(figDir, 'fig_nonlinear_comparison.png'), 'Resolution', 300);
open_system('furuta_closedloop_simscape');
fprintf('\nDone! Figures saved in: %s\n', figDir);