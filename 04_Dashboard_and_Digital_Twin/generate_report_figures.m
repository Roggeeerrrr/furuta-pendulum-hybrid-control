%% GENERATE_REPORT_FIGURES
% Generates all 300-DPI publication-grade figures and prints the exact
% Rubric Section 4.7 quantitative comparison tables for your Technical Report.
%
% Outputs saved to: C:\furuta_simscape\05_Final_Delivery\Report_Figures\
%   1) fig1_pole_map.png              - Open-loop & Closed-loop Pole Locations
%   2) fig2_sim_3way_benchmark.png    - Nonlinear Simscape PID vs PP vs LQR (with disturbance metrics)
%   3) fig3_hybrid_swingup_sim.png    - Hybrid Stateflow Swing-Up -> Stabilization Simscape Run
%   4) fig4_sim_vs_hardware.png       - Overlaid Simulation vs. Real Hardware (auto-built when HIL logs exist!)
%
% Usage:
%   cd('C:\furuta_simscape');
%   run('05_Final_Delivery\generate_report_figures.m');

clear; clc; close all;

rootDir = 'C:\furuta_simscape';
if ~exist(rootDir, 'dir')
    rootDir = fileparts(fileparts(mfilename('fullpath')));
end
cd(rootDir);

outDir = fullfile(rootDir, '05_Final_Delivery');
figDir = fullfile(outDir, 'Report_Figures');
logDir = fullfile(outDir, 'Logs');
if ~exist(figDir, 'dir'), mkdir(figDir); end

addpath(fullfile(rootDir, '01_Modeling_and_ID'), ...
        fullfile(rootDir, '02_Controller_Design'), ...
        fullfile(rootDir, '03_Simulink_Models'), ...
        outDir);

%% 1) Load Verified Parameters & Controllers
furuta_params;
load(fullfile(rootDir, '01_Modeling_and_ID', 'motor_physical_params.mat'));
load(fullfile(rootDir, '02_Controller_Design', 'furuta_linear_plant.mat'));
load(fullfile(rootDir, '02_Controller_Design', 'furuta_controllers_phase2.mat'));

A_down = A_up;
A_down(4,2) = -A_up(4,2);
A_down(3,4) = -A_up(3,4);
A_down(4,3) = -A_up(4,3);

eig_up   = eig(A_up);
eig_down = eig(A_down);
eig_pid  = eig(A_up - B_up*K_pid);
eig_pp   = eig(A_up - B_up*K_pp);
eig_lqr  = eig(A_up - B_up*K_lqr);

%% 2) FIGURE 1: Open-Loop vs Closed-Loop Pole Map
f1 = figure('Color', 'w', 'Position', [100 100 920 460]);
subplot(1,2,1); hold on; grid on;
xline(0, 'k--', 'LineWidth', 1.0); yline(0, 'k:', 'LineWidth', 0.8);
plot(real(eig_up),   imag(eig_up),   'rx', 'MarkerSize', 11, 'LineWidth', 2.2, 'DisplayName', 'Open-Loop Upright (\theta_1 = 0)');
plot(real(eig_down), imag(eig_down), 'bo', 'MarkerSize', 9,  'LineWidth', 1.8, 'DisplayName', 'Open-Loop Downward (\theta_1 = \pi)');
xlabel('Real Axis [rad/s]'); ylabel('Imaginary Axis [rad/s]');
title('Open-Loop Equilibrium Eigenvalues');
legend('Location', 'best');

subplot(1,2,2); hold on; grid on;
xline(0, 'k--', 'LineWidth', 1.0); yline(0, 'k:', 'LineWidth', 0.8);
plot(real(eig_pid), imag(eig_pid), 'bs', 'MarkerSize', 9,  'LineWidth', 2.0, 'DisplayName', 'Dual-Loop PD/PID');
plot(real(eig_pp),  imag(eig_pp),  'r^', 'MarkerSize', 9,  'LineWidth', 2.0, 'DisplayName', 'Pole Placement');
plot(real(eig_lqr), imag(eig_lqr), 'kd', 'MarkerSize', 9,  'LineWidth', 2.0, 'DisplayName', 'LQR (zoomed to [-35, 5])');
xlim([-35 5]); ylim([-10 10]);
xlabel('Real Axis [rad/s]'); ylabel('Imaginary Axis [rad/s]');
title('Closed-Loop Pole Locations (All in LHP)');
legend('Location', 'best');

exportgraphics(f1, fullfile(figDir, 'fig1_pole_map.png'), 'Resolution', 300);

%% 3) FIGURE 2: 3-Way Nonlinear Simscape Benchmark (Full Section 4.7 Metrics)
theta1_0  = 0.08; % 4.58 deg initial disturbance
sign_corr = [1, -1, 1, -1];
controllers = {
    'Dual-Loop PD/PID', K_pid .* sign_corr;
    'Pole Placement',   K_pp  .* sign_corr;
    'LQR',              K_lqr .* sign_corr
};

res = struct();
for i = 1:3
    K_active = controllers{i, 2};
    assignin('base', 'K_active', K_active);
    assignin('base', 'theta1_0', theta1_0);
    out = sim('furuta_closedloop_simscape', 'StopTime', '3.0');

    t = out.sim_x.Time;
    X = squeeze(out.sim_x.Data);
    if size(X, 2) ~= 4, X = X.'; end
    t_u = out.outsim_u.Time;
    u   = squeeze(out.outsim_u.Data);

    th0_deg = rad2deg(X(:,1));
    th1_deg = rad2deg(X(:,2));
    th1_rad = X(:,2);

    % Rise time (90% -> 10% of initial tilt), Peak undershoot & Peak time, Settling time (|th1| <= 0.2 deg)
    idx_90 = find(th1_deg <= 0.9 * th1_deg(1), 1, 'first');
    idx_10 = find(th1_deg <= 0.1 * th1_deg(1), 1, 'first');
    if ~isempty(idx_90) && ~isempty(idx_10), tr = t(idx_10) - t(idx_90); else, tr = NaN; end

    [min_th1, idx_pk] = min(th1_deg);
    tp = t(idx_pk);
    os_pct = abs(min_th1) / abs(th1_deg(1)) * 100;

    idx_ts = find(abs(th1_deg) > 0.2, 1, 'last');
    if isempty(idx_ts), ts = 0; else, ts = t(idx_ts); end

    res(i).name    = controllers{i,1};
    res(i).t       = t;
    res(i).th0_deg = th0_deg;
    res(i).th1_deg = th1_deg;
    res(i).t_u     = t_u;
    res(i).u       = u;
    res(i).tr      = tr;
    res(i).tp      = tp;
    res(i).ts      = ts;
    res(i).os_pct  = os_pct;
    res(i).ss_th1  = abs(th1_deg(end));
    res(i).ss_th0  = abs(th0_deg(end));
    res(i).max_th0 = max(abs(th0_deg));
    res(i).iae     = trapz(t, abs(th1_rad));
    res(i).ise     = trapz(t, th1_rad.^2);
    res(i).itae    = trapz(t, t .* abs(th1_rad));
    res(i).peak_u  = max(abs(u));
    res(i).rms_u   = sqrt(trapz(t_u, u.^2) / (t_u(end) - t_u(1)));
end

fprintf('\n=== COMPLETE SECTION 4.7 SIMULATION BENCHMARK TABLE (theta1_0 = 4.58 deg) ===\n');
fprintf('%-16s | %5s | %5s | %5s | %6s | %6s | %6s | %6s | %7s | %6s | %6s | %5s\n', ...
    'Controller','Tr[s]','Tp[s]','Ts[s]','OS[%]','SS_th1','Maxth0','IAE','ISE','ITAE','Pk|V|','RMS|V|');
fprintf('%s\n', repmat('-', 1, 108));
for i = 1:3
    fprintf('%-16s | %5.3f | %5.3f | %5.3f | %5.1f%% | %5.3f | %5.2f | %6.4f | %7.5f | %6.4f | %5.2f | %5.2f\n', ...
        res(i).name, res(i).tr, res(i).tp, res(i).ts, res(i).os_pct, ...
        res(i).ss_th1, res(i).max_th0, res(i).iae, res(i).ise, res(i).itae, res(i).peak_u, res(i).rms_u);
end

f2 = figure('Color', 'w', 'Position', [100 100 900 640]);
styles = {'-', '--', ':'};
subplot(3,1,1); hold on; grid on;
for i = 1:3, plot(res(i).t, res(i).th1_deg, styles{i}, 'LineWidth', 1.7); end
ylabel('\theta_1 [deg]'); title('Nonlinear Simscape Stabilization Comparison (\theta_{1,0} = 4.58^\circ)');
legend({res.name}, 'Location', 'best');

subplot(3,1,2); hold on; grid on;
for i = 1:3, plot(res(i).t, res(i).th0_deg, styles{i}, 'LineWidth', 1.7); end
ylabel('\theta_0 [deg]'); title('Arm Angle \theta_0');

subplot(3,1,3); hold on; grid on;
for i = 1:3, plot(res(i).t_u, res(i).u, styles{i}, 'LineWidth', 1.7); end
xlabel('Time [s]'); ylabel('V_{cmd} [V]'); title('Control Signal u (Saturated \pm12 V)');
exportgraphics(f2, fullfile(figDir, 'fig2_sim_3way_benchmark.png'), 'Resolution', 300);

%% 4) FIGURE 3: Hybrid Swing-Up -> Stabilization Simulation (furuta_sim_final)
simSlx = fullfile(outDir, 'furuta_sim_final.slx');
if exist(simSlx, 'file')
    load_system(simSlx);
    set_param('furuta_sim_final', 'EnablePacing', 'off');
    set_param('furuta_sim_final/CTRL_SELECT', 'Value', '1'); % LQR
    outH = sim('furuta_sim_final', 'StopTime', '8.0');
    if any(strcmp(outH.who, 'sim_telemetry'))
        st = outH.get('sim_telemetry');
        tH = st.time;
        dH = st.signals.values;
        f3 = figure('Color', 'w', 'Position', [100 100 920 720]);
        subplot(4,1,1); plot(tH, rad2deg(dH(:,2)), 'r-', 'LineWidth', 1.6); grid on;
        yline(14.3, '--k'); yline(-14.3, '--k'); ylabel('\theta_1 [deg]');
        title('Hybrid Stateflow Swing-Up \rightarrow LQR Stabilization (Simscape Multibody)');
        subplot(4,1,2); plot(tH, rad2deg(dH(:,1)), 'b-', 'LineWidth', 1.6); grid on;
        ylabel('\theta_0 [deg]');
        subplot(4,1,3); plot(tH, dH(:,5), 'Color', [0 0.55 0.25], 'LineWidth', 1.5); grid on;
        ylabel('u [V]');
        subplot(4,1,4); stairs(tH, dH(:,6), 'k-', 'LineWidth', 1.8); grid on;
        yticks([1 2 3]); yticklabels({'SWING\_UP','STABILIZE','SAFE\_STOP'});
        ylim([0.5 3.5]); xlabel('Time [s]'); ylabel('State');
        exportgraphics(f3, fullfile(figDir, 'fig3_hybrid_swingup_sim.png'), 'Resolution', 300);
        fprintf('[OK] Saved Hybrid Swing-Up figure: fig3_hybrid_swingup_sim.png\n');
    end
end

%% 5) FIGURE 4: Overlaid Simulation vs. Hardware Comparison (Auto-generated from Logs!)
hilFiles = dir(fullfile(logDir, 'furuta_hil_*.mat'));
if ~isempty(hilFiles)
    % Pick newest HIL log
    [~, idxNew] = max([hilFiles.datenum]);
    hilPath = fullfile(logDir, hilFiles(idxNew).name);
    L = load(hilPath);
    hw = L.log;

    % Align stabilization start time t = 0
    iStab = find(hw.mode == 2, 1, 'first');
    if isempty(iStab), iStab = 1; end
    t_hw   = hw.t(iStab:end) - hw.t(iStab);
    th1_hw = rad2deg(hw.th1(iStab:end));
    th0_hw = rad2deg(hw.th0(iStab:end));
    u_hw   = hw.u(iStab:end);

    f4 = figure('Color', 'w', 'Position', [100 100 920 680]);
    subplot(3,1,1); hold on; grid on;
    plot(res(3).t, res(3).th1_deg, 'b--', 'LineWidth', 1.6, 'DisplayName', 'Simscape Simulation (LQR)');
    plot(t_hw, th1_hw, 'r-', 'LineWidth', 1.6, 'DisplayName', sprintf('Real Hardware HIL (%s)', hw.controller));
    ylabel('\theta_1 [deg]'); title('Simulation vs. Experimental Hardware Comparison');
    legend('Location', 'best'); xlim([0 min(5, max(t_hw))]);

    subplot(3,1,2); hold on; grid on;
    plot(res(3).t, res(3).th0_deg, 'b--', 'LineWidth', 1.6);
    plot(t_hw, th0_hw, 'r-', 'LineWidth', 1.6);
    ylabel('\theta_0 [deg]'); xlim([0 min(5, max(t_hw))]);

    subplot(3,1,3); hold on; grid on;
    plot(res(3).t_u, res(3).u, 'b--', 'LineWidth', 1.6);
    plot(t_hw, u_hw, 'r-', 'LineWidth', 1.6);
    xlabel('Time Since Capture [s]'); ylabel('u (V_{cmd}) [V]'); xlim([0 min(5, max(t_hw))]);

    exportgraphics(f4, fullfile(figDir, 'fig4_sim_vs_hardware.png'), 'Resolution', 300);
    fprintf('[OK] Saved Simulation vs. Hardware figure from %s!\n', hilFiles(idxNew).name);
else
    fprintf('[INFO] No HIL logs found in %s yet.\n', logDir);
    fprintf('       Run FurutaDashboardApp on real hardware, click "Save Log & Metrics", then re-run this script to generate fig4_sim_vs_hardware.png!\n');
end

fprintf('\nAll generated figures saved in: %s\n', figDir);
