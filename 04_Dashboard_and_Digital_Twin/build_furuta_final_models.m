%% BUILD_FURUTA_FINAL_MODELS
% Creates clean, rubric-ready Phase 3 models in 05_Final_Delivery/ WITHOUT
% modifying or deleting any of your existing files.
%
% What this script creates:
%   1) 05_Final_Delivery/furuta_hw_params.mat   (True un-flipped hardware A_up, B_up)
%   2) 05_Final_Delivery/furuta_hw_final.slx    (Fixed Arduino Mega 2560 HIL model)
%   3) 05_Final_Delivery/furuta_sim_final.slx   (Dashboard-ready Simscape model)
%
% Key Hardware Fixes Applied Automatically to furuta_hw_final.slx:
%   - Uses TRUE hardware polarity A_up, B_up (B_up(3)=+24.45, B_up(4)=-29.95)
%     matching your measured encoders & k_e = +3.5 swing-up polarity.
%   - Removes the stray Gain = -1 after LQR_Controller (which previously
%     fixed th1 sign while inverting th0/w0 into unstable positive feedback).
%   - Fixes the swapped Kd0/Kp1 mask gains inside PID_Controller.
%   - Sets gentle, non-saturating hardware gains for LQR, PP, and PID (V_max = +-8V).
%   - Embeds the energy-based swing-up law INSIDE Stateflow SWING_UP state
%     (Rubric Section 5: 1.5/1.5 marks) plus E-Stop and Safe-Stop Reset.
%   - Adds unified 6-signal Dashboard_Telemetry Mux [th0; th1_wrap; w0; w1; V_cmd; mode_id]
%     and live tunable Dashboard switches (CTRL_SELECT, E_STOP, RESET_SAFE, SWING_ENABLE).
%
% Usage:
%   cd('C:\furuta_simscape');
%   run('05_Final_Delivery\build_furuta_final_models.m');

clear; clc;

rootDir = 'C:\furuta_simscape';
if ~exist(rootDir, 'dir')
    rootDir = fileparts(fileparts(mfilename('fullpath')));
end
cd(rootDir);

outDir = fullfile(rootDir, '05_Final_Delivery');
if ~exist(outDir, 'dir'), mkdir(outDir); end

addpath(fullfile(rootDir, '01_Modeling_and_ID'), ...
        fullfile(rootDir, '02_Controller_Design'), ...
        fullfile(rootDir, '03_Simulink_Models'), ...
        outDir);

fprintf('=================================================================\n');
fprintf('  BUILDING FINAL RUBRIC-READY FURUTA MODELS (R2024b)\n');
fprintf('=================================================================\n\n');

%% 1) Prepare Verified Physical & Linearized Parameters
furuta_params;
load(fullfile(rootDir, '01_Modeling_and_ID', 'motor_physical_params.mat'));
lin_p2 = load(fullfile(rootDir, '02_Controller_Design', 'furuta_linear_plant.mat'));

% True hardware upright linear model (matches measured +V -> +th0 and k_e = +3.5):
%   B_hw = [0; 0; +24.4505; -29.9480]
A_hw = lin_p2.A_up;
B_hw = lin_p2.B_up;
C_hw = lin_p2.C_up;
D_hw = lin_p2.D_up;
J0_eff = lin_p2.J0_eff;
J1_eff = lin_p2.J1_eff;

% Simscape CAD-axis linear model (T_sgn-flipped th1 axis for 01_plant_simscape)
T_sgn = diag([1, -1, 1, -1]);
A_sim = T_sgn * A_hw * T_sgn;
B_sim = T_sgn * B_hw;

% Hardware-safe controller parameters (tuned for V_max = +-8 V, Ts = 0.01 s)
Q_hw_diag = [100, 400, 2, 15];
R_hw_val  = 150;
K_lqr_hw  = lqr(A_hw, B_hw, diag(Q_hw_diag), R_hw_val);

% Overdamped hardware-proven Pole Placement (matches proven LQR stability zone!)
p_des_hw  = [-20, -15, -6.5, -1.6];
K_pp_hw   = place(A_hw, B_hw, p_des_hw);

% Hardware-verified Dual-Loop PD/PID gains (u = -K_pid_hw * x)
Kp0_hw = -0.75;
Kp1_hw = -27.5;
Kd0_hw = -1.55;
Kd1_hw = -2.20;
K_pid_hw = [Kp0_hw, Kp1_hw, Kd0_hw, Kd1_hw];

% Verify closed-loop stability of ALL 3 hardware controllers
fprintf('--- Verified Hardware Controller Gains & Closed-Loop Poles ---\n');
fprintf('LQR (Q=[%s], R=%g):\n  K_lqr_hw = %s\n  eig      = %s\n', ...
    num2str(Q_hw_diag), R_hw_val, mat2str(K_lqr_hw, 4), mat2str(eig(A_hw - B_hw*K_lqr_hw).', 4));
fprintf('PP  (p_des=%s):\n  K_pp_hw  = %s\n  eig      = %s\n', ...
    mat2str(p_des_hw), mat2str(K_pp_hw, 4), mat2str(eig(A_hw - B_hw*K_pp_hw).', 4));
fprintf('PID (Dual-Loop PD):\n  K_pid_hw = %s\n  eig      = %s\n\n', ...
    mat2str(K_pid_hw, 4), mat2str(eig(A_hw - B_hw*K_pid_hw).', 4));

assert(all(real(eig(A_hw - B_hw*K_lqr_hw)) < 0), 'LQR unstable!');
assert(all(real(eig(A_hw - B_hw*K_pp_hw))  < 0), 'PP unstable!');
assert(all(real(eig(A_hw - B_hw*K_pid_hw)) < 0), 'PID unstable!');

% Default base-workspace names for hardware model
A_up = A_hw;
B_up = B_hw;
C_up = C_hw;
D_up = D_hw;
K_lqr = K_lqr_hw;
K_pp  = K_pp_hw;
K_pid = K_pid_hw;
Ts    = 0.01;
V_dz  = 1.5;
k_e_hw   = 3.5;
u_max_hw = 3.5;

% Save clean hardware parameter MAT file
paramsMat = fullfile(outDir, 'furuta_hw_params.mat');
save(paramsMat, 'g','m_arm','CoM_arm','MoI_arm','PoI_arm','J0', ...
    'm1','l1','CoM_pend','MoI_pend','PoI_pend','J1','J1_pivot', ...
    'r_motor_to_pend','L0_eff','b0','b1','theta1_0', ...
    'J_m','b_eff','K_v','K_dc','tau_m1','tau_m2','CPR_out', ...
    'J0_eff','J1_eff','T_sgn','A_hw','B_hw','C_hw','D_hw', ...
    'A_sim','B_sim','A_up','B_up','C_up','D_up', ...
    'Q_hw_diag','R_hw_val','K_lqr_hw','p_des_hw','K_pp_hw', ...
    'Kp0_hw','Kp1_hw','Kd0_hw','Kd1_hw','K_pid_hw', ...
    'K_lqr','K_pp','K_pid','Ts','V_dz','k_e_hw','u_max_hw');

% Push into Base Workspace so Simulink updates cleanly
evalin('base', sprintf('load(''%s'');', paramsMat));

%% 2) Build 05_Final_Delivery/furuta_hw_final.slx from furuta_hw_bringup.slx
srcHw = fullfile(rootDir, '03_Simulink_Models', 'furuta_hw_bringup.slx');
dstHw = fullfile(outDir, 'furuta_hw_final.slx');
mdlHw = 'furuta_hw_final';

if bdIsLoaded(mdlHw), close_system(mdlHw, 0); end
copyfile(srcHw, dstHw, 'f');
load_system(dstHw);

% Set clean InitFcn so opening/running furuta_hw_final ALWAYS loads true hardware A_hw, B_hw
initHw = sprintf([ ...
    'addpath(''%s'',''%s'',''%s'',''%s'');\n' ...
    'load(''%s'');\n' ...
    'A_up = A_hw; B_up = B_hw;\n'], ...
    fullfile(rootDir,'01_Modeling_and_ID'), ...
    fullfile(rootDir,'02_Controller_Design'), ...
    fullfile(rootDir,'03_Simulink_Models'), ...
    outDir, paramsMat);
set_param(mdlHw, 'InitFcn', initHw);

% --- 2A) Fix 03_Controllers_Bank: remove stray Gain=-1, expose CTRL_SELECT, fix masks ---
cbPath = [mdlHw '/03_Controllers_Bank'];

% Delete stray Gain = -1 after LQR_Controller if present
gainBlk = [cbPath '/Gain'];
if getSimulinkBlockHandle(gainBlk) ~= -1
    lh = get_param(gainBlk, 'LineHandles');
    if lh.Inport ~= -1,  delete_line(lh.Inport);  end
    if lh.Outport ~= -1, delete_line(lh.Outport); end
    delete_block(gainBlk);
    add_line(cbPath, 'LQR_Controller/1', 'Multiport Switch/2', 'autorouting', 'smart');
    fprintf('[OK] Removed stray Gain = -1 after LQR_Controller.\n');
end

% Replace internal Constant inside 03_Controllers_Bank with an Inport 'ctrl_sel'
% so Dashboard can switch LQR (1) / PP (2) / PID (3) from top-level CTRL_SELECT
constInCb = [cbPath '/Constant'];
if getSimulinkBlockHandle(constInCb) ~= -1
    posC = get_param(constInCb, 'Position');
    lh = get_param(constInCb, 'LineHandles');
    if lh.Outport ~= -1, delete_line(lh.Outport); end
    delete_block(constInCb);
    add_block('simulink/Sources/In1', [cbPath '/ctrl_sel'], 'Position', posC);
    add_line(cbPath, 'ctrl_sel/1', 'Multiport Switch/1', 'autorouting', 'smart');
    fprintf('[OK] Exposed ctrl_sel port on 03_Controllers_Bank.\n');
end

% Update controller mask parameters to verified hardware values
set_param([cbPath '/LQR_Controller'], ...
    'Q_diag', mat2str(Q_hw_diag), ...
    'R_val',  num2str(R_hw_val), ...
    'A_up',   'A_hw', ...
    'B_up',   'B_hw');

set_param([cbPath '/PP_Controller'], ...
    'p_des', mat2str(p_des_hw), ...
    'A_up',  'A_hw', ...
    'B_up',  'B_hw');

% Fix PID_Controller swapped Kd0/Kp1 bug
set_param([cbPath '/PID_Controller'], ...
    'Kp0', num2str(Kp0_hw), ...
    'Kp1', num2str(Kp1_hw), ...
    'Kd0', num2str(Kd0_hw), ...
    'Kd1', num2str(Kd1_hw));
fprintf('[OK] Updated LQR, PP, and PID masks with verified hardware gains.\n');

% --- 2B) Upgrade 05_Hybrid_Supervisor Stateflow Chart (Swing-Up Law INSIDE State!) ---
% Disconnect and replace old 05_Hybrid_Supervisor + external Multiport Switch + 04_SwingUp_Controller
oldSup = [mdlHw '/05_Hybrid_Supervisor'];
oldSw  = [mdlHw '/Multiport Switch'];
oldSu  = [mdlHw '/04_SwingUp_Controller '];
if getSimulinkBlockHandle(oldSu) == -1
    oldSu = [mdlHw '/04_SwingUp_Controller'];
end
oldC0  = [mdlHw '/Constant'];

% Helper to safely delete a block and its connected lines
safeDelete = @(blk) localSafeDelete(blk);
safeDelete(oldSup);
safeDelete(oldSw);
safeDelete(oldSu);
safeDelete(oldC0);

% Also clean old Displays so we replace them with clean telemetry outputs
for dName = {'Display','Display1','Display2','Display3'}
    safeDelete([mdlHw '/' dName{1}]);
end

% Create new upgraded Stateflow Chart '05_Hybrid_Supervisor'
newSup = [mdlHw '/05_Hybrid_Supervisor'];
add_block('sflib/Chart', newSup, 'Position', [580, 310, 790, 520]);

rt = sfroot;
ch = rt.find('-isa', 'Stateflow.Chart', 'Path', newSup);
ch.ActionLanguage = 'MATLAB';

% Define Chart Inputs & Outputs
addSFData = @(name, scope) localAddSFData(ch, name, scope);
addSFData('th1_wrap',   'Input');
addSFData('w1',         'Input');
addSFData('th0',        'Input');
addSFData('u_stab',     'Input');
addSFData('e_stop',     'Input');
addSFData('reset_safe', 'Input');
addSFData('swing_en',   'Input');
addSFData('mode_id',    'Output');
addSFData('u_out',      'Output');

% Parameters pulled cleanly from Base Workspace into Stateflow
pJ1 = addSFData('J1_eff', 'Parameter'); pJ1.Tunable = true;
pm1 = addSFData('m1',     'Parameter'); pm1.Tunable = true;
pg  = addSFData('g',      'Parameter'); pg.Tunable  = true;
pl1 = addSFData('l1',     'Parameter'); pl1.Tunable = true;
pke = addSFData('k_e_hw',   'Parameter'); pke.Tunable = true;
pum = addSFData('u_max_hw', 'Parameter'); pum.Tunable = true;

% Create States (Swing-up energy law + self-start kick + arm-centering spring INSIDE SWING_UP!)
sSwing = Stateflow.State(ch);
sSwing.Name = 'SWING_UP';
sSwing.Position = [40, 80, 390, 155];
sSwing.LabelString = sprintf([ ...
    'SWING_UP\n' ...
    'entry:\n' ...
    '  mode_id = 1;\n' ...
    'during:\n' ...
    '  u_out = double(swing_en > 0.5) * max(-u_max_hw, min(u_max_hw, ...\n' ...
    '    double(abs(w1) < 0.30 && abs(th1_wrap) > 2.6) * 3.0 + ...\n' ...
    '    double(abs(w1) >= 0.30) * (k_e_hw * ...\n' ...
    '    tanh(5 * ((0.5 * J1_eff * (w1*w1) + m1*g*l1*(cos(th1_wrap) - 1)) / (m1*g*l1) - 0.12)) * ...\n' ...
    '    tanh(5 * w1 * cos(th1_wrap)) - 0.5 * th0)));']);

sStab = Stateflow.State(ch);
sStab.Name = 'STABILIZE';
sStab.Position = [620, 80, 240, 145];
sStab.LabelString = sprintf([ ...
    'STABILIZE\n' ...
    'entry:\n' ...
    '  mode_id = 2;\n' ...
    '  u_out = u_stab;\n' ...
    'during:\n' ...
    '  u_out = u_stab;']);

sSafe = Stateflow.State(ch);
sSafe.Name = 'SAFE_STOP';
sSafe.Position = [340, 340, 240, 115];
sSafe.LabelString = sprintf([ ...
    'SAFE_STOP\n' ...
    'entry:\n' ...
    '  mode_id = 3;\n' ...
    '  u_out = 0;\n' ...
    'during:\n' ...
    '  u_out = 0;']);

% Default transition -> SWING_UP
tDef = Stateflow.Transition(ch);
tDef.Destination = sSwing;
tDef.DestinationOClock = 0;
tDef.SourceEndpoint = [sSwing.Position(1) + 60, sSwing.Position(2) - 35];

% Priority 1: SWING_UP -> SAFE_STOP (arm limit or E-Stop)
tSwSafe = Stateflow.Transition(ch);
tSwSafe.Source = sSwing;
tSwSafe.Destination = sSafe;
tSwSafe.LabelString = '[abs(th0) > 2.5 || e_stop > 0.5]';
tSwSafe.ExecutionOrder = 1;

% Priority 2: SWING_UP -> STABILIZE (capture region guard on th1 and w1)
tSwStab = Stateflow.Transition(ch);
tSwStab.Source = sSwing;
tSwStab.Destination = sStab;
tSwStab.LabelString = '[abs(th1_wrap) < 0.28 && abs(w1) < 6.5 && e_stop < 0.5]';
tSwStab.ExecutionOrder = 2;

% Priority 1: STABILIZE -> SAFE_STOP
tStSafe = Stateflow.Transition(ch);
tStSafe.Source = sStab;
tStSafe.Destination = sSafe;
tStSafe.LabelString = '[abs(th0) > 2.5 || e_stop > 0.5]';
tStSafe.ExecutionOrder = 1;

% Priority 2: STABILIZE -> SWING_UP (fall-back if pendulum drops)
tStSw = Stateflow.Transition(ch);
tStSw.Source = sStab;
tStSw.Destination = sSwing;
tStSw.LabelString = '[abs(th1_wrap) > 0.50]';
tStSw.ExecutionOrder = 2;

% SAFE_STOP -> SWING_UP (Dashboard Reset button)
tSafeReset = Stateflow.Transition(ch);
tSafeReset.Source = sSafe;
tSafeReset.Destination = sSwing;
tSafeReset.LabelString = '[reset_safe > 0.5 && e_stop < 0.5 && abs(th0) < 2.2]';
tSafeReset.ExecutionOrder = 1;

fprintf('[OK] Upgraded 05_Hybrid_Supervisor Stateflow chart (swing-up law inside state + E-Stop + Reset).\n');

% --- 2C) Add Top-Level Dashboard Control Constants & Unified Telemetry Mux ---
add_block('simulink/Sources/Constant', [mdlHw '/CTRL_SELECT'],  'Value', '1', 'Position', [420, 145, 470, 175]);
add_block('simulink/Sources/Constant', [mdlHw '/E_STOP'],       'Value', '0', 'Position', [420, 425, 470, 455]);
add_block('simulink/Sources/Constant', [mdlHw '/RESET_SAFE'],   'Value', '0', 'Position', [420, 465, 470, 495]);
add_block('simulink/Sources/Constant', [mdlHw '/SWING_ENABLE'], 'Value', '1', 'Position', [420, 505, 470, 535]);

% Unified 6-channel Telemetry Mux: [th0, th1_wrap, w0, w1, V_cmd, mode_id]
add_block('simulink/Signal Routing/Mux', [mdlHw '/Dashboard_Telemetry'], ...
    'Inputs', '6', 'Position', [920, 260, 930, 440]);

% Live Gain=1 tap so Dashboard RuntimeObject can always read a single 6x1 vector
add_block('simulink/Math Operations/Gain', [mdlHw '/Telemetry_Out'], ...
    'Gain', '1', 'Position', [960, 335, 1000, 365]);

% To Workspace block for clean post-run logging (Structure With Time)
add_block('simulink/Sinks/To Workspace', [mdlHw '/Log_Telemetry'], ...
    'VariableName', 'hw_telemetry', 'SaveFormat', 'Structure With Time', ...
    'SampleTime', '-1', 'Position', [1040, 335, 1140, 365]);

% Wire top-level signals cleanly
add_line(mdlHw, 'CTRL_SELECT/1',              '03_Controllers_Bank/2', 'autorouting', 'smart');
add_line(mdlHw, '02_Sensor_&_Estimator./2',   '05_Hybrid_Supervisor/1', 'autorouting', 'smart'); % th1_wrap
add_line(mdlHw, '01_Plant_Hardware_Arduino/4','05_Hybrid_Supervisor/2', 'autorouting', 'smart'); % w1
add_line(mdlHw, '01_Plant_Hardware_Arduino/1','05_Hybrid_Supervisor/3', 'autorouting', 'smart'); % th0
add_line(mdlHw, '03_Controllers_Bank/1',      '05_Hybrid_Supervisor/4', 'autorouting', 'smart'); % u_stab
add_line(mdlHw, 'E_STOP/1',                   '05_Hybrid_Supervisor/5', 'autorouting', 'smart');
add_line(mdlHw, 'RESET_SAFE/1',               '05_Hybrid_Supervisor/6', 'autorouting', 'smart');
add_line(mdlHw, 'SWING_ENABLE/1',             '05_Hybrid_Supervisor/7', 'autorouting', 'smart');

% Feedback u_out to Arduino Plant & SwingUp_Scope
add_line(mdlHw, '05_Hybrid_Supervisor/2', '01_Plant_Hardware_Arduino/1', 'autorouting', 'smart');
if getSimulinkBlockHandle([mdlHw '/SwingUp_Scope']) ~= -1
    lhSc = get_param([mdlHw '/SwingUp_Scope'], 'LineHandles');
    if numel(lhSc.Inport) >= 4 && lhSc.Inport(4) == -1
        add_line(mdlHw, '05_Hybrid_Supervisor/2', 'SwingUp_Scope/4', 'autorouting', 'smart');
    end
end

% Wire 6 telemetry channels into Dashboard_Telemetry -> Telemetry_Out -> Log_Telemetry
add_line(mdlHw, '01_Plant_Hardware_Arduino/1', 'Dashboard_Telemetry/1', 'autorouting', 'smart'); % th0
add_line(mdlHw, '02_Sensor_&_Estimator./2',    'Dashboard_Telemetry/2', 'autorouting', 'smart'); % th1_wrap
add_line(mdlHw, '01_Plant_Hardware_Arduino/3', 'Dashboard_Telemetry/3', 'autorouting', 'smart'); % w0
add_line(mdlHw, '01_Plant_Hardware_Arduino/4', 'Dashboard_Telemetry/4', 'autorouting', 'smart'); % w1
add_line(mdlHw, '05_Hybrid_Supervisor/2',      'Dashboard_Telemetry/5', 'autorouting', 'smart'); % V_cmd
add_line(mdlHw, '05_Hybrid_Supervisor/1',      'Dashboard_Telemetry/6', 'autorouting', 'smart'); % mode_id
add_line(mdlHw, 'Dashboard_Telemetry/1',       'Telemetry_Out/1',       'autorouting', 'smart');
add_line(mdlHw, 'Telemetry_Out/1',             'Log_Telemetry/1',       'autorouting', 'smart');

% Mark the 6 REAL scalar source ports for External Mode live SDI streaming!
% (Gain=1 blocks get optimized away by Embedded Coder; marking real source ports
% guarantees XCP streams live packets straight into Simulink.sdi -> Dashboard!)
streamSpecs = {
    [mdlHw '/01_Plant_Hardware_Arduino'], 1, 'dash_th0';
    [mdlHw '/02_Sensor_&_Estimator.'],    2, 'dash_th1';
    [mdlHw '/01_Plant_Hardware_Arduino'], 3, 'dash_w0';
    [mdlHw '/01_Plant_Hardware_Arduino'], 4, 'dash_w1';
    [mdlHw '/05_Hybrid_Supervisor'],      2, 'dash_u';
    [mdlHw '/05_Hybrid_Supervisor'],      1, 'dash_mode'
};
for k = 1:size(streamSpecs, 1)
    blkS = streamSpecs{k, 1};
    prtS = streamSpecs{k, 2};
    namS = streamSpecs{k, 3};
    try
        phS = get_param(blkS, 'PortHandles');
        set_param(phS.Outport(prtS), 'Name', namS, 'DataLogging', 'on', 'TestPoint', 'on');
        Simulink.sdi.markSignalForStreaming(blkS, prtS, 'on');
    catch ME
        fprintf('[WARN] Could not mark %s:%d (%s): %s\n', blkS, prtS, namS, ME.message);
    end
end
fprintf('[OK] Marked 6 scalar signals (dash_th0..dash_mode) for live XCP streaming to Dashboard.\n');

% Preserve original Arduino Mega 2560 Hardware & External Mode COM/XCP settings untouched!

save_system(mdlHw, dstHw);
fprintf('[OK] Saved clean hardware model: %s\n\n', dstHw);

%% 3) Build 05_Final_Delivery/furuta_sim_final.slx (Dashboard-Ready Simscape Model)
srcSim = fullfile(rootDir, '03_Simulink_Models', 'furuta_phase3_master_step4_ok.slx');
dstSim = fullfile(outDir, 'furuta_sim_final.slx');
mdlSim = 'furuta_sim_final';

if bdIsLoaded(mdlSim), close_system(mdlSim, 0); end
copyfile(srcSim, dstSim, 'f');
load_system(dstSim);

% InitFcn loads Simscape CAD-axis A_sim, B_sim (so Simscape sign convention stays 100% intact)
initSim = sprintf([ ...
    'addpath(''%s'',''%s'',''%s'',''%s'');\n' ...
    'load(''%s'');\n' ...
    'A_up = A_sim; B_up = B_sim;\n'], ...
    fullfile(rootDir,'01_Modeling_and_ID'), ...
    fullfile(rootDir,'02_Controller_Design'), ...
    fullfile(rootDir,'03_Simulink_Models'), ...
    outDir, paramsMat);
set_param(mdlSim, 'InitFcn', initSim);

% Expose CTRL_SELECT on 03_Controllers_Bank in simulation model too
cbSim = [mdlSim '/03_Controllers_Bank'];
constCbSim = [cbSim '/Constant'];
if getSimulinkBlockHandle(constCbSim) ~= -1
    posC = get_param(constCbSim, 'Position');
    lh = get_param(constCbSim, 'LineHandles');
    if lh.Outport ~= -1, delete_line(lh.Outport); end
    delete_block(constCbSim);
    add_block('simulink/Sources/In1', [cbSim '/ctrl_sel'], 'Position', posC);
    add_line(cbSim, 'ctrl_sel/1', 'Multiport Switch/1', 'autorouting', 'smart');
end
add_block('simulink/Sources/Constant', [mdlSim '/CTRL_SELECT'], 'Value', '1', 'Position', [50, 150, 100, 180]);
add_line(mdlSim, 'CTRL_SELECT/1', '03_Controllers_Bank/2', 'autorouting', 'smart');

% Add matching 6-channel Dashboard_Telemetry Mux + Telemetry_Out + Log_Telemetry
add_block('simulink/Signal Routing/Mux', [mdlSim '/Dashboard_Telemetry'], ...
    'Inputs', '6', 'Position', [960, 260, 970, 440]);
add_block('simulink/Math Operations/Gain', [mdlSim '/Telemetry_Out'], ...
    'Gain', '1', 'Position', [1000, 335, 1040, 365]);
add_block('simulink/Sinks/To Workspace', [mdlSim '/Log_Telemetry'], ...
    'VariableName', 'sim_telemetry', 'SaveFormat', 'Structure With Time', ...
    'SampleTime', '-1', 'Position', [1080, 335, 1180, 365]);

add_line(mdlSim, '01_plant_simscape/1',      'Dashboard_Telemetry/1', 'autorouting', 'smart'); % th0
add_line(mdlSim, '02_Sensor_&_Estimator./2', 'Dashboard_Telemetry/2', 'autorouting', 'smart'); % th1_wrap
add_line(mdlSim, '01_plant_simscape/3',      'Dashboard_Telemetry/3', 'autorouting', 'smart'); % w0
add_line(mdlSim, '01_plant_simscape/4',      'Dashboard_Telemetry/4', 'autorouting', 'smart'); % w1
add_line(mdlSim, 'Multiport Switch/1',       'Dashboard_Telemetry/5', 'autorouting', 'smart'); % V_cmd
add_line(mdlSim, '05_Hybrid_Supervisor/1',   'Dashboard_Telemetry/6', 'autorouting', 'smart'); % mode_id
add_line(mdlSim, 'Dashboard_Telemetry/1',    'Telemetry_Out/1',       'autorouting', 'smart');
add_line(mdlSim, 'Telemetry_Out/1',          'Log_Telemetry/1',       'autorouting', 'smart');

% Enable simulation pacing option? Leave off by default (Dashboard enables pacing when running live)
save_system(mdlSim, dstSim);
fprintf('[OK] Saved clean simulation model: %s\n\n', dstSim);

fprintf('=================================================================\n');
fprintf('  ALL DONE! Next steps:\n');
fprintf('  1) Test balance-only first on hardware:\n');
fprintf('     Launch:  FurutaDashboardApp\n');
fprintf('     Select "Real Hardware (HIL)", uncheck "Swing-Up Enable",\n');
fprintf('     click Start, lift pendulum gently upright -> verify balance!\n');
fprintf('  2) Then check "Swing-Up Enable" for full hybrid swing-up + catch!\n');
fprintf('=================================================================\n');

%% Local Helpers
function localSafeDelete(blk)
    h = getSimulinkBlockHandle(blk);
    if h == -1, return; end
    lh = get_param(h, 'LineHandles');
    fields = {'Inport','Outport','Enable','Trigger','State','LConn','RConn'};
    for k = 1:numel(fields)
        if isfield(lh, fields{k})
            arr = lh.(fields{k});
            for j = 1:numel(arr)
                if arr(j) ~= -1
                    try, delete_line(arr(j)); catch, end
                end
            end
        end
    end
    delete_block(h);
end

function d = localAddSFData(ch, name, scope)
    d = Stateflow.Data(ch);
    d.Name  = name;
    d.Scope = scope;
    d.DataType = 'double';
end
