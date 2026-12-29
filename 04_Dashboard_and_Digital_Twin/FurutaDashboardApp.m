classdef FurutaDashboardApp < handle
    % FURUTADASHBOARDAPP Unified Real-Time Dashboard & Embedded 3D Digital Twin
    % Faculty of Engineering, Ain Shams University - Mechatronics Department
    % MCT411 / MCT413s / MCT414 - Furuta Pendulum Hybrid Control Project
    %
    % Features (Rubric Items 1 & 2):
    %   - Single unified window embedding both live telemetry plots AND 3D Digital Twin
    %   - Works live with Real Hardware HIL (furuta_hw_final.slx on Arduino Mega 2560),
    %     Simscape Simulation (furuta_sim_final.slx), or Replay of saved .mat logs
    %   - Displays live pendulum angle (th1), arm angle (th0), actuator signal (u),
    %     angular velocity (w1), upright hold timer, and active hybrid Stateflow state
    %   - Live controller switching (LQR / Pole Placement / PID), Swing-Up toggle,
    %     Safe-Stop Reset, Emergency Stop, and one-click Log + Metrics export.
    %
    % Usage:
    %   cd('C:\furuta_simscape');
    %   addpath('05_Final_Delivery');
    %   app = FurutaDashboardApp;

    properties (Access = public)
        Fig
        RootDir
        OutDir
        LogDir

        % Mode & Model State
        ActiveModel     = 'furuta_hw_final'
        SourceMode      = 'HIL'   % 'HIL', 'SIM', or 'REPLAY'
        IsRunning       = false
        HasConnected    = false
        InTick          = false
        SdiSignalIDs    = []
        SdiLoggedInfo   = false
        LastSdiScanTic  = []
        UpdateTimer
        ReplayTimer
        StartTic

        % Rolling Buffers for Live Plotting & Logging
        MaxBuf          = 6000    % 4 minutes at 25 Hz
        BufIdx          = 0
        T_buf
        Th0_buf
        Th1_buf
        W0_buf
        W1_buf
        U_buf
        Mode_buf
        HoldTime        = 0
        LastSampleTic

        % Replay Data
        ReplayData
        ReplayIdx       = 1

        % Physical Geometry (meters, scaled cleanly for 3D visibility)
        L0_vis          = 0.0814  % Effective arm length L0_eff [m]
        L1_vis          = 0.1400  % Visual pendulum rod length [m]
        BaseH           = 0.1000  % Pedestal height [m]

        % UI Controls
        LblStateBanner
        LblTh1Val
        LblTh0Val
        LblW1Val
        LblUVal
        LblHoldVal
        LblConnStatus

        DdSource
        BgCtrl
        RbLQR
        RbPP
        RbPID
        CbSwingEn
        BtnStart
        BtnStop
        BtnReset
        BtnEStop
        BtnSave
        BtnViewIso
        BtnViewTop
        BtnViewFront

        % 3D Digital Twin Graphics Handles
        AxTwin
        HArm
        HPend
        HTip
        HJoint
        HTrail
        HStatusRing
        TrailX
        TrailY
        TrailZ

        % Live Telemetry Plot Handles
        AxTh1
        AxTh0
        AxU
        LineTh1
        LineTh0
        LineU
        PlotWindowSec   = 10.0
    end

    methods (Access = public)
        function app = FurutaDashboardApp()
            app.RootDir = 'C:\furuta_simscape';
            if ~exist(app.RootDir, 'dir')
                app.RootDir = fileparts(fileparts(mfilename('fullpath')));
            end
            app.OutDir = fullfile(app.RootDir, '05_Final_Delivery');
            app.LogDir = fullfile(app.OutDir, 'Logs');
            if ~exist(app.LogDir, 'dir'), mkdir(app.LogDir); end

            addpath(fullfile(app.RootDir, '01_Modeling_and_ID'), ...
                    fullfile(app.RootDir, '02_Controller_Design'), ...
                    fullfile(app.RootDir, '03_Simulink_Models'), ...
                    app.OutDir);

            % Load physical parameters if available
            pFile = fullfile(app.OutDir, 'furuta_hw_params.mat');
            if exist(pFile, 'file')
                S = load(pFile, 'L0_eff');
                if isfield(S, 'L0_eff'), app.L0_vis = S.L0_eff; end
                evalin('base', sprintf('load(''%s'');', pFile));
            end

            app.resetBuffers();
            app.buildUI();
            app.initTwinScene();
            app.initTelemetryPlots();
            app.updateTwinPose(0, pi, 1); % Start hanging down visually
        end

        function delete(app)
            app.stopTimers();
            if ~isempty(app.Fig) && isvalid(app.Fig)
                delete(app.Fig);
            end
        end
    end

    methods (Access = private)
        function resetBuffers(app)
            n = app.MaxBuf;
            app.BufIdx   = 0;
            app.T_buf    = nan(n, 1);
            app.Th0_buf  = nan(n, 1);
            app.Th1_buf  = nan(n, 1);
            app.W0_buf   = nan(n, 1);
            app.W1_buf   = nan(n, 1);
            app.U_buf    = nan(n, 1);
            app.Mode_buf = nan(n, 1);
            app.HoldTime = 0;
            app.TrailX   = nan(25, 1);
            app.TrailY   = nan(25, 1);
            app.TrailZ   = nan(25, 1);
        end

        function buildUI(app)
            % Dark engineering palette
            bgDark   = [0.09 0.11 0.15];
            bgPanel  = [0.13 0.16 0.21];
            fgLight  = [0.93 0.95 0.98];
            fgMuted  = [0.68 0.74 0.82];

            app.Fig = uifigure( ...
                'Name', 'Furuta Pendulum — Real-Time Hybrid Control Dashboard & 3D Digital Twin', ...
                'Color', bgDark, ...
                'Position', [60 40 1440 840], ...
                'CloseRequestFcn', @(~,~) app.onClose());

            mainGrid = uigridlayout(app.Fig, [3 1]);
            mainGrid.RowHeight = {74, '1x', 96};
            mainGrid.Padding   = [10 10 10 10];
            mainGrid.RowSpacing = 8;
            mainGrid.BackgroundColor = bgDark;

            %% 1) TOP STATUS BAR
            topPanel = uipanel(mainGrid, 'BackgroundColor', bgPanel, 'BorderType', 'none');
            topGrid  = uigridlayout(topPanel, [1 7]);
            topGrid.ColumnWidth = {'1.7x', '1.1x', '0.8x', '0.8x', '0.8x', '0.8x', '0.9x'};
            topGrid.Padding = [12 8 12 8];
            topGrid.BackgroundColor = bgPanel;

            titleBox = uigridlayout(topGrid, [2 1], 'Padding', [0 0 0 0], 'RowSpacing', 2, 'BackgroundColor', bgPanel);
            uilabel(titleBox, 'Text', 'FURUTA PENDULUM — HYBRID DIGITAL TWIN', ...
                'FontSize', 16, 'FontWeight', 'bold', 'FontColor', fgLight);
            app.LblConnStatus = uilabel(titleBox, 'Text', 'Ready | Select HIL, Simulation, or Replay and click Start', ...
                'FontSize', 11, 'FontColor', fgMuted);

            app.LblStateBanner = uilabel(topGrid, 'Text', 'IDLE', ...
                'FontSize', 15, 'FontWeight', 'bold', ...
                'HorizontalAlignment', 'center', ...
                'FontColor', [1 1 1], ...
                'BackgroundColor', [0.35 0.40 0.48]);

            app.LblTh1Val  = app.makeMetricCard(topGrid, 'PENDULUM θ₁',  '180.0°', [0.95 0.45 0.45]);
            app.LblTh0Val  = app.makeMetricCard(topGrid, 'ARM θ₀',       '0.0°',   [0.35 0.78 1.00]);
            app.LblW1Val   = app.makeMetricCard(topGrid, 'RATE ω₁',      '0.0 r/s',[0.98 0.78 0.30]);
            app.LblUVal    = app.makeMetricCard(topGrid, 'CONTROL u',    '0.00 V', [0.45 0.90 0.65]);
            app.LblHoldVal = app.makeMetricCard(topGrid, 'UPRIGHT HOLD', '0.0 s',  [0.75 0.60 1.00]);

            %% 2) MIDDLE SPLIT: LEFT = 3D DIGITAL TWIN | RIGHT = LIVE TELEMETRY PLOTS
            midGrid = uigridlayout(mainGrid, [1 2]);
            midGrid.ColumnWidth = {'0.95x', '1.05x'};
            midGrid.Padding = [0 0 0 0];
            midGrid.ColumnSpacing = 10;
            midGrid.BackgroundColor = bgDark;

            % Left: Embedded 3D Digital Twin Panel
            twinPanel = uipanel(midGrid, 'Title', 'EMBEDDED 3D DIGITAL TWIN (SYNCHRONIZED REAL-TIME)', ...
                'FontWeight', 'bold', 'FontSize', 12, ...
                'ForegroundColor', fgLight, 'BackgroundColor', bgPanel);
            twinGrid = uigridlayout(twinPanel, [2 1]);
            twinGrid.RowHeight = {'1x', 34};
            twinGrid.Padding = [8 6 8 6];
            twinGrid.BackgroundColor = bgPanel;

            app.AxTwin = uiaxes(twinGrid);
            app.AxTwin.BackgroundColor = [0.08 0.10 0.14];
            app.AxTwin.XColor = fgMuted;
            app.AxTwin.YColor = fgMuted;
            app.AxTwin.ZColor = fgMuted;
            app.AxTwin.GridColor = [0.30 0.36 0.45];

            camBar = uigridlayout(twinGrid, [1 4], 'Padding', [0 0 0 0], 'ColumnSpacing', 8, 'BackgroundColor', bgPanel);
            uilabel(camBar, 'Text', 'Camera View:', 'FontColor', fgMuted, 'HorizontalAlignment', 'right');
            app.BtnViewIso = uibutton(camBar, 'Text', '3D Isometric', ...
                'BackgroundColor', [0.22 0.27 0.35], 'FontColor', fgLight, ...
                'ButtonPushedFcn', @(~,~) view(app.AxTwin, 135, 24));
            app.BtnViewTop = uibutton(camBar, 'Text', 'Top-Down (θ₀)', ...
                'BackgroundColor', [0.22 0.27 0.35], 'FontColor', fgLight, ...
                'ButtonPushedFcn', @(~,~) view(app.AxTwin, 0, 90));
            app.BtnViewFront = uibutton(camBar, 'Text', 'Side Elevation', ...
                'BackgroundColor', [0.22 0.27 0.35], 'FontColor', fgLight, ...
                'ButtonPushedFcn', @(~,~) view(app.AxTwin, 90, 12));

            % Right: Real-Time Telemetry Plots Panel
            plotPanel = uipanel(midGrid, 'Title', 'REAL-TIME SENSOR & ACTUATOR TELEMETRY', ...
                'FontWeight', 'bold', 'FontSize', 12, ...
                'ForegroundColor', fgLight, 'BackgroundColor', bgPanel);
            plotGrid = uigridlayout(plotPanel, [3 1]);
            plotGrid.RowHeight = {'1x', '1x', '1x'};
            plotGrid.Padding = [8 6 8 6];
            plotGrid.RowSpacing = 4;
            plotGrid.BackgroundColor = bgPanel;

            app.AxTh1 = uiaxes(plotGrid);
            app.AxTh0 = uiaxes(plotGrid);
            app.AxU   = uiaxes(plotGrid);

            %% 3) BOTTOM CONTROL DOCK
            ctrlPanel = uipanel(mainGrid, 'BackgroundColor', bgPanel, 'BorderType', 'none');
            ctrlGrid  = uigridlayout(ctrlPanel, [1 7]);
            ctrlGrid.ColumnWidth = {'1.45x', '1.45x', '0.85x', '0.95x', '0.70x', '0.95x', '1.10x'};
            ctrlGrid.Padding = [10 10 10 10];
            ctrlGrid.ColumnSpacing = 8;
            ctrlGrid.BackgroundColor = bgPanel;

            % Source selector
            srcBox = uigridlayout(ctrlGrid, [2 1], 'Padding', [0 0 0 0], 'RowSpacing', 4, 'BackgroundColor', bgPanel);
            uilabel(srcBox, 'Text', 'Operation Source', 'FontWeight', 'bold', 'FontColor', fgMuted);
            app.DdSource = uidropdown(srcBox, ...
                'Items', {'Real Hardware HIL (furuta_hw_final)', ...
                          'Simscape Simulation (furuta_sim_final)', ...
                          'Replay Logged Run (.mat)'}, ...
                'ItemsData', {'HIL', 'SIM', 'REPLAY'}, ...
                'Value', 'HIL', ...
                'ValueChangedFcn', @(s,~) app.onSourceChanged(s.Value));

            % Controller selector (live switchable!)
            app.BgCtrl = uibuttongroup(ctrlGrid, 'Title', 'Stabilizing Controller (Live)', ...
                'FontWeight', 'bold', 'ForegroundColor', fgMuted, 'BackgroundColor', bgPanel, ...
                'SelectionChangedFcn', @(~,e) app.onControllerChanged(e.NewValue.Tag));
            app.RbLQR = uiradiobutton(app.BgCtrl, 'Text', 'LQR', 'Tag', '1', ...
                'Position', [10 14 55 22], 'FontColor', fgLight, 'Value', true);
            app.RbPP  = uiradiobutton(app.BgCtrl, 'Text', 'Pole Pl.', 'Tag', '2', ...
                'Position', [68 14 72 22], 'FontColor', fgLight);
            app.RbPID = uiradiobutton(app.BgCtrl, 'Text', 'PID', 'Tag', '3', ...
                'Position', [145 14 55 22], 'FontColor', fgLight);

            % Swing-up toggle
            swBox = uigridlayout(ctrlGrid, [2 1], 'Padding', [0 0 0 0], 'RowSpacing', 4, 'BackgroundColor', bgPanel);
            uilabel(swBox, 'Text', 'Hybrid Mode', 'FontWeight', 'bold', 'FontColor', fgMuted);
            app.CbSwingEn = uicheckbox(swBox, 'Text', 'Swing-Up ON', 'Value', true, ...
                'FontColor', fgLight, 'FontWeight', 'bold', ...
                'ValueChangedFcn', @(s,~) app.onSwingToggle(s.Value));

            % Start / Connect
            app.BtnStart = uibutton(ctrlGrid, 'Text', '▶ START', ...
                'FontSize', 13, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.14 0.62 0.36], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~,~) app.onStart());

            % Stop
            app.BtnStop = uibutton(ctrlGrid, 'Text', '■ STOP', ...
                'FontSize', 13, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.32 0.37 0.45], 'FontColor', [1 1 1], ...
                'Enable', 'off', ...
                'ButtonPushedFcn', @(~,~) app.onStop());

            % Reset Safe-Stop + Save Log stacked
            utilBox = uigridlayout(ctrlGrid, [2 1], 'Padding', [0 0 0 0], 'RowSpacing', 6, 'BackgroundColor', bgPanel);
            app.BtnReset = uibutton(utilBox, 'Text', '⟳ Reset Safe-Stop', ...
                'FontSize', 11, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.18 0.46 0.72], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~,~) app.onResetSafe());
            app.BtnSave = uibutton(utilBox, 'Text', '💾 Save Log & Metrics', ...
                'FontSize', 11, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.46 0.34 0.70], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~,~) app.onSaveLog());

            % Emergency Stop
            app.BtnEStop = uibutton(ctrlGrid, 'Text', '⛔ E-STOP', ...
                'FontSize', 15, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.82 0.14 0.18], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~,~) app.onEmergencyStop());
        end

        function lblVal = makeMetricCard(~, parentGrid, caption, initText, accentColor)
            p = uipanel(parentGrid, 'BackgroundColor', [0.09 0.11 0.15], 'BorderType', 'none');
            g = uigridlayout(p, [2 1], 'Padding', [6 4 6 4], 'RowSpacing', 0, 'BackgroundColor', [0.09 0.11 0.15]);
            uilabel(g, 'Text', caption, 'FontSize', 10, 'FontWeight', 'bold', ...
                'FontColor', [0.65 0.72 0.80], 'HorizontalAlignment', 'center');
            lblVal = uilabel(g, 'Text', initText, 'FontSize', 15, 'FontWeight', 'bold', ...
                'FontColor', accentColor, 'HorizontalAlignment', 'center');
        end

        function initTwinScene(app)
            ax = app.AxTwin;
            cla(ax);
            hold(ax, 'on');
            grid(ax, 'on');
            axis(ax, 'equal');

            L0 = app.L0_vis;
            L1 = app.L1_vis;
            R  = L0 + L1 + 0.03;
            xlim(ax, [-R, R]);
            ylim(ax, [-R, R]);
            zlim(ax, [-L1 - 0.03, L1 + 0.04]);
            xlabel(ax, 'X [m]'); ylabel(ax, 'Y [m]'); zlabel(ax, 'Z [m]');
            view(ax, 135, 24);

            % Motor pedestal cylinder & base disk
            [cx, cy, cz] = cylinder(0.022, 24);
            cz = cz * app.BaseH - app.BaseH;
            surf(ax, cx, cy, cz, 'FaceColor', [0.30 0.34 0.40], 'EdgeColor', 'none', 'FaceAlpha', 0.9);
            plot3(ax, 0, 0, 0, 'o', 'MarkerSize', 10, 'MarkerFaceColor', [0.85 0.88 0.92], 'MarkerEdgeColor', 'k');

            % Horizontal arm sweep circle & +-2.5 rad safe-stop limit markers
            phi = linspace(-2.5, 2.5, 80);
            plot3(ax, L0*cos(phi), L0*sin(phi), zeros(size(phi)), '--', 'Color', [0.30 0.75 0.95], 'LineWidth', 1.1);
            plot3(ax, [0 L0*cos(2.5)],  [0 L0*sin(2.5)],  [0 0], ':', 'Color', [0.95 0.30 0.30], 'LineWidth', 1.4);
            plot3(ax, [0 L0*cos(-2.5)], [0 L0*sin(-2.5)], [0 0], ':', 'Color', [0.95 0.30 0.30], 'LineWidth', 1.4);

            % Status halo ring at base
            psi = linspace(0, 2*pi, 60);
            app.HStatusRing = plot3(ax, 0.035*cos(psi), 0.035*sin(psi), -app.BaseH*ones(size(psi)), ...
                '-', 'Color', [0.45 0.50 0.58], 'LineWidth', 3.0);

            % Dynamic handles (fast update via set())
            app.HArm   = plot3(ax, [0 L0], [0 0], [0 0], '-', 'Color', [0.25 0.72 1.00], 'LineWidth', 6);
            app.HJoint = plot3(ax, L0, 0, 0, 'o', 'MarkerSize', 8, 'MarkerFaceColor', [0.95 0.80 0.25], 'MarkerEdgeColor', 'k');
            app.HPend  = plot3(ax, [L0 L0], [0 0], [0 -L1], '-', 'Color', [0.96 0.36 0.36], 'LineWidth', 4.5);
            app.HTip   = plot3(ax, L0, 0, -L1, 'o', 'MarkerSize', 11, 'MarkerFaceColor', [1.0 0.40 0.30], 'MarkerEdgeColor', [1 1 1]);
            app.HTrail = plot3(ax, nan, nan, nan, '-', 'Color', [1.0 0.75 0.30], 'LineWidth', 1.2);
        end

        function initTelemetryPlots(app)
            axesList = {app.AxTh1, app.AxTh0, app.AxU};
            for k = 1:3
                ax = axesList{k};
                cla(ax); hold(ax, 'on'); grid(ax, 'on');
                ax.Color = [0.08 0.10 0.14];
                ax.XColor = [0.72 0.78 0.86];
                ax.YColor = [0.72 0.78 0.86];
                ax.GridColor = [0.28 0.34 0.44];
            end

            % Plot 1: Pendulum Angle th1 [deg]
            yline(app.AxTh1, 0, '-', 'Color', [0.30 0.85 0.50], 'LineWidth', 1.0);
            yline(app.AxTh1,  14.3, '--', 'Color', [0.95 0.75 0.25], 'LineWidth', 0.9);
            yline(app.AxTh1, -14.3, '--', 'Color', [0.95 0.75 0.25], 'LineWidth', 0.9);
            app.LineTh1 = plot(app.AxTh1, nan, nan, '-', 'Color', [1.00 0.42 0.42], 'LineWidth', 1.8);
            ylabel(app.AxTh1, '\theta_1 [deg]');
            ylim(app.AxTh1, [-190 190]);
            title(app.AxTh1, 'Pendulum Angle \theta_1 (0° = Upright, Dashed = ±14.3° Capture Zone)', ...
                'Color', [0.90 0.93 0.98], 'FontSize', 10);

            % Plot 2: Arm Angle th0 [deg]
            yline(app.AxTh0, 0, '-', 'Color', [0.45 0.55 0.65], 'LineWidth', 0.8);
            yline(app.AxTh0,  143.2, ':', 'Color', [0.95 0.30 0.30], 'LineWidth', 1.1);
            yline(app.AxTh0, -143.2, ':', 'Color', [0.95 0.30 0.30], 'LineWidth', 1.1);
            app.LineTh0 = plot(app.AxTh0, nan, nan, '-', 'Color', [0.35 0.78 1.00], 'LineWidth', 1.8);
            ylabel(app.AxTh0, '\theta_0 [deg]');
            ylim(app.AxTh0, [-160 160]);
            title(app.AxTh0, 'Rotary Arm Angle \theta_0 (Dotted = ±143° / ±2.5 rad Safe-Stop Limit)', ...
                'Color', [0.90 0.93 0.98], 'FontSize', 10);

            % Plot 3: Control Voltage u [V]
            yline(app.AxU, 0, '-', 'Color', [0.45 0.55 0.65], 'LineWidth', 0.8);
            yline(app.AxU,  8.0, '--', 'Color', [0.95 0.55 0.25], 'LineWidth', 1.0);
            yline(app.AxU, -8.0, '--', 'Color', [0.95 0.55 0.25], 'LineWidth', 1.0);
            app.LineU = plot(app.AxU, nan, nan, '-', 'Color', [0.38 0.92 0.62], 'LineWidth', 1.8);
            ylabel(app.AxU, 'u (V_{cmd}) [V]');
            xlabel(app.AxU, 'Time [s]');
            ylim(app.AxU, [-12.5 12.5]);
            title(app.AxU, 'Motor Control Voltage u (Dashed = ±8 V Hardware Clamp)', ...
                'Color', [0.90 0.93 0.98], 'FontSize', 10);
        end

        function onSourceChanged(app, val)
            if app.IsRunning
                uialert(app.Fig, 'Stop the active run before switching source mode.', 'Run Active');
                app.DdSource.Value = app.SourceMode;
                return;
            end
            app.SourceMode = val;
            if strcmp(val, 'HIL')
                app.ActiveModel = 'furuta_hw_final';
                app.LblConnStatus.Text = 'Source: Real Hardware HIL (Arduino Mega 2560 — furuta_hw_final.slx)';
            elseif strcmp(val, 'SIM')
                app.ActiveModel = 'furuta_sim_final';
                app.LblConnStatus.Text = 'Source: Simscape Multibody Simulation (furuta_sim_final.slx)';
            else
                app.LblConnStatus.Text = 'Source: Offline Replay — Click Start to pick a saved .mat log';
            end
        end

        function onControllerChanged(app, tagStr)
            if strcmp(app.SourceMode, 'REPLAY'), return; end
            if app.pushParam('CTRL_SELECT', tagStr)
                names = {'LQR', 'Pole Placement', 'Dual-Loop PD/PID'};
                app.LblConnStatus.Text = sprintf('LIVE Switched Controller -> %s (pushed to target)', names{str2double(tagStr)});
            end
        end

        function onSwingToggle(app, isOn)
            if ~strcmp(app.SourceMode, 'HIL'), return; end
            if app.pushParam('SWING_ENABLE', num2str(double(isOn)))
                if isOn
                    app.LblConnStatus.Text = 'Swing-Up ENABLED (pushed live to Arduino Mega)';
                else
                    app.LblConnStatus.Text = 'Swing-Up DISABLED — Balance-Only hand-lift mode';
                end
            end
        end

        function onEmergencyStop(app)
            if strcmp(app.SourceMode, 'HIL') && bdIsLoaded(app.ActiveModel)
                app.pushParam('E_STOP', '1');
            elseif strcmp(app.SourceMode, 'SIM') && bdIsLoaded(app.ActiveModel)
                try
                    set_param(app.ActiveModel, 'SimulationCommand', 'stop');
                catch
                end
            end
            app.setStateBanner(3);
            app.LblConnStatus.Text = '⛔ EMERGENCY STOP TRIGGERED — Motor voltage forced to 0 V!';
        end

        function onResetSafe(app)
            if ~strcmp(app.SourceMode, 'HIL') || ~bdIsLoaded(app.ActiveModel)
                return;
            end
            try
                app.pushParam('E_STOP', '0');
                app.pushParam('RESET_SAFE', '1');
                pause(0.20);
                app.pushParam('RESET_SAFE', '0');
                app.LblConnStatus.Text = 'Safe-Stop cleared — returned to SWING_UP.';
            catch ME
                app.LblConnStatus.Text = ['Reset warning: ' ME.message];
            end
        end

        function ok = pushParam(app, blkName, valStr)
            % Sets a top-level Constant block AND flushes it live over XCP to Arduino Mega!
            ok = false;
            mdl = app.ActiveModel;
            if ~bdIsLoaded(mdl), return; end
            blk = [mdl '/' blkName];
            if getSimulinkBlockHandle(blk) == -1, return; end
            try
                set_param(blk, 'Value', valStr);
                st = get_param(mdl, 'SimulationStatus');
                if strcmp(st, 'external') || strcmp(st, 'running')
                    set_param(mdl, 'SimulationCommand', 'update');
                end
                ok = true;
            catch ME
                app.LblConnStatus.Text = sprintf('Param update warning (%s): %s', blkName, ME.message);
            end
        end

        function onStart(app)
            app.resetBuffers();
            app.initTelemetryPlots();

            if strcmp(app.SourceMode, 'REPLAY')
                app.startReplay();
                return;
            end

            mdl = app.ActiveModel;
            slxPath = fullfile(app.OutDir, [mdl '.slx']);
            if ~exist(slxPath, 'file')
                uialert(app.Fig, sprintf('Model "%s" not found.\nRun build_furuta_final_models.m first!', slxPath), 'Model Missing');
                return;
            end

            if ~bdIsLoaded(mdl)
                if strcmp(app.SourceMode, 'HIL')
                    open_system(slxPath);
                else
                    load_system(slxPath);
                end
            elseif strcmp(app.SourceMode, 'HIL')
                open_system(mdl);
            end

            % Apply current UI selections before starting
            ctrlTag = app.BgCtrl.SelectedObject.Tag;
            if getSimulinkBlockHandle([mdl '/CTRL_SELECT']) ~= -1
                set_param([mdl '/CTRL_SELECT'], 'Value', ctrlTag);
            end
            if getSimulinkBlockHandle([mdl '/E_STOP']) ~= -1
                set_param([mdl '/E_STOP'], 'Value', '0');
            end
            if getSimulinkBlockHandle([mdl '/RESET_SAFE']) ~= -1
                set_param([mdl '/RESET_SAFE'], 'Value', '0');
            end
            if getSimulinkBlockHandle([mdl '/SWING_ENABLE']) ~= -1
                set_param([mdl '/SWING_ENABLE'], 'Value', num2str(double(app.CbSwingEn.Value)));
            end

            app.HasConnected  = false;
            app.SdiSignalIDs  = [];
            app.SdiLoggedInfo = false;
            try
                if strcmp(app.SourceMode, 'HIL')
                    simStatus = get_param(mdl, 'SimulationStatus');
                    if strcmp(simStatus, 'stopped')
                        % Arduino Support Package requires Hardware -> Monitor & Tune
                        % (calling SimulationCommand='start' before build triggers getExternalModeMexArgs error)
                        app.LblConnStatus.Text = 'ACTION: Click "Monitor & Tune" in furuta_hw_final.slx (Hardware tab) — Dashboard auto-attaches LIVE!';
                        uialert(app.Fig, ...
                            ['furuta_hw_final.slx is now open and armed!' newline newline ...
                             'Click "Monitor & Tune" on the Simulink HARDWARE tab.' newline ...
                             'This Dashboard will automatically attach LIVE as soon as the Arduino Mega connects!'], ...
                            'Click Monitor & Tune in Simulink', 'Icon', 'info');
                    else
                        app.HasConnected = true;
                        app.LblConnStatus.Text = 'LIVE — Attached to running Arduino Mega 2560 HIL session!';
                    end
                else
                    app.HasConnected = true;
                    app.LblConnStatus.Text = 'LIVE — Running Simscape Multibody Simulation (Real-Time Paced)...';
                    drawnow;
                    set_param(mdl, 'SimulationMode', 'normal');
                    set_param(mdl, 'EnablePacing', 'on');
                    set_param(mdl, 'PacingRate', '1');
                    set_param(mdl, 'StopTime', '20');
                    set_param(mdl, 'SimulationCommand', 'start');
                end
            catch ME
                uialert(app.Fig, sprintf('Failed to start Simulink model:\n%s', ME.message), 'Start Error');
                return;
            end

            app.IsRunning = true;
            app.InTick    = false;
            app.StartTic  = tic;
            app.LastSampleTic = tic;
            app.LastSdiScanTic = [];
            app.BtnStart.Enable = 'off';
            app.BtnStop.Enable  = 'on';

            % 10 Hz fixedSpacing timer (smooth 3D animation, leaves 90%+ CPU free for Arduino XCP)
            app.UpdateTimer = timer( ...
                'ExecutionMode', 'fixedSpacing', ...
                'Period', 0.10, ...
                'BusyMode', 'drop', ...
                'TimerFcn', @(~,~) app.onLiveTick());
            start(app.UpdateTimer);
        end

        function onStop(app)
            app.stopTimers();
            if ~strcmp(app.SourceMode, 'REPLAY') && bdIsLoaded(app.ActiveModel)
                try
                    simStatus = get_param(app.ActiveModel, 'SimulationStatus');
                    if ~strcmp(simStatus, 'stopped')
                        set_param(app.ActiveModel, 'SimulationCommand', 'stop');
                    end
                catch
                end
            end
            app.IsRunning = false;
            app.BtnStart.Enable = 'on';
            app.BtnStop.Enable  = 'off';
            app.LblConnStatus.Text = sprintf('Stopped | %d samples captured — Click "Save Log & Metrics" to export.', app.BufIdx);
        end

        function onLiveTick(app)
            if ~app.IsRunning || app.InTick || isempty(app.Fig) || ~isvalid(app.Fig)
                return;
            end
            app.InTick = true;
            cGuard = onCleanup(@() app.clearInTick()); %#ok<NASGU>

            mdl = app.ActiveModel;
            if ~bdIsLoaded(mdl)
                app.onStop();
                return;
            end

            simStatus = get_param(mdl, 'SimulationStatus');
            if ~app.HasConnected
                if strcmp(simStatus, 'stopped')
                    return; % Still waiting for user to click Monitor & Tune in Simulink
                elseif strcmp(simStatus, 'external') || strcmp(simStatus, 'running')
                    app.HasConnected = true;
                    app.StartTic = tic;
                    app.LastSampleTic = tic;
                    app.LblConnStatus.Text = 'LIVE — Streaming real-time telemetry from Arduino Mega 2560!';
                else
                    app.LblConnStatus.Text = sprintf('Building / uploading to Arduino Mega (%s)...', simStatus);
                    return;
                end
            elseif strcmp(simStatus, 'stopped')
                app.onStop();
                return;
            end

            % Read 6-channel live telemetry [th0, th1_wrap, w0, w1, V_cmd, mode_id]
            vals = [];
            tNow = toc(app.StartTic);

            if strcmp(app.SourceMode, 'HIL')
                % In External Mode (XCP), RuntimeObject stays zero; read live packets from Simulink.sdi!
                [vals, tSdi] = app.readSDITelemetry();
                if ~isempty(vals) && isfinite(tSdi)
                    tNow = tSdi;
                end
            else
                % In Normal Simscape Simulation, RuntimeObject is instantaneous
                try
                    rto = get_param([mdl '/Telemetry_Out'], 'RuntimeObject');
                    if ~isempty(rto) && rto.NumOutputPorts >= 1
                        d = double(rto.OutputPort(1).Data);
                        if numel(d) == 6 && all(isfinite(d))
                            vals = d(:);
                        end
                        try
                            tSim = get_param(mdl, 'SimulationTime');
                            if isfinite(tSim) && tSim > 0
                                tNow = tSim;
                            end
                        catch
                        end
                    end
                catch
                end
            end

            if isempty(vals)
                return;
            end

            % Helpful live status hint if SAFE_STOP is active
            if round(vals(6)) == 3
                app.LblConnStatus.Text = sprintf('SAFE-STOP active (θ0 = %+.1f°) — Center arm (|θ0| < 126°) & click "Reset Safe-Stop"!', rad2deg(vals(1)));
            elseif strcmp(app.SourceMode, 'HIL')
                app.LblConnStatus.Text = 'LIVE — Streaming real-time telemetry from Arduino Mega 2560!';
            end

            dt = toc(app.LastSampleTic);
            app.LastSampleTic = tic;
            app.ingestSample(tNow, vals(1), vals(2), vals(3), vals(4), vals(5), round(vals(6)), dt);
        end

        function clearInTick(app)
            app.InTick = false;
        end

        function [vals, tOut] = readSDITelemetry(app)
            vals = [];
            tOut = NaN;
            try
                % Discover & cache the 6 scalar SDI signal IDs once per run (throttled to <= once per 1.5 s)
                if isempty(app.SdiSignalIDs)
                    if ~isempty(app.LastSdiScanTic) && toc(app.LastSdiScanTic) < 1.5
                        return;
                    end
                    app.LastSdiScanTic = tic;

                    runObj = [];
                    try
                        runObj = Simulink.sdi.getCurrentSimulationRun(app.ActiveModel);
                    catch
                    end
                    if isempty(runObj)
                        runIDs = Simulink.sdi.getAllRunIDs;
                        if isempty(runIDs)
                            if ~app.SdiLoggedInfo
                                app.SdiLoggedInfo = true;
                                fprintf('[Dashboard SDI] Waiting for SDI run from Monitor & Tune...\n');
                            end
                            return;
                        end
                        runObj = Simulink.sdi.getRun(runIDs(end));
                    end

                    % Look up our 6 explicitly streamed scalar signals first
                    targetNames = {'dash_th0', 'dash_th1', 'dash_w0', 'dash_w1', 'dash_u', 'dash_mode'};
                    foundIDs = zeros(1, 6);
                    for k = 1:6
                        sg = runObj.getSignalsByName(targetNames{k});
                        if ~isempty(sg)
                            foundIDs(k) = sg(end).ID;
                        end
                    end

                    % Fallback: match by BlockPath + PortIndex if names differ
                    if any(foundIDs == 0)
                        allIDs = runObj.getAllSignalIDs('leaf');
                        for idx = 1:numel(allIDs)
                            s = Simulink.sdi.getSignal(allIDs(idx));
                            bp = char(s.BlockPath);
                            pi = s.PortIndex;
                            if foundIDs(1) == 0 && contains(bp, '01_Plant_Hardware_Arduino') && pi == 1, foundIDs(1) = allIDs(idx); end
                            if foundIDs(2) == 0 && contains(bp, '02_Sensor_&_Estimator')     && pi == 2, foundIDs(2) = allIDs(idx); end
                            if foundIDs(3) == 0 && contains(bp, '01_Plant_Hardware_Arduino') && pi == 3, foundIDs(3) = allIDs(idx); end
                            if foundIDs(4) == 0 && contains(bp, '01_Plant_Hardware_Arduino') && pi == 4, foundIDs(4) = allIDs(idx); end
                            if foundIDs(5) == 0 && contains(bp, '05_Hybrid_Supervisor')      && pi == 2, foundIDs(5) = allIDs(idx); end
                            if foundIDs(6) == 0 && contains(bp, '05_Hybrid_Supervisor')      && pi == 1, foundIDs(6) = allIDs(idx); end
                        end

                        % Accept if at least th0, th1, and u (or any 3+) are present
                        if nnz(foundIDs > 0) >= 3
                            app.SdiSignalIDs = foundIDs;
                            fprintf('[Dashboard SDI] Connected! Matched %d/6 live signals.\n', nnz(foundIDs > 0));
                        elseif ~app.SdiLoggedInfo
                            app.SdiLoggedInfo = true;
                            fprintf('[Dashboard SDI] Run "%s" has %d leaf signals:\n', runObj.Name, numel(allIDs));
                            for idx = 1:min(numel(allIDs), 12)
                                s = Simulink.sdi.getSignal(allIDs(idx));
                                fprintf('  (%d) Name="%s" | Block="%s" | Port=%d\n', idx, s.Name, s.BlockPath, s.PortIndex);
                            end
                        end
                    else
                        app.SdiSignalIDs = foundIDs;
                        fprintf('[Dashboard SDI] Connected! All 6 live signals (dash_th0..dash_mode) streaming.\n');
                    end
                end

                if isempty(app.SdiSignalIDs), return; end

                vTmp = zeros(6, 1);
                gotAny = false;
                for k = 1:6
                    if app.SdiSignalIDs(k) == 0, continue; end
                    s = Simulink.sdi.getSignal(app.SdiSignalIDs(k));
                    ts = s.Values;
                    if isempty(ts) || isempty(ts.Data), continue; end
                    vTmp(k) = double(ts.Data(end));
                    tOut    = double(ts.Time(end));
                    gotAny  = true;
                end
                if gotAny && all(isfinite(vTmp))
                    vals = vTmp;
                end
            catch
            end
        end

        function startReplay(app)
            [f, p] = uigetfile({'*.mat', 'MAT-Files (*.mat)'}, 'Select Logged Run (.mat)', app.LogDir);
            if isequal(f, 0), return; end
            S = load(fullfile(p, f));

            % Support our Dashboard log format, Simulink Structure With Time, or sample_run_lqr.mat
            if isfield(S, 'log') && isstruct(S.log)
                rd = S.log;
            elseif isfield(S, 'hw_telemetry') && isstruct(S.hw_telemetry)
                d = S.hw_telemetry.signals.values;
                rd = struct('t', S.hw_telemetry.time(:), 'th0', d(:,1), 'th1', d(:,2), ...
                            'w0', d(:,3), 'w1', d(:,4), 'u', d(:,5), 'mode', d(:,6));
            elseif isfield(S, 'sim_telemetry') && isstruct(S.sim_telemetry)
                d = S.sim_telemetry.signals.values;
                rd = struct('t', S.sim_telemetry.time(:), 'th0', d(:,1), 'th1', d(:,2), ...
                            'w0', d(:,3), 'w1', d(:,4), 'u', d(:,5), 'mode', d(:,6));
            elseif isfield(S, 't') && isfield(S, 'X')
                X = S.X; if size(X,2) ~= 4, X = X.'; end
                uVec = zeros(size(S.t)); if isfield(S,'u'), uVec = S.u(:); end
                rd = struct('t', S.t(:), 'th0', X(:,1), 'th1', X(:,2), ...
                            'w0', X(:,3), 'w1', X(:,4), 'u', uVec, ...
                            'mode', 1 + double(abs(X(:,2)) < 0.25));
            else
                uialert(app.Fig, 'Unrecognized .mat format. Use a log saved by this Dashboard or hw_telemetry/sim_telemetry.', 'Load Error');
                return;
            end

            % Resample to uniform 25 Hz for real-time playback
            t_u = (rd.t(1) : 0.04 : rd.t(end)).';
            app.ReplayData = struct( ...
                't',    t_u, ...
                'th0',  interp1(rd.t, rd.th0,  t_u, 'linear', 'extrap'), ...
                'th1',  interp1(rd.t, rd.th1,  t_u, 'linear', 'extrap'), ...
                'w0',   interp1(rd.t, rd.w0,   t_u, 'linear', 'extrap'), ...
                'w1',   interp1(rd.t, rd.w1,   t_u, 'linear', 'extrap'), ...
                'u',    interp1(rd.t, rd.u,    t_u, 'linear', 'extrap'), ...
                'mode', round(interp1(rd.t, double(rd.mode), t_u, 'nearest', 'extrap')));
            app.ReplayIdx = 1;
            app.IsRunning = true;
            app.BtnStart.Enable = 'off';
            app.BtnStop.Enable  = 'on';
            app.LblConnStatus.Text = ['Replaying: ' f];

            app.ReplayTimer = timer( ...
                'ExecutionMode', 'fixedSpacing', ...
                'Period', 0.04, ...
                'BusyMode', 'drop', ...
                'TimerFcn', @(~,~) app.onReplayTick());
            start(app.ReplayTimer);
        end

        function onReplayTick(app)
            if ~app.IsRunning || ~isvalid(app.Fig), return; end
            k = app.ReplayIdx;
            if k > numel(app.ReplayData.t)
                app.onStop();
                return;
            end
            rd = app.ReplayData;
            app.ingestSample(rd.t(k), rd.th0(k), rd.th1(k), rd.w0(k), rd.w1(k), rd.u(k), rd.mode(k), 0.04);
            app.ReplayIdx = k + 1;
        end

        function ingestSample(app, tNow, th0, th1, w0, w1, uVal, modeId, dt)
            % Store in rolling buffer
            idx = app.BufIdx + 1;
            if idx > app.MaxBuf
                % Shift buffer left by 1000 samples
                shift = 1000;
                app.T_buf(1:end-shift)    = app.T_buf(shift+1:end);
                app.Th0_buf(1:end-shift)  = app.Th0_buf(shift+1:end);
                app.Th1_buf(1:end-shift)  = app.Th1_buf(shift+1:end);
                app.W0_buf(1:end-shift)   = app.W0_buf(shift+1:end);
                app.W1_buf(1:end-shift)   = app.W1_buf(shift+1:end);
                app.U_buf(1:end-shift)    = app.U_buf(shift+1:end);
                app.Mode_buf(1:end-shift) = app.Mode_buf(shift+1:end);
                idx = app.MaxBuf - shift + 1;
            end
            app.BufIdx = idx;
            app.T_buf(idx)    = tNow;
            app.Th0_buf(idx)  = th0;
            app.Th1_buf(idx)  = th1;
            app.W0_buf(idx)   = w0;
            app.W1_buf(idx)   = w1;
            app.U_buf(idx)    = uVal;
            app.Mode_buf(idx) = modeId;

            % Track continuous upright stabilization hold duration
            if modeId == 2 && abs(th1) < 0.25
                app.HoldTime = app.HoldTime + min(dt, 0.2);
            else
                app.HoldTime = 0;
            end

            % Update top numeric cards & hybrid state badge
            app.LblTh1Val.Text  = sprintf('%+.1f°', rad2deg(th1));
            app.LblTh0Val.Text  = sprintf('%+.1f°', rad2deg(th0));
            app.LblW1Val.Text   = sprintf('%+.1f r/s', w1);
            app.LblUVal.Text    = sprintf('%+.2f V', uVal);
            app.LblHoldVal.Text = sprintf('%.1f s', app.HoldTime);
            app.setStateBanner(modeId);

            % Update Embedded 3D Digital Twin
            app.updateTwinPose(th0, th1, modeId);

            % Update Rolling 10-second Plots
            tSpan = app.T_buf(1:idx);
            winMask = tSpan >= (tNow - app.PlotWindowSec);
            tW   = tSpan(winMask);
            th1W = rad2deg(app.Th1_buf(1:idx)); th1W = th1W(winMask);
            th0W = rad2deg(app.Th0_buf(1:idx)); th0W = th0W(winMask);
            uW   = app.U_buf(1:idx);            uW   = uW(winMask);

            set(app.LineTh1, 'XData', tW, 'YData', th1W);
            set(app.LineTh0, 'XData', tW, 'YData', th0W);
            set(app.LineU,   'XData', tW, 'YData', uW);

            xMin = max(0, tNow - app.PlotWindowSec);
            xMax = max(app.PlotWindowSec, tNow + 0.1);
            xlim(app.AxTh1, [xMin xMax]);
            xlim(app.AxTh0, [xMin xMax]);
            xlim(app.AxU,   [xMin xMax]);

            drawnow limitrate;
        end

        function updateTwinPose(app, th0, th1, modeId)
            L0 = app.L0_vis;
            L1 = app.L1_vis;
            c0 = cos(th0); s0 = sin(th0);
            c1 = cos(th1); s1 = sin(th1);

            % Forward Kinematics (th1 = 0 upright along +Z; th1 = pi hanging along -Z)
            P1 = [L0 * c0, L0 * s0, 0];
            P2 = P1 + [-L1 * s1 * s0, L1 * s1 * c0, L1 * c1];

            set(app.HArm,   'XData', [0 P1(1)],     'YData', [0 P1(2)],     'ZData', [0 P1(3)]);
            set(app.HJoint, 'XData', P1(1),         'YData', P1(2),         'ZData', P1(3));
            set(app.HPend,  'XData', [P1(1) P2(1)], 'YData', [P1(2) P2(2)], 'ZData', [P1(3) P2(3)]);
            set(app.HTip,   'XData', P2(1),         'YData', P2(2),         'ZData', P2(3));

            % Shift tip trail
            app.TrailX = [app.TrailX(2:end); P2(1)];
            app.TrailY = [app.TrailY(2:end); P2(2)];
            app.TrailZ = [app.TrailZ(2:end); P2(3)];
            set(app.HTrail, 'XData', app.TrailX, 'YData', app.TrailY, 'ZData', app.TrailZ);

            % Color-code pendulum & halo ring by active Stateflow mode
            if modeId == 2
                col = [0.20 0.88 0.48]; % Green: STABILIZE
            elseif modeId == 3
                col = [0.95 0.24 0.26]; % Red: SAFE_STOP
            else
                col = [0.20 0.78 0.98]; % Cyan: SWING_UP
            end
            set(app.HPend,       'Color', col);
            set(app.HStatusRing, 'Color', col);
        end

        function setStateBanner(app, modeId)
            switch modeId
                case 1
                    app.LblStateBanner.Text = 'SWING-UP (Mode 1)';
                    app.LblStateBanner.BackgroundColor = [0.05 0.54 0.74];
                case 2
                    app.LblStateBanner.Text = 'STABILIZE (Mode 2)';
                    app.LblStateBanner.BackgroundColor = [0.12 0.64 0.36];
                case 3
                    app.LblStateBanner.Text = 'SAFE-STOP (Mode 3)';
                    app.LblStateBanner.BackgroundColor = [0.80 0.16 0.20];
                otherwise
                    app.LblStateBanner.Text = 'IDLE';
                    app.LblStateBanner.BackgroundColor = [0.35 0.40 0.48];
            end
        end

        function onSaveLog(app)
            if app.BufIdx < 5
                uialert(app.Fig, 'No telemetry samples captured yet. Run a test first!', 'No Data');
                return;
            end
            idx = app.BufIdx;
            ctrlNames = {'LQR', 'PP', 'PID'};
            cName = ctrlNames{str2double(app.BgCtrl.SelectedObject.Tag)};
            tsStr = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));

            log = struct(); %#ok<NASGU>
            log.source     = app.SourceMode;
            log.controller = cName;
            log.timestamp  = tsStr;
            log.t          = app.T_buf(1:idx);
            log.th0        = app.Th0_buf(1:idx);
            log.th1        = app.Th1_buf(1:idx);
            log.w0         = app.W0_buf(1:idx);
            log.w1         = app.W1_buf(1:idx);
            log.u          = app.U_buf(1:idx);
            log.mode       = app.Mode_buf(1:idx);

            % Compute Rubric Section 4.7 Quantitative Metrics over Stabilization Segment
            stabMask = (log.mode == 2);
            metrics = struct();
            if nnz(stabMask) >= 5
                tS   = log.t(stabMask);  tS = tS - tS(1);
                th1S = log.th1(stabMask);
                th0S = log.th0(stabMask);
                uS   = log.u(stabMask);

                metrics.hold_time_s   = tS(end);
                metrics.max_th1_deg   = max(abs(rad2deg(th1S)));
                metrics.ss_err_th1_deg = mean(abs(rad2deg(th1S(max(1, end-25):end))));
                metrics.max_th0_deg   = max(abs(rad2deg(th0S)));
                metrics.iae           = trapz(tS, abs(th1S));
                metrics.ise           = trapz(tS, th1S.^2);
                metrics.itae          = trapz(tS, tS .* abs(th1S));
                metrics.peak_u_V      = max(abs(uS));
                metrics.rms_u_V       = sqrt(trapz(tS, uS.^2) / max(tS(end), 1e-6));
                metrics.sat_pct       = 100 * mean(abs(uS) >= 7.9);
            else
                metrics.hold_time_s = 0;
                metrics.peak_u_V    = max(abs(log.u));
            end
            log.metrics = metrics;

            fileName = sprintf('furuta_%s_%s_%s.mat', lower(app.SourceMode), lower(cName), tsStr);
            outPath  = fullfile(app.LogDir, fileName);
            save(outPath, 'log');

            msg = sprintf(['Saved log to:\n%s\n\n' ...
                'Controller: %s (%s)\n' ...
                'Stabilize Hold: %.2f s\n' ...
                'Peak |u|: %.2f V'], ...
                outPath, cName, app.SourceMode, metrics.hold_time_s, metrics.peak_u_V);
            if isfield(metrics, 'rms_u_V')
                msg = sprintf('%s | RMS |u|: %.2f V\nSS |th1| err: %.2f deg | IAE: %.4f | ISE: %.5f | ITAE: %.4f', ...
                    msg, metrics.rms_u_V, metrics.ss_err_th1_deg, metrics.iae, metrics.ise, metrics.itae);
            end
            uialert(app.Fig, msg, 'Log & Metrics Saved', 'Icon', 'success');
        end

        function stopTimers(app)
            try
                if ~isempty(app.UpdateTimer) && isvalid(app.UpdateTimer)
                    stop(app.UpdateTimer); delete(app.UpdateTimer);
                end
            catch
            end
            try
                if ~isempty(app.ReplayTimer) && isvalid(app.ReplayTimer)
                    stop(app.ReplayTimer); delete(app.ReplayTimer);
                end
            catch
            end
        end

        function onClose(app)
            app.IsRunning = false;
            app.stopTimers();
            try
                if ~isempty(app.Fig) && isvalid(app.Fig)
                    delete(app.Fig);
                end
            catch
            end
        end
    end
end
