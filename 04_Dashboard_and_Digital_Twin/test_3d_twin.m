%% Stage 1: Standalone 3D Digital Twin Visualizer (Replay from Simulink)
% Reads your actual workspace dimensions (L0_eff, l1) if available.
if exist('L0_eff', 'var') && exist('l1', 'var')
    L0 = L0_eff;
    L1 = 2 * l1;   % Assuming uniform rod: total length = 2 * CoM distance (l1)
else
    L0 = 0.15;     % [estimated fallback, m]
    L1 = 0.25;     % [estimated fallback, m]
    warning('L0_eff or l1 not found in Workspace; using fallback dimensions.');
end

% Extract logged states: x_state = [th0, th1_wrap, w0, w1]
t   = out.x_log.Time;
X   = squeeze(out.x_log.Data);
if size(X, 2) ~= 4, X = X.'; end   % Ensure N x 4 shape
th0 = X(:, 1);
th1 = X(:, 2);

% Resample to ~30 FPS [typical display rate] for real-time playback speed
fps   = 30;
t_vis = (t(1) : 1/fps : t(end)).';
th0_v = interp1(t, th0, t_vis);
th1_v = interp1(t, th1, t_vis);

%% 1. Initialize 3D Figure & Graphic Handles (Run ONCE)
fig = figure('Name', 'Furuta 3D Digital Twin (Stage 1)', 'Color', 'w');
ax  = axes(fig);
hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');

lim = L0 + L1 + 0.05;
xlim(ax, [-lim, lim]);
ylim(ax, [-lim, lim]);
zlim(ax, [-L1 - 0.05, L1 + 0.05]);
xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');
view(ax, 135, 25);

% Static motor pedestal (from Z = -0.15 to Z = 0)
plot3(ax, [0 0], [0 0], [-0.15 0], 'k-', 'LineWidth', 6);
plot3(ax, 0, 0, 0, 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'k');

% Dynamic handles (will be updated every frame)
h_arm  = plot3(ax, [0 L0], [0 0], [0 0], 'b-', 'LineWidth', 4);
h_pend = plot3(ax, [L0 L0], [0 0], [0 L1], 'r-', 'LineWidth', 3);
h_tip  = plot3(ax, L0, 0, L1, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
h_txt  = title(ax, 't = 0.00 s | th0 = 0.0 deg | th1 = 0.0 deg');

%% 2. Animation Loop (Exact same update block we will move into App Designer)
for k = 1:length(t_vis)
    if ~isvalid(fig), break; end   % Stop cleanly if user closes window
    tic;
    
    c0 = cos(th0_v(k));  s0 = sin(th0_v(k));
    c1 = cos(th1_v(k));  s1 = sin(th1_v(k));
    
    % Forward Kinematics
    P1 = [L0 * c0, ...
          L0 * s0, ...
          0];
    P2 = P1 + [-L1 * s1 * s0, ...
                L1 * s1 * c0, ...
                L1 * c1];
            
    % Update line coordinates (fast, no redraw overhead)
    set(h_arm,  'XData', [0, P1(1)],     'YData', [0, P1(2)],     'ZData', [0, P1(3)]);
    set(h_pend, 'XData', [P1(1), P2(1)], 'YData', [P1(2), P2(2)], 'ZData', [P1(3), P2(3)]);
    set(h_tip,  'XData', P2(1),          'YData', P2(2),          'ZData', P2(3));
    set(h_txt,  'String', sprintf('t = %.2f s | th0 = %.1f deg | th1 = %.1f deg', ...
                          t_vis(k), rad2deg(th0_v(k)), rad2deg(th1_v(k))));
    
    drawnow limitrate;
    
    % Pace playback to real time
    dt_rem = (1/fps) - toc;
    if dt_rem > 0, pause(dt_rem); end
end
