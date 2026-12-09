%% ======================================================================
% Crank-Slider Mechanism : Position / Velocity / Acceleration Analysis
% Mechanics of Machinery (2103322) - run this file to get the P-V-A graphs,
% the results table (CrankSlider_PVA_results.csv) and the animation.
% Physical model : 3D Resin print
% Link lengths measured center-to-center
% ----------------------------------------------------------------------
% Coordinate system
%    - Origin = crank pivot O2 (shaft center, where the spline shaft sits)
%    - +X axis = direction from O2 toward the slider (along the rail, Frame2)
%    - +Y axis = vertical, up
%    - theta2 = crank angle measured from +X, CCW positive
% ======================================================================
clear; clc; close all;

%% Constants and Helper Functions
R90 = [0 -1; 1 0];                        % 90-degree rotation matrix
clip = @(x,lo,hi) max(lo, min(hi, x));    % Clipping function

%% Geometry (mm) - from the physical model
r = 45;      % Crank radius          O2-A (white link)
L = 90;      % Connecting rod length A-B (red link)
e = 0;       % Offset of slider line from O2 (mm)
S_design = 90;    % Design slider stroke (mm)

O2 = [0; 0];      % Fixed pivot (crank shaft)

% Sizes for drawing only (mm)
blk_w = 35; blk_h = 35;      % outer size of the slider block
bar_hw = 1.2;                % half width of the crank bar

%% Link colours (same as the prototype, the CAD model and the Simscape model)
col_ground = [0.31 0.33 0.38];   % link 1 : frame (slate grey); the joint pins are the same grey
col_crank  = [0.95 0.95 0.95];   % link 2 : crank (white, drawn with a black outline)
col_rod    = [0.69 0.07 0.11];   % link 3 : connecting rod (red)
col_slider = [0.78 0.33 0.42];   % link 4 : slider (rose pink)

%% Input Motion (must match Simulation and Physical Model)
RPM      = 30;       % Crank speed (rev/min)
theta0 = 0;          % Starting crank angle (deg)
alpha2 = 0;          % Crank angular acceleration (rad/s^2), 0 = constant RPM
n        = 361;      % Number of steps per revolution
% ---- Animation display settings (do NOT affect calculated values) ----
anim_rev_time = 6;      % Seconds per revolution ON SCREEN (smaller = faster), e.g. 2 = real time at 30 RPM
anim_fps        = 30; % Target frame rate (frames per second)
panel_every     = 3;    % Update text panels every N frames (keeps motion smooth)

omega2 = RPM * 2*pi/60;                        % rad/s
theta_sweep = deg2rad(theta0) + linspace(0, 2*pi, n);
t_sweep = (theta_sweep - theta_sweep(1)) / omega2;    % time (s)

%% Check whether the mechanism can rotate fully (Grashof for slider-crank)
if L < r + abs(e)
    error('L must be >= r + |e| for a full crank rotation');
end

% Preallocate arrays
Apos = nan(2,n);    Bpos = nan(2,n);
phi3 = nan(1,n);    w3 = nan(1,n);   a3 = nan(1,n);
xB   = nan(1,n);    vB = nan(1,n);   aB = nan(1,n);
valid = false(1,n);

%% Forward Kinematics Calculation (closed-form vector loop)
% Vector loop : r*e^(i*theta2) + L*e^(i*phi3) = xB + i*e
for k = 1:n
    th = theta_sweep(k);

    % ---------- Position ----------
    A = O2 + r*[cos(th); sin(th)];           % crank pin A
    s3 = (e - r*sin(th)) / L;                % sin(phi3)
    if abs(s3) > 1, continue; end            % physically impossible
    s3 = clip(s3, -1, 1);
    c3 = sqrt(1 - s3^2);                     % open configuration (cos > 0)
    ph = atan2(s3, c3);                      % rod angle phi3

    B = [r*cos(th) + L*c3; e];               % slider pin B

    % ---------- Velocity ----------
    % Y: r*w2*cos(th) + L*w3*cos(ph) = 0
    % X: vB = -r*w2*sin(th) - L*w3*sin(ph)
    w = -r*omega2*cos(th) / (L*c3);
    v = -r*omega2*sin(th) - L*w*s3;

    % ---------- Acceleration ----------
    a = ( r*omega2^2*sin(th) - r*alpha2*cos(th) + L*w^2*s3 ) / (L*c3);
    acc = -r*alpha2*sin(th) - r*omega2^2*cos(th) - L*a*s3 - L*w^2*c3;

    % Store valid configuration
    Apos(:,k) = A;   Bpos(:,k) = B;
    phi3(k) = ph;    w3(k) = w;   a3(k) = a;
    xB(k) = B(1);    vB(k) = v;   aB(k) = acc;
    valid(k) = true;
end

if ~any(valid)
    error('No valid configurations found');
end

%% Summary in Command Window
stroke = max(xB(valid)) - min(xB(valid));
[vmax, iv] = max(abs(vB));   [amax, ia] = max(abs(aB));

fprintf('=========== Crank-Slider Summary ===========\n');
fprintf('r = %.1f mm, L = %.1f mm, e = %.1f mm, L/r = %.2f\n', r, L, e, L/r);
fprintf('Speed        = %.1f RPM (omega2 = %.4f rad/s)\n', RPM, omega2);
fprintf('Stroke (calc)= %.3f mm   (design = %.1f mm)\n', stroke, S_design);
fprintf('xB range     = %.2f to %.2f mm\n', min(xB), max(xB));
fprintf('|vB| max     = %.2f mm/s at theta2 = %.1f deg\n', vmax, mod(rad2deg(theta_sweep(iv)),360));
fprintf('|aB| max     = %.2f mm/s^2 at theta2 = %.1f deg\n', amax, mod(rad2deg(theta_sweep(ia)),360));
fprintf('Period       = %.3f s per revolution\n', 60/RPM);
fprintf('============================================\n');

% Numerical cross-check of velocity / acceleration (finite difference)
vB_num = gradient(xB, t_sweep);
aB_num = gradient(vB, t_sweep);
fprintf('Check max|vB - d(xB)/dt| = %.3e mm/s\n',    max(abs(vB_num(3:end-2)-vB(3:end-2))));
fprintf('Check max|aB - d(vB)/dt| = %.3e mm/s^2\n', max(abs(aB_num(3:end-2)-aB(3:end-2))));

%% Figure 1 : P-V-A graphs versus crank angle
th_deg = mod(rad2deg(theta_sweep), 360);
th_plot = rad2deg(theta_sweep - theta_sweep(1)) + theta0;

figure('Name','Crank-Slider P-V-A','Color','w','Position',[80 80 900 750]);
subplot(3,1,1);
plot(th_plot, xB, 'b-', 'LineWidth', 2); grid on;
ylabel('x_B (mm)'); title('Slider Position x_B vs Crank Angle','FontWeight','bold');
xlim([th_plot(1) th_plot(end)]);
subplot(3,1,2);
plot(th_plot, vB, 'r-', 'LineWidth', 2); grid on;
ylabel('v_B (mm/s)'); title(sprintf('Slider Velocity v_B (%.0f RPM)',RPM),'FontWeight','bold');
xlim([th_plot(1) th_plot(end)]);
subplot(3,1,3);
plot(th_plot, aB, 'Color',[0 0.6 0], 'LineWidth', 2); grid on;
ylabel('a_B (mm/s^2)'); xlabel('\theta_2 (deg)');
title('Slider Acceleration a_B','FontWeight','bold');
xlim([th_plot(1) th_plot(end)]);
print(gcf, 'CrankSlider_PVA.png', '-dpng', '-r200');   % save the graphs as an image

% Export table (use the same values in Simulink / physical test)
T = table(th_deg(:), t_sweep(:), xB(:), vB(:), aB(:), rad2deg(phi3(:)), w3(:), a3(:), ...
    'VariableNames', {'theta2_deg','time_s','xB_mm','vB_mm_s','aB_mm_s2', ...
    'phi3_deg','omega3_rad_s','alpha3_rad_s2'});
writetable(T, 'CrankSlider_PVA_results.csv');

%% Figure 2 : Setup Figure and UI Controls (animation)
scr = get(0, 'ScreenSize');                 % fit the window to the screen
fig_w = min(1200, scr(3) - 80);
fig_h = min(700,  scr(4) - 130);
fig = figure('Name','Crank-Slider Kinematic Analysis','Color','w', ...
    'Position',[40 70 fig_w fig_h]);

play_button = uicontrol('Style','pushbutton','String','|| Pause', ...
    'Position',[540 10 120 40],'FontSize',14,'BackgroundColor',[0.3 1 0.3]);

% Create main plot area
ax = axes('Position',[0.08 0.12 0.68 0.82]);
hold on; axis equal; grid on;
xlabel('X (mm)','FontSize',12);
ylabel('Y (mm)','FontSize',12);
title('Crank-Slider Mechanism with Joint Paths','FontSize',14,'FontWeight','bold');

% Set axis limits
xlim([-r-20, max(xB)+blk_w/2+20]);
ylim([-r-25, r+30]);

%% Plot Static Elements
% Full path trajectories
plot(Apos(1,valid), Apos(2,valid), '--', 'LineWidth',1, 'Color',[0.5 0.5 0.5], ...
    'DisplayName','Path of crank pin A');
plot([min(xB) max(xB)], [e e], '--', 'LineWidth',1, 'Color',col_slider, ...
    'DisplayName','Path of slider pin B');

% Slider rail (Frame2) and ground hatch
rail_y = e - blk_h/2;
plot([-r-15, max(xB)+blk_w/2+15], [rail_y rail_y], '-', 'Color',col_ground, 'LineWidth', 2, ...
    'HandleVisibility','off');
for xh = -r-15:8:max(xB)+blk_w/2+10
    plot([xh xh-5], [rail_y rail_y-5], '-', 'Color',col_ground, 'LineWidth', 0.8, 'HandleVisibility','off');
end

% Stroke markers (TDC / BDC)
plot([max(xB) max(xB)], [rail_y-12 rail_y], 'k:', 'HandleVisibility','off');
plot([min(xB) min(xB)], [rail_y-12 rail_y], 'k:', 'HandleVisibility','off');
text(max(xB), rail_y-15, 'TDC', 'HorizontalAlignment','center', 'FontSize', 9);
text(min(xB), rail_y-15, 'BDC', 'HorizontalAlignment','center', 'FontSize', 9);
text((max(xB)+min(xB))/2, rail_y-15, sprintf('Stroke = %.1f mm', stroke), ...
    'HorizontalAlignment','center', 'FontSize', 9, 'FontWeight','bold');

% Fixed pivot point
scatter(O2(1), O2(2), 100, col_ground, 'filled', 'MarkerEdgeColor','k', ...
    'LineWidth',2, 'HandleVisibility','off');
text(O2(1)+3, O2(2)-5, 'O_2 (0,0)', 'FontSize',10, 'FontWeight','bold', 'Color','k');

%% Initialize Dynamic Plot Elements
h_crank = patch([nan nan nan nan],[nan nan nan nan], col_crank, ...
    'EdgeColor','k', 'LineWidth',1.2, ...
    'DisplayName','Crank O_2-A (r)');
h_rod    = plot([nan nan],[nan nan], '-', 'Color',col_rod, 'LineWidth',6, ...
    'DisplayName','Connecting rod A-B (L)');
h_block = patch([nan nan nan nan],[nan nan nan nan], col_slider, ...
    'FaceAlpha',0.85, 'EdgeColor','k', 'LineWidth',1.5, 'DisplayName','Slider');
h_path_A = plot(nan, nan, 'k-', 'LineWidth',2, 'DisplayName','Current path A');
h_path_B = plot(nan, nan, '-', 'Color',col_slider, 'LineWidth',2, 'DisplayName','Current path B');
h_vel    = quiver(nan, nan, nan, nan, 0, 'Color',[0 0.6 0], 'LineWidth',2, ...
    'MaxHeadSize',2, 'DisplayName','v_B (scaled)');
h_curr_A = scatter(nan, nan, 150, col_ground, 'filled', 'MarkerEdgeColor','k', ...
    'LineWidth',2, 'DisplayName','Joint A');
h_curr_B = scatter(nan, nan, 150, col_ground, 'filled', 'MarkerEdgeColor','k', ...
    'LineWidth',2, 'DisplayName','Joint B');

v_scale = 0.4 * r / max(abs(vB));     % arrow length scale (drawing only)

%% Create Information Panels
% Force ratio display (on graph)
xl = xlim; yl = ylim;
txt_ratio = text(xl(1)+5, yl(2)-5, '', 'FontSize',12, 'FontWeight','bold', ...
    'BackgroundColor',[1 1 0.8], 'EdgeColor','k', 'Margin',5, ...
    'HorizontalAlignment','left', 'VerticalAlignment','top');

% Coordinates panel (outside graph)
ann_coords = annotation('textbox', [0.78 0.475 0.20 0.19], ...
    'String','', 'FontSize',10, 'FontWeight','bold', 'FitBoxToText','off', 'Margin',6, ...
    'BackgroundColor','w', 'EdgeColor','k', 'LineWidth',1.5, ...
    'HorizontalAlignment','left', 'VerticalAlignment','top', 'Interpreter','none');

% Kinematics panel (outside graph)
ann_kin = annotation('textbox', [0.78 0.245 0.20 0.215], ...
    'String','', 'FontSize',10, 'FitBoxToText','off', 'Margin',6, 'BackgroundColor',[0.95 1 0.95], ...
    'EdgeColor','k', 'LineWidth',1.5, 'HorizontalAlignment','left', ...
    'VerticalAlignment','top', 'FontName','Courier', 'Interpreter','none');

% Virtual work analysis panel (outside graph)
ann_vwork = annotation('textbox', [0.78 0.04 0.20 0.19], ...
    'String','', 'FontSize',10, 'FitBoxToText','off', 'Margin',6, 'BackgroundColor',[0.95 0.95 1], ...
    'EdgeColor','k', 'LineWidth',1.5, 'HorizontalAlignment','left', ...
    'VerticalAlignment','top', 'FontName','Courier', 'Interpreter','none');

% Legend (outside graph)
legend('Location','northeast', 'FontSize',9, 'Position',[0.78 0.68 0.20 0.29]);

%% Animation Loop (smooth: constant frame rate + constant angle step)
is_playing = true;
set(play_button, 'UserData', is_playing);
set(play_button, 'Callback', @(src,evt) togglePlayPause(src));

F_in    = 10;                                    % Input force at crank pin (N)
step    = (n-1) / (anim_rev_time * anim_fps);    % index step per frame (constant)
frame_dt = 1 / anim_fps;                         % time per frame (s)
pos     = 0;                                     % continuous frame position
frame   = 0;
clk     = tic;
t_next = toc(clk);

while ishandle(fig)
    % Check play/pause state
    if ~get(play_button,'UserData')
        while ishandle(fig) && ~get(play_button,'UserData')
            pause(0.05);
        end
        t_next = toc(clk);        % restart frame clock after pause
        continue;
    end

    % Constant angle step every frame -> smooth rotation
    kk = 1 + mod(round(pos), n-1);
    pos = pos + step;
    frame = frame + 1;
    if ~valid(kk), continue; end

    % Previous step (for virtual work); step 1 wraps to the end of the revolution
    kp = kk - 1; if kp < 1, kp = n - 1; end

    % Get current joint positions
    A = Apos(:,kk);
    B = Bpos(:,kk);

    upd_panel = (mod(frame, panel_every) == 0);

    %% Virtual Work Analysis
    % F_in * dS_A = F_out * dx_B     (no friction, massless links)
    dS_A = r * abs(theta_sweep(2) - theta_sweep(1));
    dx_B = Bpos(1,kk) - Bpos(1,kp);
    if abs(dx_B) > 1e-6
        F_out = F_in * abs(dS_A / dx_B);   F_ratio = F_out / F_in;
    else
        F_out = Inf; F_ratio = Inf;       % dead center
    end
    if upd_panel
        set(ann_vwork, 'String', sprintf( ...
            ['Virtual Work Analysis:\n' ...
            '----------------------\n' ...
            'dS_A   = %7.3f mm\n' ...
            'dx_B   = %7.3f mm\n' ...
            'F_in   = %7.2f N\n' ...
            'F_out = %7.2f N'], ...
            dS_A, dx_B, F_in, F_out));
    end

    %% Update Mechanism Visualization
    nA = bar_hw * R90 * (A - O2) / r;            % half-width vector, normal to the crank
    Pc = [O2+nA, A+nA, A-nA, O2-nA];             % corners of the crank bar
    set(h_crank, 'XData', Pc(1,:), 'YData', Pc(2,:));
    set(h_rod,   'XData', [A(1) B(1)], 'YData', [A(2) B(2)]);
    set(h_block, 'XData', B(1) + blk_w/2*[-1 1 1 -1], ...
        'YData', B(2) + blk_h/2*[-1 -1 1 1]);
    set(h_vel, 'XData', B(1), 'YData', B(2)+blk_h/2+5, ...
        'UData', vB(kk)*v_scale, 'VData', 0);

    %% Update information displays
    if upd_panel
        if isfinite(F_ratio)
            set(txt_ratio, 'String', sprintf('F_{out}/F_{in} = %.3f', F_ratio));
        else
            set(txt_ratio, 'String', 'F_{out}/F_{in} = \infty (dead center)');
        end
        set(ann_coords, 'String', sprintf( ...
            ['Joint Coordinates:\n----------------------\n' ...
            'theta2 = %6.1f deg\nX_A = %6.1f mm\nY_A = %6.1f mm\nX_B = %6.1f mm'], ...
            th_deg(kk), A(1), A(2), B(1)));
        set(ann_kin, 'String', sprintf( ...
            ['Kinematics (%.0f RPM):\n----------------------\n' ...
            't      = %7.3f s\n' ...
            'phi3   = %7.2f deg\n' ...
            'w3     = %7.3f rad/s\n' ...
            'v_B    = %7.1f mm/s\n' ...
            'a_B    = %7.1f mm/s2'], ...
            RPM, t_sweep(kk), rad2deg(phi3(kk)), w3(kk), vB(kk), aB(kk)));
    end

    %% Update path traces (restart every revolution)
    set(h_path_A, 'XData', Apos(1,1:kk), 'YData', Apos(2,1:kk));
    set(h_path_B, 'XData', Bpos(1,1:kk), 'YData', Bpos(2,1:kk));
    set(h_curr_A, 'XData', A(1), 'YData', A(2));
    set(h_curr_B, 'XData', B(1), 'YData', B(2));

    drawnow;

    % Frame pacing: wait until the next frame time (steady speed)
    t_next = t_next + frame_dt;
    wait_t = t_next - toc(clk);
    if wait_t > 0
        pause(wait_t);
    else
        t_next = toc(clk);      % PC too slow: do not try to catch up (no jumps)
    end
end

%% Callback Functions
function togglePlayPause(btn)
    current_state = get(btn, 'UserData');
    if current_state
        set(btn, 'UserData', false);
        set(btn, 'String', '> Play');
        set(btn, 'BackgroundColor', [1 0.3 0.3]);
    else
        set(btn, 'UserData', true);
        set(btn, 'String', '|| Pause');
        set(btn, 'BackgroundColor', [0.3 1 0.3]);
    end
end
