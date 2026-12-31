function ExoDigitalTwin
%EXODIGITALTWIN  BU-Exo Digital Twin - interactive gait + exoskeleton simulator
%
%  MAM 433 Biomechatronic, Fall 2026-27.  Run:  >> ExoDigitalTwin
%
%  What it does (live, while the legs walk on screen):
%   * Human model : walking data from OpenSim (subject01), scaled to the
%                   height and mass you choose with the sliders.
%   * Exoskeleton : knee motor + harmonic drive + impedance controller,
%                   simulated at 1 kHz (RK4). Change Kp, Kd, torque limit,
%                   gear ratio and assistance level and see the effect.
%   * Structure   : bending stress in the shank upright and its safety
%                   factor, from the upright width/thickness sliders
%                   (calibrated to our FEA: peak = 1.43 x nominal).
%   * Power       : motor speed and torque, electrical power, battery state.
%   * Safety      : "Inject encoder fault" freezes the knee encoder; the
%                   redundant IMU monitor detects it and locks the joint.
%   * 3D twin     : every frame the state is sent over UDP (port 5005) to
%                   ExoTwin3D.py, which moves the OpenSim model with the
%                   exoskeleton in real time ("Open 3D twin" button).
%   * Export      : "Export to OpenSim" writes the simulated motion as a
%                   .mot file to play on subject01_exo.osim in OpenSim.
%                   "Live IMU" reads a real knee angle from an Arduino
%                   (see ..\..\Arduino_IMU_Knee\) so the twin mirrors a real joint.
%
%  Base MATLAB only (R2019b or newer for the Live IMU serialport mode).

    here = fileparts(mfilename('fullpath'));
    addpath(fullfile(here, '..', 'helpers'));
    S = init_state(here);

    % ------------------------------------------------------------- figure
    C = S.col;
    fig = figure('Name', 'BU-Exo Digital Twin  |  MAM 433', 'NumberTitle', 'off', 'Color', C.bg, ...
                 'Units', 'pixels', 'Position', [40 40 1500 860], 'MenuBar', 'none', 'ToolBar', 'figure', ...
                 'CloseRequestFcn', @(src, evt) on_close(src));
    S.fig = fig;

    % title bar
    uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0 0.955 1 0.045], ...
        'String', '  BU-Exo Digital Twin  |  OpenSim gait  +  1 kHz exo control  +  live 3D', ...
        'BackgroundColor', C.navy, 'ForegroundColor', [1 1 1], 'FontSize', 13, 'FontWeight', 'bold', 'HorizontalAlignment', 'left');

    % ------------------------------------------------------------- controls panel
    pnl = uipanel(fig, 'Units', 'normalized', 'Position', [0.005 0.01 0.205 0.94], 'Title', 'Parameters', ...
                  'BackgroundColor', C.panel, 'FontWeight', 'bold', 'FontSize', 10);
    defs = { % tag,         label,                   min,   max,  value, fmt
        'height',  'Height [m]',                1.50,  2.00, 1.80, '%.2f';
        'mass',    'Body mass [kg]',            45,    110,  72.6, '%.1f';
        'speed',   'Speed factor',              0.5,   1.4,  1.0,  '%.2f';
        'assist',  'Assistance [%]',            0,     100,  100,  '%.0f';
        'kp',      'Kp [N.m/rad]',              100,   2500, 900,  '%.0f';
        'kd',      'Kd [N.m.s/rad]',            5,     120,  40,   '%.0f';
        'tmax',    'Torque limit [N.m]',        40,    160,  115,  '%.0f';
        'gear',    'Gear ratio N',              50,    160,  100,  '%.0f';
        'width',   'Upright width [mm]',        16,    50,   36,   '%.0f';
        'thick',   'Thickness [mm]',            3,     10,   6,    '%.1f'};
    S.ctrl = struct();
    n = size(defs, 1);
    for i = 1:n
        y = 0.968 - i*0.066;
        uicontrol(pnl, 'Style', 'text', 'Units', 'normalized', 'Position', [0.04 y+0.026 0.66 0.03], ...
            'String', defs{i,2}, 'BackgroundColor', C.panel, 'HorizontalAlignment', 'left', 'FontSize', 9);
        lab = uicontrol(pnl, 'Style', 'text', 'Units', 'normalized', 'Position', [0.68 y+0.026 0.28 0.03], ...
            'String', sprintf(defs{i,6}, defs{i,5}), 'BackgroundColor', C.panel, 'HorizontalAlignment', 'right', ...
            'FontWeight', 'bold', 'FontSize', 9, 'ForegroundColor', C.teal);
        sl = uicontrol(pnl, 'Style', 'slider', 'Units', 'normalized', 'Position', [0.04 y 0.92 0.028], ...
            'Min', defs{i,3}, 'Max', defs{i,4}, 'Value', defs{i,5}, 'Tag', defs{i,1}, ...
            'Callback', @(src, evt) on_param(fig));
        S.ctrl.(defs{i,1}) = struct('slider', sl, 'label', lab, 'fmt', defs{i,6});
    end
    by = 0.238; bh = 0.043;
    S.btnRun   = uicontrol(pnl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.04 by 0.44 bh], 'String', 'Start', ...
        'FontWeight', 'bold', 'BackgroundColor', C.green, 'ForegroundColor', [1 1 1], 'Callback', @(s, e) on_run(fig));
    uicontrol(pnl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.52 by 0.44 bh], 'String', 'Reset', ...
        'Callback', @(s, e) on_reset(fig));
    S.btnFault = uicontrol(pnl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.04 by-0.055 0.92 bh], ...
        'String', 'Inject encoder fault', 'BackgroundColor', C.amber, 'ForegroundColor', [1 1 1], 'FontWeight', 'bold', ...
        'Callback', @(s, e) on_fault(fig));
    S.btn3D = uicontrol(pnl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.04 by-0.110 0.92 bh], ...
        'String', 'Open 3D twin (OpenSim model, live)', 'FontWeight', 'bold', 'BackgroundColor', C.navy, ...
        'ForegroundColor', [1 1 1], 'Callback', @(s, e) on_open3d(fig));
    uicontrol(pnl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.04 by-0.165 0.45 bh], ...
        'String', 'Export .mot', 'Callback', @(s, e) on_export(fig));
    uicontrol(pnl, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.51 by-0.165 0.45 bh], ...
        'String', 'Snapshot', 'Callback', @(s, e) on_snapshot(fig));
    uicontrol(pnl, 'Style', 'text', 'Units', 'normalized', 'Position', [0.04 by-0.205 0.30 0.03], 'String', 'Port:', ...
        'BackgroundColor', C.panel, 'HorizontalAlignment', 'left');
    S.edPort = uicontrol(pnl, 'Style', 'edit', 'Units', 'normalized', 'Position', [0.22 by-0.212 0.30 0.04], 'String', 'COM3');
    S.btnLive = uicontrol(pnl, 'Style', 'togglebutton', 'Units', 'normalized', 'Position', [0.55 by-0.212 0.41 0.04], ...
        'String', 'Live IMU: off', 'Callback', @(s, e) on_live(fig));

    % ------------------------------------------------------------- animation axes
    S.axAnim = axes('Parent', fig, 'Units', 'normalized', 'Position', [0.235 0.30 0.30 0.62], 'Color', [1 1 1]);
    hold(S.axAnim, 'on'); axis(S.axAnim, 'equal'); box(S.axAnim, 'on');
    set(S.axAnim, 'XTick', [], 'YTick', []);
    title(S.axAnim, 'Sagittal view (treadmill)', 'FontSize', 10);
    plot(S.axAnim, [-1 1], [0 0], '-', 'Color', [0.55 0.6 0.65], 'LineWidth', 2);
    S.g.legL  = plot(S.axAnim, nan, nan, '-o', 'Color', [0.70 0.68 0.62], 'LineWidth', 6, 'MarkerSize', 5, 'MarkerFaceColor', [0.7 0.68 0.62]);
    S.g.legR  = plot(S.axAnim, nan, nan, '-o', 'Color', [0.86 0.83 0.75], 'LineWidth', 7, 'MarkerSize', 6, 'MarkerFaceColor', [0.86 0.83 0.75]);
    S.g.trunk = plot(S.axAnim, nan, nan, '-', 'Color', [0.80 0.77 0.70], 'LineWidth', 10);
    S.g.head  = plot(S.axAnim, nan, nan, 'o', 'MarkerSize', 26, 'MarkerFaceColor', [0.86 0.83 0.75], 'MarkerEdgeColor', [0.6 0.6 0.6]);
    S.g.exoL  = plot(S.axAnim, nan, nan, '-', 'Color', C.teal*0.75, 'LineWidth', 3);
    S.g.exoR  = plot(S.axAnim, nan, nan, '-', 'Color', C.teal, 'LineWidth', 4);
    S.g.cuffR = plot(S.axAnim, nan, nan, '-', 'Color', C.teal, 'LineWidth', 7);
    S.g.motL  = plot(S.axAnim, nan, nan, 'o', 'MarkerSize', 12, 'MarkerFaceColor', [0.15 0.17 0.2], 'MarkerEdgeColor', C.teal*0.75);
    S.g.motR  = plot(S.axAnim, nan, nan, 'o', 'MarkerSize', 15, 'MarkerFaceColor', [0.15 0.17 0.2], 'MarkerEdgeColor', C.teal, 'LineWidth', 2);
    S.g.tauArrow = plot(S.axAnim, nan, nan, '-', 'Color', C.amber, 'LineWidth', 3);
    xlim(S.axAnim, [-0.9 0.9]); ylim(S.axAnim, [-0.05 2.05]);

    % ------------------------------------------------------------- status tiles
    tiles = {'mode', 'MODE'; 'tau', 'Exo torque'; 'rpm', 'Motor speed'; 'sf', 'Upright SF'; 'bat', 'Battery'; 'err', 'Tracking error'};
    S.tile = struct();
    for i = 1:size(tiles, 1)
        x = 0.235 + mod(i-1, 3)*0.101; y = 0.155 - floor((i-1)/3)*0.135;
        uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [x y+0.085 0.097 0.028], 'String', tiles{i,2}, ...
            'BackgroundColor', C.panel, 'ForegroundColor', C.muted, 'FontSize', 8);
        S.tile.(tiles{i,1}) = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [x y+0.01 0.097 0.077], ...
            'String', '-', 'BackgroundColor', C.panel, 'ForegroundColor', C.navy, 'FontSize', 11, 'FontWeight', 'bold');
    end

    % ------------------------------------------------------------- live plots
    pos = {[0.585 0.765 0.40 0.160], [0.585 0.530 0.40 0.160], [0.585 0.295 0.40 0.160], [0.585 0.060 0.40 0.160]};
    ttl = {'Right knee angle [deg]', 'Exoskeleton knee torque [N.m]', 'Shank upright peak stress [MPa]', 'Joint mechanical power [W]'};
    for i = 1:4
        S.ax(i) = axes('Parent', fig, 'Units', 'normalized', 'Position', pos{i}, 'Box', 'on', 'XGrid', 'on', 'YGrid', 'on', ...
                       'FontSize', 8, 'Color', [1 1 1]);
        hold(S.ax(i), 'on'); title(S.ax(i), ttl{i}, 'FontSize', 9); xlim(S.ax(i), [0 100]);
    end
    xlabel(S.ax(4), '% gait cycle');
    S.p.qref  = plot(S.ax(1), nan, nan, 'k-', 'LineWidth', 1.5);
    S.p.qexo  = plot(S.ax(1), nan, nan, '-', 'Color', C.teal, 'LineWidth', 2);
    S.p.treq  = plot(S.ax(2), nan, nan, 'k--', 'LineWidth', 1.2);
    S.p.texo  = plot(S.ax(2), nan, nan, '-', 'Color', C.teal, 'LineWidth', 2);
    S.p.tlimU = plot(S.ax(2), [0 100], [1 1]*115, 'r:', 'LineWidth', 1.2);
    S.p.tlimL = plot(S.ax(2), [0 100], -[1 1]*115, 'r:', 'LineWidth', 1.2);
    S.p.sig   = plot(S.ax(3), nan, nan, '-', 'Color', C.amber, 'LineWidth', 2);
    S.p.fat   = plot(S.ax(3), [0 100], [1 1]*S.mat.fatigue, '-.', 'Color', [0.75 0.2 0.2], 'LineWidth', 1);
    S.p.pkn   = plot(S.ax(4), nan, nan, '-', 'Color', C.teal, 'LineWidth', 1.8);
    S.p.phip  = plot(S.ax(4), nan, nan, '-', 'Color', C.navy, 'LineWidth', 1.4);
    for i = 1:4, S.p.cur(i) = plot(S.ax(i), [0 0], [-1e3 1e3], '-', 'Color', [0.8 0.3 0.3 ], 'LineWidth', 0.8); end
    legend(S.ax(1), {'reference', 'exo knee'}, 'Location', 'southwest', 'FontSize', 7);
    legend(S.ax(2), {'required', 'motor', 'limit'}, 'Location', 'southwest', 'FontSize', 7);
    legend(S.ax(3), {'peak (Kt = 1.43)', 'fatigue strength'}, 'Location', 'northwest', 'FontSize', 7);
    legend(S.ax(4), {'knee', 'hip'}, 'Location', 'southwest', 'FontSize', 7);
    if ~S.isOctave
        for i = 1:4, lg = get(S.ax(i), 'Legend'); if ~isempty(lg), set(lg, 'AutoUpdate', 'off'); end, end
        set(S.ax, 'XLimMode', 'manual', 'YLimMode', 'manual');
    end
    ylim(S.ax(1), [-100 20]); ylim(S.ax(3), [0 220]); ylim(S.ax(4), [-250 250]);

    S.msg = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.235 0.005 0.33 0.03], ...
        'String', 'Press Start. Move any slider at any time.', 'BackgroundColor', C.bg, 'ForegroundColor', C.muted, ...
        'HorizontalAlignment', 'left', 'FontSize', 9);

    setappdata(fig, 'S', S);
    rebuild(fig);
    draw_frame(fig);
end

% ======================================================================
function S = init_state(here)
    S.here = here;
    S.col = struct('bg', [0.95 0.96 0.97], 'panel', [0.93 0.95 0.96], 'navy', [0.075 0.137 0.227], ...
                   'teal', [0.043 0.478 0.514], 'amber', [0.76 0.48 0.0], 'green', [0.18 0.54 0.27], ...
                   'red', [0.75 0.22 0.17], 'muted', [0.42 0.47 0.52]);
    S.mat = struct('yield', 503, 'fatigue', 159, 'Kt', 1.43);   % Al 7075-T6, FEA calibration
    S.isOctave = exist('OCTAVE_VERSION', 'builtin') ~= 0;
    osDir = fullfile(here, '..', '..', 'OpenSim_Gait2392');
    ikF = pick(fullfile(osDir, 'subject01_walk1_ik.mot'), fullfile(here, '..', 'data', 'subject01_walk1_ik.mot'));
    idF = pick(fullfile(osDir, 'ResultsID_FullStride', 'ID_full_stride.sto'), fullfile(here, '..', 'data', 'ID_full_stride.sto'));
    [IK, lk] = read_opensim_file(ikF);
    [ID, li] = read_opensim_file(idF);
    fs = round(1/mean(diff(col(IK, lk, 'time'))));
    t  = col(IK, lk, 'time'); t = t(1) + (0:numel(t)-1)'/fs;
    names = {'pelvis_tilt', 'pelvis_ty', 'hip_flexion_r', 'knee_angle_r', 'ankle_angle_r', 'hip_flexion_l', 'knee_angle_l', 'ankle_angle_l'};
    raw = zeros(numel(t), numel(names));
    for k = 1:numel(names), raw(:,k) = col(IK, lk, names{k}); end
    raw = bw_filtfilt(raw, fs, 6);
    S.tHS = [0.6183 1.8533];                     % right heel strikes (from GRF)
    S.T0  = diff(S.tHS);                         % stride time of subject01 [s]
    gc = linspace(0, 1, 401)';                   % stride resolution
    tq = S.tHS(1) + gc*S.T0;
    S.gc = gc*100;
    S.kin = interp1(t, raw, tq, 'pchip');        % deg (pelvis_ty in m)
    S.kinNames = names;
    tid = col(ID, li, 'time');
    S.Mknee0 = interp1(tid, col(ID, li, 'knee_angle_r_moment'), tq, 'pchip');
    S.Mhip0  = interp1(tid, col(ID, li, 'hip_flexion_r_moment'), tq, 'pchip');
    S.M0 = 72.6; S.H0 = 1.8034;
    S.ikFull = IK; S.ikLabels = lk; S.ikFile = ikF; S.osDir = osDir;
    S.running = false; S.fault = false; S.locked = false; S.tFault = NaN; S.tDet = NaN;
    S.live = false; S.serial = [];
    S.battery = 1.0; S.capWh = 150; S.strides = 0;
    S.frame = 0;
    % UDP link to the 3D twin (Java is always available in MATLAB)
    S.udp = [];
    try
        S.udp.sock = javaObject('java.net.DatagramSocket');
        S.udp.addr = javaMethod('getByName', 'java.net.InetAddress', '127.0.0.1');
        S.udp.port = 5005;
    catch
        S.udp = [];
    end
end

% ======================================================================
function v = pv(S, tag)
    v = get(S.ctrl.(tag).slider, 'Value');
end

function rebuild(fig)
% recompute everything that depends on the sliders (one stride, 1 kHz)
    S = getappdata(fig, 'S');
    for f = fieldnames(S.ctrl)'
        c = S.ctrl.(f{1}); set(c.label, 'String', sprintf(c.fmt, get(c.slider, 'Value')));
    end
    H = pv(S, 'height'); M = pv(S, 'mass'); spd = pv(S, 'speed');
    P = winter_leg_params(M, H);
    S.P = P; S.H = H; S.M = M;
    S.T  = S.T0/spd;                                   % stride time
    S.dt = 1e-3;
    S.tt = (0:S.dt:S.T)';
    gq = S.tt/S.T*100;
    qr  = deg2rad(interp1(S.gc, S.kin(:,4), gq, 'pchip'));
    qrd = central_diff(qr, S.tt);  qrdd = central_diff(qrd, S.tt);
    % moments: scale with body mass; inertial part grows with speed^2
    kM = M/S.M0;
    Mk = interp1(S.gc, S.Mknee0, gq, 'pchip')*kM;
    Mh = interp1(S.gc, S.Mhip0, gq, 'pchip')*kM;
    J  = P.I2 + P.m2*P.lc2^2 + 0.06;               % shank+foot+exo link about the knee
    b  = 0.8;
    inert = J*qrdd;                                 % speed-dependent part
    Mk = Mk + (spd^2 - 1)*inert;                    % crude speed correction of the inertial term
    S.qr = qr; S.qrd = qrd; S.qrdd = qrdd; S.J = J; S.b = b;
    S.Mreq = pv(S, 'assist')/100*Mk;               % torque the exo must provide
    S.d    = S.Mreq - J*qrdd - b*qrd;               % load seen by the exo joint
    S.Mhip = Mh;
    S.qhipd = central_diff(deg2rad(interp1(S.gc, S.kin(:,3), gq, 'pchip')), S.tt);
    % vertical offset so that the lowest foot point over the stride touches the floor
    Lf = 0.152*H*0.55; ymin = inf;
    for j = 1:8:numel(S.gc)
        kin = S.kin(j,:); tl = deg2rad(kin(1)); yH = kin(2)*H/S.H0;
        [~, yr] = leg_points([tl + deg2rad(kin(3)), deg2rad(kin(4)), deg2rad(kin(5))], P, Lf, yH);
        [~, yl] = leg_points([tl + deg2rad(kin(6)), deg2rad(kin(7)), deg2rad(kin(8))], P, Lf, yH);
        ymin = min([ymin, yr, yl]);
    end
    S.yOff = -ymin;
    if ~isfield(S, 'x') || isempty(S.x), S = reset_sim(S); end
    set(S.p.tlimU, 'YData', [1 1]*pv(S, 'tmax')); set(S.p.tlimL, 'YData', -[1 1]*pv(S, 'tmax'));
    ylim(S.ax(2), [-1.3 1.3]*pv(S, 'tmax'));
    S.par = struct('Kp', pv(S, 'kp'), 'Kd', pv(S, 'kd'), 'Tmax', pv(S, 'tmax'), 'N', pv(S, 'gear'), ...
                   'w', pv(S, 'width')/1000, 'th', pv(S, 'thick')/1000, 'assist', pv(S, 'assist')/100);
    S.gq = S.tt/S.T*100;
    S.ip = 1:10:numel(S.tt);                        % plot every 10 ms
    setappdata(fig, 'S', S);
end

function S = reset_sim(S)
    S.k = 1; S.x = [S.qr(1); S.qrd(1)]; S.tauM = 0; S.time = 0; S.qImuF = S.qr(1);
    S.fault = false; S.locked = false; S.encFrozen = NaN; S.cnt = 0; S.tFault = NaN; S.tDet = NaN; S.qHold = 0;
    N = numel(S.tt);
    S.hist = struct('q', nan(N,1), 'tau', nan(N,1), 'sig', nan(N,1), 'pk', nan(N,1), 'ph', nan(N,1));
    S.battery = 1.0; S.strides = 0;
end

% ======================================================================
function S = step_sim(S, nSteps)
% advance the 1 kHz exoskeleton knee model by nSteps
    Kp = S.par.Kp; Kd = S.par.Kd; Tmax = S.par.Tmax; Ngear = S.par.N;
    w = S.par.w; th = S.par.th; assist = S.par.assist;
    tauAct = 0.004; ff = 0.85; dt = S.dt;
    qMin = deg2rad(-110); qMax = deg2rad(2); Ks = 5000; Bs = 60;
    N = numel(S.tt);
    for i = 1:nSteps
        k = S.k;
        % ----- sensors (encoder may be frozen; IMU is noisy but independent)
        if S.fault
            if isnan(S.encFrozen), S.encFrozen = S.x(1); end
            qEnc = S.encFrozen; wEnc = 0;
        else
            qEnc = S.x(1); wEnc = S.x(2);
        end
        qImuRaw = S.x(1) + deg2rad(0.8)*sin(2*pi*13*S.time + 0.7);
        S.qImuF = S.qImuF + dt/0.03*(qImuRaw - S.qImuF);        % smoothed IMU angle (used to hold the lock)
        qImu = qImuRaw;                                         % raw IMU angle for the fault monitor
        if S.live && ~isempty(S.serial)
            qref = S.liveAngle; qrefd = 0;
        else
            qref = S.qr(k); qrefd = S.qrd(k);
        end
        % ----- safety monitor: encoder vs IMU
        if ~S.locked
            if abs(qEnc - qImu) > deg2rad(5), S.cnt = S.cnt + dt; else, S.cnt = 0; end
            if S.cnt >= 0.010, S.locked = true; S.tDet = S.time; S.qHold = S.qImuF; end
        end
        % ----- controller
        if ~S.locked
            tauCmd = Kp*(qref - qEnc) + Kd*(qrefd - wEnc) + ff*(S.J*S.qrdd(k) + S.b*S.qrd(k) + S.d(k));
        else
            tauCmd = 2*Kp*(S.qHold - S.qImuF) - 3*Kd*S.x(2) + ff*S.d(k);
        end
        tauCmd = max(-Tmax, min(Tmax, tauCmd));
        S.tauM = S.tauM + dt/tauAct*(tauCmd - S.tauM);
        % ----- plant (RK4) with mechanical end stops
        pr = [S.tauM, S.d(k), S.b, S.J, qMin, qMax, Ks, Bs];
        k1 = rhs(S.x, pr); k2 = rhs(S.x + dt/2*k1, pr); k3 = rhs(S.x + dt/2*k2, pr); k4 = rhs(S.x + dt*k3, pr);
        S.x = S.x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
        % ----- derived quantities
        Mroot = abs(S.tauM)*(0.200 - 0.060)/0.200;          % bending moment 60 mm from axis
        sig   = S.mat.Kt*6*Mroot/(th*w^2)/1e6;               % peak stress [MPa]
        pk = S.tauM*S.x(2);
        ph = S.Mhip(k)*assist*S.qhipd(k);
        Pel = max(pk, 0)/0.56 + max(ph, 0)/0.56 + 15/2;      % per leg: knee + hip motors, electronics share
        S.battery = max(0, S.battery - 2*Pel*dt/3600/S.capWh);
        S.hist.q(k) = S.x(1); S.hist.tau(k) = S.tauM; S.hist.sig(k) = sig; S.hist.pk(k) = pk; S.hist.ph(k) = ph;
        S.rpm = abs(S.x(2))*Ngear*60/(2*pi);
        S.motorT = abs(S.tauM)/(Ngear*0.7);
        S.sigNow = sig;
        S.time = S.time + dt;
        S.k = k + 1;
        if S.k > N                                          % next stride
            S.k = 1; S.strides = S.strides + 1;
            S.lastHist = S.hist;
            S.hist = struct('q', nan(N,1), 'tau', nan(N,1), 'sig', nan(N,1), 'pk', nan(N,1), 'ph', nan(N,1));
        end
    end
end

function dx = rhs(x, pr)
% knee joint plant: J qdd = tau_motor - load - b qd + end-stop torque
    q = x(1); w = x(2);
    stop = -pr(7)*min(q - pr(5), 0) - pr(7)*max(q - pr(6), 0);
    if q < pr(5) || q > pr(6), stop = stop - pr(8)*w; end
    dx = [w; (pr(1) - pr(2) - pr(3)*w + stop)/pr(4)];
end

% ======================================================================
function draw_frame(fig)
    S = getappdata(fig, 'S');
    C = S.col; P = S.P; k = min(S.k, numel(S.tt));
    g = S.tt(k)/S.T*100;
    kin = interp1(S.gc, S.kin, g, 'pchip');
    tilt = deg2rad(kin(1));
    yH = kin(2)*S.H/S.H0 + S.yOff;                     % pelvis height (scaled, feet on floor)
    Lf = 0.152*S.H*0.55;                               % visible foot length
    % right leg uses the simulated exo knee angle, left leg uses the data
    qR = [tilt + deg2rad(kin(3)), S.x(1), deg2rad(kin(5))];
    qL = [tilt + deg2rad(kin(6)), deg2rad(kin(7)), deg2rad(kin(8))];
    [xr, yr, kr] = leg_points(qR, P, Lf, yH);
    [xl, yl, kl] = leg_points(qL, P, Lf, yH);
    set(S.g.legR, 'XData', xr, 'YData', yr); set(S.g.legL, 'XData', xl, 'YData', yl);
    Ht = 0.30*S.H;  set(S.g.trunk, 'XData', [0, -Ht*sin(tilt)], 'YData', [yH, yH + Ht*cos(tilt)]);
    set(S.g.head, 'XData', -(Ht + 0.12)*sin(tilt), 'YData', yH + (Ht + 0.12)*cos(tilt));
    % exoskeleton: uprights 0.30 m above / below the knee, actuator at the knee
    exoC = C.teal; if S.locked, exoC = C.red; end
    [ex, ey] = exo_points(kr, qR); set(S.g.exoR, 'XData', ex, 'YData', ey, 'Color', exoC);
    [ex, ey] = exo_points(kl, qL); set(S.g.exoL, 'XData', ex, 'YData', ey);
    cx = kr(1) + 0.20*[sin(qR(1)) sin(qR(1))] + 0.05*[-cos(qR(1)) 0];
    set(S.g.cuffR, 'XData', [kr(1)+0.2*sin(qR(1))-0.05*cos(qR(1)), kr(1)+0.2*sin(qR(1))], ...
                   'YData', [kr(2)-0.2*cos(qR(1))-0.05*sin(qR(1)), kr(2)-0.2*cos(qR(1))], 'Color', exoC); %#ok<NASGU>
    set(S.g.motR, 'XData', kr(1), 'YData', kr(2), 'MarkerEdgeColor', exoC);
    set(S.g.motL, 'XData', kl(1), 'YData', kl(2));
    % torque arrow (arc length proportional to torque)
    a = linspace(0, sign(S.tauM)*min(abs(S.tauM)/120, 1)*1.6*pi, 30);
    set(S.g.tauArrow, 'XData', kr(1) + 0.075*cos(a + qR(1)), 'YData', kr(2) + 0.075*sin(a + qR(1)));

    sigMax = max([S.hist.sig; 0]);
    sf = S.mat.yield/max(sigMax, 1e-9);
    send_udp(S, g, sf);

    % live plots at ~10 Hz, decimated to 10 ms (keeps the window fluid)
    S.frame = S.frame + 1; setappdata(fig, 'S', S);
    if mod(S.frame, 3) == 1 || ~S.running
        ip = S.ip; gq = S.gq(ip);
        set(S.p.qref, 'XData', gq, 'YData', rad2deg(S.qr(ip)));
        set(S.p.qexo, 'XData', gq, 'YData', rad2deg(S.hist.q(ip)), 'Color', exoC);
        set(S.p.treq, 'XData', gq, 'YData', S.Mreq(ip));
        set(S.p.texo, 'XData', gq, 'YData', S.hist.tau(ip));
        set(S.p.sig,  'XData', gq, 'YData', S.hist.sig(ip));
        set(S.p.pkn,  'XData', gq, 'YData', S.hist.pk(ip));
        set(S.p.phip, 'XData', gq, 'YData', S.hist.ph(ip));
    end
    for i = 1:4, set(S.p.cur(i), 'XData', [g g]); end
    if ~(mod(S.frame, 6) == 1 || ~S.running)          % text tiles at ~5 Hz
        if S.isOctave, drawnow; else, drawnow limitrate; end
        return
    end

    % tiles
    if S.locked, mstr = 'SAFE LOCK'; mc = C.red; elseif S.fault, mstr = 'FAULT'; mc = C.amber; else, mstr = 'NORMAL'; mc = C.green; end
    if S.live, mstr = [mstr ' (IMU)']; end
    set(S.tile.mode, 'String', mstr, 'ForegroundColor', mc);
    set(S.tile.tau, 'String', sprintf('%.0f N.m', S.tauM));
    rpm = 0; if isfield(S, 'rpm'), rpm = S.rpm; end
    set(S.tile.rpm, 'String', sprintf('%.0f rpm', rpm));
    sfC = C.green; if sf < 2, sfC = C.red; elseif sf < 3, sfC = C.amber; end
    if sigMax > 0.5, sfs = sprintf('%.1f', sf); else, sfs = '-'; end
    set(S.tile.sf, 'String', sfs, 'ForegroundColor', sfC);
    set(S.tile.bat, 'String', sprintf('%.1f %%', 100*S.battery));
    e = rad2deg(S.x(1) - S.qr(k));
    set(S.tile.err, 'String', sprintf('%.2f deg', abs(e)));
    if S.locked
        set(S.msg, 'String', sprintf('Encoder fault at %.3f s detected in %.0f ms -> joint locked (ISO 14971 risk control H1).', ...
            S.tFault, 1000*(S.tDet - S.tFault)), 'ForegroundColor', C.red);
    end
    if S.isOctave, drawnow; else, drawnow limitrate; end
end

function [x, y, knee] = leg_points(q, P, Lf, yH)
    hip = [0 yH];
    knee = hip + P.L1*[sin(q(1)), -cos(q(1))];
    ank  = knee + P.L2*[sin(q(1)+q(2)), -cos(q(1)+q(2))];
    toe  = ank + Lf*[cos(q(1)+q(2)+q(3)), sin(q(1)+q(2)+q(3))];
    heel = ank - 0.25*Lf*[cos(q(1)+q(2)+q(3)), sin(q(1)+q(2)+q(3))];
    x = [hip(1) knee(1) ank(1) heel(1) toe(1) ank(1)];
    y = [hip(2) knee(2) ank(2) heel(2) toe(2) ank(2)];
end

function [x, y] = exo_points(knee, q)
    up = knee + 0.30*[-sin(q(1)), cos(q(1))];
    dn = knee + 0.30*[sin(q(1)+q(2)), -cos(q(1)+q(2))];
    x = [up(1) knee(1) dn(1)]; y = [up(2) knee(2) dn(2)];
end

% ======================================================================
function on_param(fig)
    S = getappdata(fig, 'S');
    keep = S.x; kk = S.k; fault = S.fault; locked = S.locked; bat = S.battery;
    rebuild(fig);
    S = getappdata(fig, 'S');
    S.x = keep; S.k = min(kk, numel(S.tt)); S.fault = fault; S.locked = locked; S.battery = bat;
    N = numel(S.tt);
    S.hist = struct('q', nan(N,1), 'tau', nan(N,1), 'sig', nan(N,1), 'pk', nan(N,1), 'ph', nan(N,1));
    setappdata(fig, 'S', S);
    if ~S.running, draw_frame(fig); end
end

function on_run(fig)
    S = getappdata(fig, 'S');
    S.running = ~S.running;
    if S.running
        set(S.btnRun, 'String', 'Pause', 'BackgroundColor', S.col.red);
        set(S.msg, 'String', 'Running. Move any slider at any time.', 'ForegroundColor', S.col.muted);
    else
        set(S.btnRun, 'String', 'Start', 'BackgroundColor', S.col.green);
        set(S.msg, 'String', 'Paused. Press Start to continue.', 'ForegroundColor', S.col.muted);
    end
    setappdata(fig, 'S', S);
    if S.running, run_loop(fig); end
end

function run_loop(fig)
    frameDt = 1/30;
    nTest = str2double(getenv('EXOTWIN_TEST'));   % automated self-test (not used normally)
    frame = 0; tLast = tic;
    while ishandle(fig)
        S = getappdata(fig, 'S');
        if ~S.running, break; end
        frame = frame + 1;
        if ~isnan(nTest)
            if frame == round(0.6*nTest), on_fault(fig); S = getappdata(fig, 'S'); end
            if frame >= nTest
                fprintf('SELFTEST strides=%d locked=%d detect_ms=%.0f battery=%.4f maxSig=%.1f\n', S.strides, S.locked, ...
                        1000*(S.tDet - S.tFault), S.battery, max([S.hist.sig; 0]));
                S.running = false; setappdata(fig, 'S', S); on_snapshot(fig); on_export(fig); break;
            end
        end
        if S.live, S = read_live(S); end
        % real time: advance the 1 kHz model by exactly the wall-clock time elapsed
        if frame == 1 || isnan(nTest), elapsed = toc(tLast); else, elapsed = frameDt; end
        if frame == 1, elapsed = frameDt; end
        tLast = tic;
        nSteps = max(1, min(100, round(elapsed/S.dt)));
        S = step_sim(S, nSteps);
        setappdata(fig, 'S', S);
        draw_frame(fig);
        pause(max(0.001, frameDt - toc(tLast)));
    end
end

function on_reset(fig)
    S = getappdata(fig, 'S');
    S = reset_sim(S);
    set(S.msg, 'String', 'Reset. Press Start.', 'ForegroundColor', S.col.muted);
    setappdata(fig, 'S', S);
    draw_frame(fig);
end

function on_fault(fig)
    S = getappdata(fig, 'S');
    if S.fault
        S.fault = false; S.locked = false; S.encFrozen = NaN; S.cnt = 0;
        set(S.btnFault, 'String', 'Inject encoder fault', 'BackgroundColor', S.col.amber);
        set(S.msg, 'String', 'Fault cleared, joint released.', 'ForegroundColor', S.col.muted);
    else
        S.fault = true; S.tFault = S.time;
        set(S.btnFault, 'String', 'Clear fault / release lock', 'BackgroundColor', S.col.red);
        set(S.msg, 'String', 'Encoder frozen. Safety monitor comparing encoder with IMU...', 'ForegroundColor', S.col.amber);
    end
    setappdata(fig, 'S', S);
end

function on_export(fig)
    try
        out = do_export(fig);
        S = getappdata(fig, 'S');
        if ~isempty(out) && isempty(getenv('EXOTWIN_TEST'))
            msgbox({'Motion saved for OpenSim:', out, '', 'In OpenSim: File > Open Model > subject01_exo.osim', ...
                    'then File > Load Motion > ExoTwin_motion.mot and press Play.'}, 'Export to OpenSim');
        end
    catch err
        S = getappdata(fig, 'S');
        set(S.msg, 'String', ['Export failed: ' err.message], 'ForegroundColor', S.col.red);
        errordlg(err.message, 'Export to OpenSim');
    end
end

function out = do_export(fig)
% writes the full IK trial with the RIGHT knee replaced by the last simulated stride
    out = '';
    S = getappdata(fig, 'S');
    H = S.hist; if isfield(S, 'lastHist') && any(isnan(H.q)), H = S.lastHist; end
    if all(isnan(H.q))
        set(S.msg, 'String', 'Press Start and let it walk a little before exporting.', 'ForegroundColor', S.col.amber);
        if isempty(getenv('EXOTWIN_TEST')), warndlg('Press Start and let the model walk a little first.', 'Export'); end
        return;
    end
    D = S.ikFull; lab = S.ikLabels;
    t = D(:,1); fs = round(1/mean(diff(t))); t = t(1) + (0:numel(t)-1)'/fs;
    jr = find(strcmp(lab, 'knee_angle_r'));
    inS = t >= S.tHS(1) & t <= S.tHS(2);
    gsim = S.tt/S.T*100; ok = ~isnan(H.q);
    qsim = rad2deg(interp1(gsim(ok), H.q(ok), (t(inS) - S.tHS(1))/S.T0*100, 'linear', 'extrap'));
    D(inS, jr) = qsim;
    out = fullfile(S.osDir, 'ExoTwin_motion.mot');
    if ~exist(S.osDir, 'dir'), out = fullfile(S.here, 'ExoTwin_motion.mot'); end
    fid = fopen(out, 'w');
    fprintf(fid, 'ExoTwin_motion\nversion=1\nnRows=%d\nnColumns=%d\ninDegrees=yes\nendheader\n', size(D,1), size(D,2));
    fprintf(fid, '%s\t', lab{1:end-1}); fprintf(fid, '%s\n', lab{end});
    fprintf(fid, [repmat('%.8f\t', 1, size(D,2)-1) '%.8f\n'], D');
    fclose(fid);
    set(S.msg, 'String', ['Saved ' out ' -> OpenSim: open subject01_exo.osim, File > Load Motion'], 'ForegroundColor', S.col.green);
end

function on_snapshot(fig)
    S = getappdata(fig, 'S');
    stamp = datestr(now, 'yyyymmdd_HHMMSS');
    outDir = fullfile(S.here, 'snapshots'); if ~exist(outDir, 'dir'), mkdir(outDir); end
    print(fig, fullfile(outDir, ['twin_' stamp '.png']), '-dpng', '-r130');
    H = S.hist; gq = S.tt/S.T*100;
    fid = fopen(fullfile(outDir, ['twin_' stamp '.csv']), 'w');
    fprintf(fid, '# H=%.2f m, M=%.1f kg, speed=%.2f, assist=%.0f%%, Kp=%.0f, Kd=%.0f, Tmax=%.0f, N=%.0f, w=%.0f mm, t=%.1f mm\n', ...
        S.H, S.M, pv(S,'speed'), pv(S,'assist'), pv(S,'kp'), pv(S,'kd'), pv(S,'tmax'), pv(S,'gear'), pv(S,'width'), pv(S,'thick'));
    fprintf(fid, 'pct_gc,q_ref_deg,q_exo_deg,tau_req_Nm,tau_exo_Nm,sigma_peak_MPa,P_knee_W,P_hip_W\n');
    fprintf(fid, '%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n', [gq rad2deg(S.qr) rad2deg(H.q) S.Mreq H.tau H.sig H.pk H.ph]');
    fclose(fid);
    set(S.msg, 'String', ['Snapshot saved in ' outDir], 'ForegroundColor', S.col.green);
end

function on_live(fig)
% Live IMU mode: the reference knee angle comes from a real sensor (Arduino)
    S = getappdata(fig, 'S');
    if get(S.btnLive, 'Value') == 1
        try
            S.serial = serialport(get(S.edPort, 'String'), 115200, 'Timeout', 0.05);
            configureTerminator(S.serial, 'LF');
            S.live = true; S.liveAngle = S.qr(S.k);
            set(S.btnLive, 'String', 'Live IMU: ON');
            set(S.msg, 'String', 'Live IMU connected: the twin follows the real knee.', 'ForegroundColor', S.col.green);
        catch err
            set(S.btnLive, 'Value', 0);
            set(S.msg, 'String', ['Live IMU not available: ' err.message], 'ForegroundColor', S.col.red);
        end
    else
        S.live = false; S.serial = [];
        set(S.btnLive, 'String', 'Live IMU: off');
    end
    setappdata(fig, 'S', S);
end

function S = read_live(S)
    try
        while S.serial.NumBytesAvailable > 0
            ln = readline(S.serial);
            v = sscanf(char(ln), 'KNEE,%f');
            if ~isempty(v), S.liveAngle = deg2rad(-abs(v(1))); end   % flexion is negative
        end
    catch
    end
end

function send_udp(S, g, sf)
% state packet for the 3D twin (ExoTwin3D.py):  EXO,phase,knee,tau,rpm,sigma,SF,mode,battery
    if isempty(S.udp), return; end
    mode = 0; if S.fault, mode = 1; end; if S.locked, mode = 2; end
    rpm = 0; if isfield(S, 'rpm'), rpm = S.rpm; end
    sig = 0; if isfield(S, 'sigNow'), sig = S.sigNow; end
    sf = min(sf, 99);
    str = sprintf('EXO,%.2f,%.3f,%.2f,%.0f,%.2f,%.2f,%d,%.4f\n', g, rad2deg(S.x(1)), S.tauM, rpm, sig, sf, mode, S.battery);
    try
        b = int8(double(str));
        pkt = javaObject('java.net.DatagramPacket', b, numel(b), S.udp.addr, S.udp.port);
        S.udp.sock.send(pkt);
    catch
    end
end

function on_open3d(fig)
% starts the Python 3D twin next to this file (needs: pip install opensim pyvista)
    S = getappdata(fig, 'S');
    py = fullfile(S.here, 'ExoTwin3D.py');
    if ispc
        bat = fullfile(S.here, 'RUN_3D_TWIN.bat');     % finds Python, installs opensim/pyvista once
        cmd = sprintf('start "BU-Exo 3D twin" "%s"', bat);
    else
        cmd = sprintf('python3 "%s" &', py);
    end
    status = system(cmd);
    if status ~= 0
        set(S.msg, 'String', 'Could not start Python. Open a terminal and run: python ExoTwin3D.py', 'ForegroundColor', S.col.red);
    else
        set(S.msg, 'String', '3D twin starting (first start takes ~10 s). It follows this window live.', 'ForegroundColor', S.col.green);
    end
end

function on_close(fig)
    S = getappdata(fig, 'S');
    if ~isempty(S), S.running = false; S.serial = []; setappdata(fig, 'S', S); end
    delete(fig);
end
