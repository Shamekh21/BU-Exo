%% A1 - Exoskeleton knee joint: impedance control + safety monitor
%  MAM 433 Biomechatronic - Fall 26-27
%
%  Shows three things for the A1 report and presentation:
%   1. CONTROLLER: joint-level impedance control (PD + model feedforward)
%      makes the exoskeleton knee follow a real gait trajectory (OpenSim).
%   2. ACTUATOR LIMITS: commanded torque stays under the motor+gearbox
%      limit computed in A2_OpenSim_Results_Analysis.m.
%   3. RISK CONTROL (ISO 14971, hazard #1 "unintended joint motion"):
%      the knee encoder freezes at t = 2.2 s. A redundancy check against
%      the IMU-based knee angle detects the fault and switches the joint to
%      a safe locked state. The script reports the detection time.
%
%  Model: knee joint of a paralysed user (no muscle torque).
%    J*qdd = tau_exo - d(t) - b*qd
%  d(t) is the load the exo must overcome (gravity, inertia coupling and
%  ground reaction) taken from OpenSim inverse dynamics, so perfect
%  tracking needs tau_exo = OpenSim knee moment.
%  Fixed-step RK4 at 1 kHz (the controller rate). Base MATLAB only.

clear; clc; close all;
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, 'helpers'));
outDir = fullfile(here, 'results');
if ~exist(outDir, 'dir'), mkdir(outDir); end

%% 1. Reference gait cycle (OpenSim subject01, right knee) ----------------
osDir  = fullfile(here, '..', 'OpenSim_Gait2392');
[IK, lk] = read_opensim_file(pick(fullfile(osDir, 'subject01_walk1_ik.mot'), fullfile(here, 'data', 'subject01_walk1_ik.mot')));
[ID, li] = read_opensim_file(pick(fullfile(osDir, 'ResultsID_FullStride', 'ID_full_stride.sto'), fullfile(here, 'data', 'ID_full_stride.sto')));
fsIK = round(1/mean(diff(col(IK, lk, 'time'))));
tik  = col(IK, lk, 'time');  tik = tik(1) + (0:numel(tik)-1)'/fsIK;
qk   = bw_filtfilt(deg2rad(col(IK, lk, 'knee_angle_r')), fsIK, 6);
tHS1 = 0.6183; tHS2 = 1.8533; Tst = tHS2 - tHS1;     % one right stride

nStride = 3;                                        % simulate 3 strides
dt  = 1e-3;  t = (0:dt:nStride*Tst)';  n = numel(t);
tc  = tHS1 + mod(t, Tst);                           % time inside the stride
% repeat the stride; the 6 Hz filter below smooths the joins between strides
qr_raw = interp1(tik, qk, tc, 'pchip');
qr  = bw_filtfilt(qr_raw, 1/dt, 6);                 % smooth the stride joints
qrd = central_diff(qr, t);  qrdd = central_diff(qrd, t);
tauBio = interp1(col(ID, li, 'time'), col(ID, li, 'knee_angle_r_moment'), tc, 'pchip');
tauBio = bw_filtfilt(tauBio, 1/dt, 6) * (100/72.6);  % scale subject01 (72.6 kg) to the 100 kg design user

%% 2. Plant, actuator and controller parameters ---------------------------
P   = winter_leg_params(100, 1.80);                 % 100 kg design user
J   = P.I2 + P.m2*P.lc2^2 + 0.06;                   % shank+foot+exo link about knee
b   = 0.8;                                          % joint damping [N.m.s/rad]
d   = tauBio - J*qrdd - b*qrd;                      % load seen by the exo
Tmax  = 115;                                        % knee design torque (A2 analysis)
tauAct = 0.004;                                     % motor current loop lag [s]
Kp  = 900;  Kd = 40;                                % impedance (stiffness, damping)
ffGain = 0.85;                                      % feedforward from an imperfect model

% safety monitor
tFault  = 2.2;           % encoder freezes here
thrDeg  = 5;             % allowed encoder vs IMU mismatch [deg]
thrTime = 0.010;         % must persist this long [s]
imuNoiseDeg = 0.8;       % IMU-based knee angle is noisier than the encoder

% mechanical end stops of the exo knee (risk control for hazard #2)
qMin = deg2rad(-110);  qMax = deg2rad(2);  Ks = 5000;  Bs = 60;
stopT = @(q, qd) -Ks*min(q - qMin, 0) - Ks*max(q - qMax, 0) - Bs*qd*((q < qMin) || (q > qMax));

%% 3. Simulation (two runs: without and with the safety monitor) ----------
runs = {'No safety monitor', 'With safety monitor'};
res  = struct();
for r = 1:2
    x = [qr(1); qrd(1)];   tauM = 0;   mode = 0;   cnt = 0;   tDet = NaN; qHold = 0;
    X = zeros(n,2); TAU = zeros(n,1); ENC = zeros(n,1); MODE = zeros(n,1);
    encFrozen = NaN;
    for k = 1:n
        % --- sensors
        if t(k) >= tFault
            if isnan(encFrozen), encFrozen = x(1); end
            qEnc = encFrozen;                       % encoder stuck
        else
            qEnc = x(1);
        end
        qImu = x(1) + deg2rad(imuNoiseDeg)*sin(2*pi*13*t(k) + 0.7);  % repeatable "noise"
        % --- safety monitor (redundant sensing)
        if r == 2 && mode == 0
            if abs(qEnc - qImu) > deg2rad(thrDeg), cnt = cnt + dt; else, cnt = 0; end
            if cnt >= thrTime
                mode = 1; tDet = t(k); qHold = qImu;
            end
        end
        % --- controller (impedance + feedforward)
        if mode == 0
            e  = qr(k) - qEnc;
            ed = qrd(k) - (x(2));                   % velocity from motor side
            if t(k) >= tFault, ed = qrd(k) - 0; end % frozen encoder -> zero velocity
            tauCmd = Kp*e + Kd*ed + ffGain*(J*qrdd(k) + b*qrd(k) + d(k));
        else                                        % SAFE STATE: lock and damp
            tauCmd = 3*Kp*(qHold - qImu) - 4*Kd*x(2) + ffGain*d(k);
        end
        tauCmd = max(-Tmax, min(Tmax, tauCmd));     % actuator saturation
        % --- RK4 on [q; qd] with first-order actuator lag
        f = @(xx, tm) [xx(2); (tm - d(k) - b*xx(2) + stopT(xx(1), xx(2)))/J];
        tauM = tauM + dt/tauAct*(tauCmd - tauM);
        k1 = f(x, tauM); k2 = f(x + dt/2*k1, tauM); k3 = f(x + dt/2*k2, tauM); k4 = f(x + dt*k3, tauM);
        x  = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
        X(k,:) = x'; TAU(k) = tauM; ENC(k) = qEnc; MODE(k) = mode;
    end
    res(r).q = X(:,1); res(r).tau = TAU; res(r).mode = MODE; res(r).tDet = tDet;
end

%% 4. Results ------------------------------------------------------------
pre = t < tFault;
eR  = rad2deg(res(2).q(pre) - qr(pre));
fprintf('=== Knee exoskeleton control (100 kg user, %d strides) ===\n', nStride);
fprintf('Tracking RMS error before fault : %.2f deg (max %.2f deg)\n', sqrt(mean(eR.^2)), max(abs(eR)));
fprintf('Peak exo torque before fault    : %.1f N.m (limit %.0f N.m)\n', max(abs(res(2).tau(pre))), Tmax);
fprintf('Required biological peak         : %.1f N.m\n', max(abs(tauBio)));
fprintf('\nEncoder fault injected at %.3f s\n', tFault);
fprintf('Fault detected at %.3f s  ->  detection time %.0f ms -> %s\n', res(2).tDet, ...
        1000*(res(2).tDet - tFault), pass_fail(res(2).tDet - tFault < 0.100));
post = t > tFault + 0.3;
drift1 = max(abs(rad2deg(res(1).q(post) - qr(post))));
hitStop = any(res(1).q(post) <= qMin + deg2rad(0.5) | res(1).q(post) >= qMax - deg2rad(0.5));
fprintf('Without monitor: knee leaves the planned path by up to %.1f deg', drift1);
if hitStop, fprintf(' and is driven into the mechanical end stop'); end
fprintf('\n');
q2 = rad2deg(res(2).q(post));
fprintf('With monitor   : knee held within %.2f deg of the lock angle (safe state)\n', max(q2) - min(q2));

f1 = figure('Name', 'Exo knee control', 'Color', 'w', 'Position', [80 80 1000 720]);
subplot(3,1,1);
plot(t, rad2deg(qr), 'k', 'LineWidth', 2.5); hold on;
plot(t, rad2deg(res(1).q), 'r--', 'LineWidth', 1.5);
plot(t, rad2deg(res(2).q), 'b', 'LineWidth', 1.5);
yl = [-90 20]; ylim(yl); plot([tFault tFault], yl, 'm:', 'LineWidth', 1.5);
grid on; ylabel('Knee angle [deg]');
legend('Reference (OpenSim)', runs{1}, runs{2}, 'Encoder fault', 'Location', 'southwest');
title('Exoskeleton knee: impedance control and encoder-fault safety monitor');
subplot(3,1,2);
plot(t, tauBio, 'k', 'LineWidth', 2); hold on; plot(t, res(2).tau, 'b', 'LineWidth', 1.2);
plot([t(1) t(end)], [Tmax Tmax], 'r:', [t(1) t(end)], -[Tmax Tmax], 'r:', 'LineWidth', 1.2);
grid on; ylabel('Torque [N.m]'); legend('Required (OpenSim)', 'Exo motor', 'Actuator limit', 'Location', 'southwest');
subplot(3,1,3);
stairs(t, res(2).mode, 'b', 'LineWidth', 2); ylim([-0.2 1.2]); grid on;
set(gca, 'YTick', [0 1], 'YTickLabel', {'Normal', 'Safe lock'});
xlabel('Time [s]'); ylabel('Mode');
print(f1, fullfile(outDir, 'A1_fig_knee_control_safety.png'), '-dpng', '-r150');

fid = fopen(fullfile(outDir, 'A1_control_results.csv'), 'w');
fprintf(fid, 'time_s,q_ref_deg,q_nomonitor_deg,q_monitor_deg,tau_required_Nm,tau_exo_Nm,mode\n');
step = 5;   % write every 5 ms
fprintf(fid, '%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d\n', ...
        [t(1:step:end) rad2deg(qr(1:step:end)) rad2deg(res(1).q(1:step:end)) ...
         rad2deg(res(2).q(1:step:end)) tauBio(1:step:end) res(2).tau(1:step:end) res(2).mode(1:step:end)]');
fclose(fid);
fprintf('\nSaved A1_fig_knee_control_safety.png and A1_control_results.csv\n');
