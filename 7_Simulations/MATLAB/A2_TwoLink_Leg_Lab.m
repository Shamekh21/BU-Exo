%% A2 - Simulation Lab: Two-link leg model (MAM 433 Biomechatronic)
%  Team: Mahmoud Mohamed Shamekh, Mohamed Abdeltawab Youssef,
%        Omar Mostafa Shokran, Omar Atef Abdelsamie
%
%  What this script does (follows Lecture 02, slide 42, part 4.2):
%   1. Forward kinematics of a planar thigh + shank model
%   2. Inverse kinematics: the two solutions (knee forward / knee back)
%   3. Real swing-phase motion from OpenSim IK -> filter -> velocity, acc.
%   4. Inverse dynamics two ways (closed-form Lagrange and Newton-Euler)
%   5. Joint power (+ generation / - absorption)
%   6. Static check: zero motion must give the pure gravity torque
%   7. Comparison with OpenSim Inverse Dynamics in the same swing phase
%
%  Run: press F5 (or type A2_TwoLink_Leg_Lab in the Command Window).
%  Needs only base MATLAB (R2016b or newer). Also runs in GNU Octave.

clear; clc; close all;
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, 'helpers'));
outDir = fullfile(here, 'results');
if ~exist(outDir, 'dir'), mkdir(outDir); end

%% 0. Subject and segment parameters ------------------------------------
M = 72.6;          % body mass of OpenSim subject01 [kg]
H = 1.8034;        % height of subject01 [m]
P = winter_leg_params(M, H);
fprintf('=== Segment parameters (Winter tables), M = %.1f kg, H = %.2f m ===\n', M, H);
fprintf('Thigh      : L = %.3f m, m = %.2f kg, lc = %.3f m, Ic = %.4f kg.m^2\n', P.L1, P.m1, P.lc1, P.I1);
fprintf('Shank+foot : L = %.3f m, m = %.2f kg, lc = %.3f m, Ic = %.4f kg.m^2\n\n', P.L2, P.m2, P.lc2, P.I2);

u  = @(th) [sin(th), -cos(th)];       % unit vector of a segment (row)
fk = @(q1,q2) deal(P.L1*u(q1), P.L1*u(q1) + P.L2*u(q1+q2));   % [knee, ankle]

%% 1. Forward kinematics --------------------------------------------------
poses = [  0   0;      % standing
          25 -10;      % early swing
          30 -60;      % mid swing (max knee flexion)
          25  -2];     % terminal swing (knee extended)
names = {'Standing', 'Early swing', 'Mid swing', 'Terminal swing'};
f1 = figure('Name', 'FK', 'Color', 'w');
hold on; axis equal; grid on;
clr = lines(size(poses,1));
for i = 1:size(poses,1)
    q = deg2rad(poses(i,:));
    [K, A] = fk(q(1), q(2));
    plot([0 K(1) A(1)], [0 K(2) A(2)], '-o', 'LineWidth', 2.5, 'Color', clr(i,:), ...
         'MarkerFaceColor', clr(i,:));
    fprintf('FK %-15s hip=%5.1f knee=%6.1f deg -> ankle at (%.3f, %.3f) m\n', ...
            names{i}, poses(i,1), poses(i,2), A(1), A(2));
end
plot(0, 0, 'ks', 'MarkerSize', 12, 'MarkerFaceColor', 'k');
legend(names, 'Location', 'southwest');
xlabel('x forward [m]'); ylabel('y up [m]');
title('Forward kinematics of the two-link leg (hip at origin)');
print(f1, fullfile(outDir, 'A2_fig1_forward_kinematics.png'), '-dpng', '-r150');

%% 2. Inverse kinematics: two solutions -----------------------------------
target = [0.25, -0.80];            % desired ankle position [m]
x = target(1); y = target(2);
c2 = (x^2 + y^2 - P.L1^2 - P.L2^2) / (2*P.L1*P.L2);
if abs(c2) > 1, error('Target is outside the reachable workspace.'); end
q2sol = [-acos(c2), acos(c2)];     % knee flexed (human) / knee hyper-extended
fprintf('\n=== Inverse kinematics, target ankle = (%.2f, %.2f) m ===\n', x, y);
f2 = figure('Name', 'IK', 'Color', 'w'); hold on; axis equal; grid on;
style = {'-o', '--o'};  lab = cell(1,2);
for s = 1:2
    q2 = q2sol(s);
    % angle of the target from the downward vertical, minus the inner angle
    q1 = atan2(x, -y) - atan2(P.L2*sin(q2), P.L1 + P.L2*cos(q2));
    [K, A] = fk(q1, q2);
    err = norm(A - target);
    plot([0 K(1) A(1)], [0 K(2) A(2)], style{s}, 'LineWidth', 2.5);
    if s == 1
        lab{s} = sprintf('Solution 1 (knee forward, human): hip %.1f, knee %.1f deg', rad2deg(q1), rad2deg(q2));
    else
        lab{s} = sprintf('Solution 2 (knee backward): hip %.1f, knee %.1f deg', rad2deg(q1), rad2deg(q2));
    end
    fprintf('%s | FK check error = %.2e m\n', lab{s}, err);
end
plot(x, y, 'rx', 'MarkerSize', 14, 'LineWidth', 2);
plot(0, 0, 'ks', 'MarkerSize', 12, 'MarkerFaceColor', 'k');
legend([lab, {'Target'}], 'Location', 'southoutside');
xlabel('x forward [m]'); ylabel('y up [m]');
title('Inverse kinematics has two solutions');
print(f2, fullfile(outDir, 'A2_fig2_inverse_kinematics.png'), '-dpng', '-r150');

%% 3. Real swing-phase motion from OpenSim ---------------------------------
ikFile = fullfile(here, '..', 'OpenSim_Gait2392', 'subject01_walk1_ik.mot');
if ~exist(ikFile, 'file'), ikFile = fullfile(here, 'data', 'subject01_walk1_ik.mot'); end
[D, lbl] = read_opensim_file(ikFile);
t    = col(D, lbl, 'time');
fs   = round(1/mean(diff(t)));             % 60 Hz motion capture
% The time stamps in the file are rounded to 1 ms (0.016 / 0.017 s steps).
% Differentiating with those rounded steps adds false jitter, so we rebuild
% an exact uniform time base at the true sampling rate.
t    = t(1) + (0:numel(t)-1)'/fs;
qHip = deg2rad(col(D, lbl, 'pelvis_tilt') + col(D, lbl, 'hip_flexion_r')); % thigh vs vertical
qKn  = deg2rad(col(D, lbl, 'knee_angle_r'));

% Real marker data always carries noise. To show the effect clearly we add
% a small, repeatable 0.3 deg high-frequency error (like marker jitter).
noise = deg2rad(0.3)*(sin(2*pi*17*t) + 0.6*sin(2*pi*23*t + 1) + 0.4*sin(2*pi*11*t + 2));
qRaw  = [qHip qKn] + [noise noise];

% filter the WHOLE trial first (avoids edge effects), then cut the swing
qFilt = bw_filtfilt(qRaw, fs, 6);
qdF   = central_diff(qFilt, t);   qddF = central_diff(qdF, t);
qdR   = central_diff(qRaw,  t);   qddR = central_diff(qdR, t);

tTO = 1.4100; tHS = 1.8533;       % right toe-off and heel strike (from GRF)
sw  = t >= tTO & t <= tHS;
ts  = t(sw);  pct = (ts - tTO)/(tHS - tTO)*100;
q = qFilt(sw,:); qd = qdF(sw,:); qdd = qddF(sw,:);
fprintf('\nSwing phase: %.3f s to %.3f s (%d frames at %.0f Hz)\n', tTO, tHS, nnz(sw), fs);

f3 = figure('Name', 'Filtering', 'Color', 'w');
subplot(2,1,1);
plot(t, rad2deg(qRaw(:,2)), 'Color', [.7 .7 .7], 'LineWidth', 1.5); hold on;
plot(t, rad2deg(qFilt(:,2)), 'b', 'LineWidth', 1.5); grid on;
ylabel('Knee angle [deg]'); legend('Raw IK + 0.3 deg marker noise', 'Filtered 6 Hz'); title('Why we filter before differentiating');
subplot(2,1,2);
plot(t, qddR(:,2), 'Color', [.7 .7 .7], 'LineWidth', 1); hold on;
plot(t, qddF(:,2), 'b', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Knee acc. [rad/s^2]'); legend('From raw', 'From filtered');
print(f3, fullfile(outDir, 'A2_fig3_filtering.png'), '-dpng', '-r150');
fprintf('Peak |knee acceleration|: raw %.0f rad/s^2  vs  filtered %.0f rad/s^2\n', ...
        max(abs(qddR(:,2))), max(abs(qddF(:,2))));

%% 4. Inverse dynamics: two independent methods ----------------------------
[tauL, Gs] = twolink_dynamics(q, qd, qdd, P);   % Lagrange closed form
tauNE      = twolink_newton_euler(q, qd, qdd, P);
diffMax    = max(abs(tauL(:) - tauNE(:)));
fprintf('\nLagrange vs Newton-Euler max difference = %.2e N.m  -> %s\n', ...
        diffMax, pass_fail(diffMax < 1e-9));

%% 5. Joint power -------------------------------------------------------
Pw = tauL .* qd;                                   % P = tau * omega
f4 = figure('Name', 'Swing dynamics', 'Color', 'w');
ttl = {'Hip (thigh)', 'Knee'};
for j = 1:2
    subplot(3,2,j);   plot(pct, rad2deg(q(:,j)), 'k', 'LineWidth', 2); grid on;
    title(ttl{j}); ylabel('Angle [deg]');
    subplot(3,2,j+2); plot(pct, tauL(:,j), 'b', 'LineWidth', 2); hold on;
    plot(pct, Gs(:,j), '--', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.5); grid on;
    ylabel('Torque [N.m]'); legend('Total', 'Gravity part', 'Location', 'best');
    subplot(3,2,j+4); hold on; grid on;
    pPos = max(Pw(:,j), 0); pNeg = min(Pw(:,j), 0);
    area(pct, pPos, 'FaceColor', [0.2 0.65 0.3], 'EdgeColor', 'none');
    area(pct, pNeg, 'FaceColor', [0.85 0.3 0.25], 'EdgeColor', 'none');
    plot(pct, Pw(:,j), 'k', 'LineWidth', 1.2);
    ylabel('Power [W]'); xlabel('% of swing');
end
print(f4, fullfile(outDir, 'A2_fig4_swing_torque_power.png'), '-dpng', '-r150');
Wpos = trapz(ts, max(Pw,0)); Wneg = trapz(ts, min(Pw,0));
fprintf('\nSwing work  hip: +%.2f J / %.2f J    knee: +%.2f J / %.2f J\n', Wpos(1), Wneg(1), Wpos(2), Wneg(2));
fprintf('(The knee mostly ABSORBS energy in swing: it brakes the shank before heel strike.)\n');

%% 6. Static check: zero velocity and acceleration -------------------------
qs  = deg2rad([90 0; 30 -45; 0 0]);               % horizontal leg, mixed, standing
z   = zeros(size(qs));
tS  = twolink_dynamics(qs, z, z, P);
% hand calculation for the horizontal leg (q1 = 90 deg, knee straight)
hand1 = (P.m1*P.lc1 + P.m2*(P.L1 + P.lc2))*P.g;
hand2 = P.m2*P.lc2*P.g;
fprintf('\n=== Static check (qd = qdd = 0) ===\n');
fprintf('Horizontal leg: model hip %.2f, knee %.2f N.m | hand calc hip %.2f, knee %.2f N.m -> %s\n', ...
        tS(1,1), tS(1,2), hand1, hand2, pass_fail(abs(tS(1,1)-hand1) < 1e-9 && abs(tS(1,2)-hand2) < 1e-9));
fprintf('Standing leg  : hip %.2e, knee %.2e N.m (must be zero) -> %s\n', tS(3,1), tS(3,2), ...
        pass_fail(all(abs(tS(3,:)) < 1e-9)));

%% 7. Compare with OpenSim Inverse Dynamics (same swing) -------------------
idFile = fullfile(here, '..', 'OpenSim_Gait2392', 'ResultsID_FullStride', 'ID_full_stride.sto');
if ~exist(idFile, 'file'), idFile = fullfile(here, 'data', 'ID_full_stride.sto'); end
[Di, li] = read_opensim_file(idFile);
ti = col(Di, li, 'time');
kOS = interp1(ti, col(Di, li, 'knee_angle_r_moment'), ts);
hOS = interp1(ti, col(Di, li, 'hip_flexion_r_moment'), ts);
f5 = figure('Name', 'Validation', 'Color', 'w');
subplot(1,2,1); plot(pct, tauL(:,1), 'b', pct, hOS, 'r--', 'LineWidth', 2); grid on;
title('Hip'); xlabel('% of swing'); ylabel('Moment [N.m]'); legend('Two-link (fixed hip)', 'OpenSim ID');
subplot(1,2,2); plot(pct, tauL(:,2), 'b', pct, kOS, 'r--', 'LineWidth', 2); grid on;
title('Knee'); xlabel('% of swing'); legend('Two-link (fixed hip)', 'OpenSim ID');
print(f5, fullfile(outDir, 'A2_fig5_validation_vs_opensim.png'), '-dpng', '-r150');
ok = ~isnan(kOS);
rK = corr_coef(tauL(ok,2), kOS(ok));
rmsK = sqrt(mean((tauL(ok,2) - kOS(ok)).^2));
fprintf('\nKnee moment vs OpenSim in swing: r = %.3f, RMS difference = %.2f N.m\n', rK, rmsK);
fprintf('Differences come from the fixed-hip assumption (the real hip accelerates)\n');
fprintf('and from the 3-D, multi-segment OpenSim model.\n');

%% Export results for the report -------------------------------------------
T = [ts pct rad2deg(q) qd tauL Pw kOS hOS];
fid = fopen(fullfile(outDir, 'A2_swing_results.csv'), 'w');
fprintf(fid, 'time_s,pct_swing,hip_deg,knee_deg,hip_vel_rads,knee_vel_rads,hip_tau_Nm,knee_tau_Nm,hip_power_W,knee_power_W,knee_tau_opensim_Nm,hip_tau_opensim_Nm\n');
fprintf(fid, [repmat('%.6f,', 1, 11) '%.6f\n'], T');
fclose(fid);
fprintf('\nAll figures and A2_swing_results.csv saved in: %s\n', outDir);
