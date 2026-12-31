%% A2 + A1 - OpenSim results: joint moments, power, and actuator specification
%  MAM 433 Biomechatronic - Fall 26-27
%
%  Input : OpenSim Inverse Kinematics (.mot), Inverse Dynamics (.sto)
%          and ground reaction forces (.mot) of subject01 (Gait2392 model).
%          If you ran OpenSim yourself, the script uses YOUR results in
%          ..\OpenSim_Gait2392\ ; otherwise it uses the copies in .\data\
%
%  Output: 1. hip / knee / ankle moments over one full gait cycle (N.m/kg)
%          2. joint power (W/kg), positive and negative work per stride
%          3. the actuator specification for the exoskeleton (A1):
%             peak torque, speed, power -> motor + gearbox requirement
%
%  This is the chain from slide 42 of Lecture 02:
%  motion capture + force plates -> inverse dynamics -> joint torque and
%  power -> actuator specification.

clear; clc; close all;
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, 'helpers'));
outDir = fullfile(here, 'results');
if ~exist(outDir, 'dir'), mkdir(outDir); end
M = 72.6;                                   % subject01 body mass [kg]

%% 1. Load files ---------------------------------------------------------
osDir  = fullfile(here, '..', 'OpenSim_Gait2392');
ikFile = pick(fullfile(osDir, 'subject01_walk1_ik.mot'), fullfile(here, 'data', 'subject01_walk1_ik.mot'));
idFile = pick(fullfile(osDir, 'ResultsID_FullStride', 'ID_full_stride.sto'), fullfile(here, 'data', 'ID_full_stride.sto'));
grFile = pick(fullfile(osDir, 'subject01_walk1_grf.mot'), fullfile(here, 'data', 'subject01_walk1_grf.mot'));
fprintf('IK  : %s\nID  : %s\nGRF : %s\n\n', ikFile, idFile, grFile);

[IK, lk] = read_opensim_file(ikFile);
[ID, li] = read_opensim_file(idFile);
[GR, lg] = read_opensim_file(grFile);

%% 2. Gait events from the right force plate ------------------------------
tg  = col(GR, lg, 'time');
Fy  = col(GR, lg, 'ground_force_vy');        % right foot vertical force
on  = Fy > 20;                                % 20 N contact threshold
hs  = tg(find(diff(on) == 1) + 1);            % heel strikes
to  = tg(find(diff(on) == -1) + 1);           % toe-offs
tHS1 = hs(1);  tHS2 = hs(2);  tTO = to(to > tHS1 & to < tHS2);
stance = (tTO - tHS1)/(tHS2 - tHS1)*100;
fprintf('Right heel strike %.3f s, toe-off %.3f s, next heel strike %.3f s\n', tHS1, tTO, tHS2);
fprintf('Stride time %.3f s, stance = %.1f %% of the gait cycle\n\n', tHS2 - tHS1, stance);

%% 3. Angles, velocities (IK) and moments (ID) on one gait cycle -----------
fs = round(1/mean(diff(col(IK, lk, 'time'))));
ti = col(IK, lk, 'time');  ti = ti(1) + (0:numel(ti)-1)'/fs;   % exact time base
jn   = {'hip_flexion_r', 'knee_angle_r', 'ankle_angle_r'};
nice = {'Hip', 'Knee', 'Ankle'};
q    = zeros(numel(ti), 3);
for j = 1:3, q(:,j) = deg2rad(col(IK, lk, jn{j})); end
q    = bw_filtfilt(q, fs, 6);                 % same 6 Hz filter as OpenSim ID
qd   = central_diff(q, ti);

tid  = col(ID, li, 'time');
gc   = linspace(0, 100, 101)';                % 0..100 % gait cycle
tgc  = tHS1 + gc/100*(tHS2 - tHS1);
ang  = zeros(101,3); vel = ang; mom = ang;
for j = 1:3
    ang(:,j) = rad2deg(interp1(ti, q(:,j),  tgc));
    vel(:,j) = interp1(ti, qd(:,j), tgc);
    mom(:,j) = interp1(tid, col(ID, li, [jn{j} '_moment']), tgc);
end
pow = mom .* vel;                             % W

%% 4. Plots (per kg, the way gait papers report them) -----------------------
f1 = figure('Name', 'Gait cycle', 'Color', 'w', 'Position', [80 80 1100 760]);
for j = 1:3
    subplot(3,3,j);   plot(gc, ang(:,j), 'k', 'LineWidth', 2); grid on; hold on;
    yl = ylim; plot([stance stance], yl, 'k:'); title(nice{j}); if j==1, ylabel('Angle [deg]'); end
    subplot(3,3,j+3); plot(gc, mom(:,j)/M, 'b', 'LineWidth', 2); grid on; hold on;
    yl = ylim; plot([stance stance], yl, 'k:'); if j==1, ylabel('Moment [N.m/kg]'); end
    subplot(3,3,j+6); hold on; grid on;
    area(gc, max(pow(:,j),0)/M, 'FaceColor', [0.2 0.65 0.3], 'EdgeColor', 'none');
    area(gc, min(pow(:,j),0)/M, 'FaceColor', [0.85 0.3 0.25], 'EdgeColor', 'none');
    plot(gc, pow(:,j)/M, 'k', 'LineWidth', 1.2);
    xlabel('% gait cycle'); if j==1, ylabel('Power [W/kg]'); end
end
print(f1, fullfile(outDir, 'A2_fig6_gait_cycle_moments_power.png'), '-dpng', '-r150');

%% 5. Summary numbers -------------------------------------------------------
dt  = (tHS2 - tHS1)/100;
fprintf('%-6s %10s %10s %10s %10s %12s %12s\n', 'Joint', 'ROM[deg]', '|M|max', 'M/kg', '|w|max', 'W+ [J/kg]', 'W- [J/kg]');
summary = zeros(3,7);
for j = 1:3
    rom = max(ang(:,j)) - min(ang(:,j));
    mpk = max(abs(mom(:,j)));
    wpk = max(abs(vel(:,j)));
    Wp  = trapz(max(pow(:,j),0))*dt/M;
    Wn  = trapz(min(pow(:,j),0))*dt/M;
    summary(j,:) = [rom mpk mpk/M wpk Wp Wn max(abs(pow(:,j)))];
    fprintf('%-6s %10.1f %10.1f %10.2f %10.2f %12.3f %12.3f\n', nice{j}, rom, mpk, mpk/M, wpk, Wp, Wn);
end
fprintf('(|M|max in N.m, |w|max in rad/s)\n');
[~, iGen] = max(summary(:,5));  [~, iAbs] = min(summary(:,6));
fprintf('Largest positive work: %s.  Largest absorption: %s.\n', nice{iGen}, nice{iAbs});
fprintf('The knee absorbs more than it generates: it acts mostly as a brake.\n\n');

%% 6. Actuator specification for the exoskeleton (A1) ----------------------
%  Design user: up to 100 kg (same upper limit as cleared exoskeletons).
%  Joint torque scales roughly with body mass, so we scale subject01.
Mdesign = 100;                      % kg
SF      = 1.5;                      % safety factor on peak torque
N       = 100;                      % harmonic drive ratio
eta     = 0.70;                     % gearbox efficiency (harmonic drives 0.6-0.8)
assist  = 1.00;                     % 100% assistance (paralysed user, SCI)
k = Mdesign/M;
fprintf('=== Exoskeleton actuator requirements (user %d kg, SF %.1f, N = %d) ===\n', Mdesign, SF, N);
fprintf('%-6s %12s %12s %12s %12s %12s %12s\n', 'Joint', 'Tpeak[N.m]', 'Trms[N.m]', 'Design T', 'w max[rpm]', 'Ppeak[W]', 'Motor T[N.m]');
spec = zeros(2,7);
for j = 1:2                                  % hip and knee are powered
    Tpk  = max(abs(mom(:,j)))*k*assist;
    Trms = sqrt(mean(mom(:,j).^2))*k*assist;
    Tdes = SF*Tpk;
    wrpm = max(abs(vel(:,j)))*60/(2*pi);
    Ppk  = max(abs(pow(:,j)))*k*assist;
    Tm   = Tdes/(N*eta);                     % motor-side peak torque
    nm   = wrpm*N;                           % motor speed
    spec(j,:) = [Tpk Trms Tdes wrpm Ppk Tm nm];
    fprintf('%-6s %12.1f %12.1f %12.1f %12.1f %12.1f %12.3f   (motor %0.0f rpm)\n', nice{j}, Tpk, Trms, Tdes, wrpm, Ppk, Tm, nm);
end
fprintf('\nThese numbers are the DESIGN INPUTS of the V-model in the A1 report.\n');

%% 7. Export ---------------------------------------------------------------
fid = fopen(fullfile(outDir, 'A2_gait_cycle_results.csv'), 'w');
fprintf(fid, 'pct_gc,hip_deg,knee_deg,ankle_deg,hip_Nm,knee_Nm,ankle_Nm,hip_W,knee_W,ankle_W\n');
fprintf(fid, [repmat('%.5f,', 1, 9) '%.5f\n'], [gc ang mom pow]');
fclose(fid);
fid = fopen(fullfile(outDir, 'A1_actuator_spec.csv'), 'w');
fprintf(fid, 'joint,T_peak_Nm,T_rms_Nm,T_design_Nm,speed_max_rpm,P_peak_W,motor_T_peak_Nm,motor_speed_rpm\n');
fprintf(fid, 'hip,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.1f\n', spec(1,:));
fprintf(fid, 'knee,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.1f\n', spec(2,:));
fclose(fid);
fid = fopen(fullfile(outDir, 'A2_joint_summary.csv'), 'w');
fprintf(fid, 'joint,ROM_deg,M_peak_Nm,M_peak_Nm_per_kg,w_peak_rads,W_pos_J_per_kg,W_neg_J_per_kg,P_peak_W\n');
for j = 1:3, fprintf(fid, '%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n', lower(nice{j}), summary(j,:)); end
fclose(fid);
fprintf('\nSaved: A2_gait_cycle_results.csv, A2_joint_summary.csv, A1_actuator_spec.csv\n');
fprintf('Gait events: stance %.1f %%, toe-off at %.3f s\n', stance, tTO);
