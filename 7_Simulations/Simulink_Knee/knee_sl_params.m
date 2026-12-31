function S = knee_sl_params()
%KNEE_SL_PARAMS  Same inputs and numbers as MATLAB/A1_Exo_Knee_Control_Sim.m,
%  put in the base workspace for the Simulink and Simscape knee models.
%  Reference: OpenSim subject01 right knee (IK + ID), scaled to the 100 kg user.
%  Nothing new is invented here: every number is copied from the A1 script.
here = fileparts(mfilename('fullpath'));
mdir = fullfile(here, '..', 'MATLAB');
addpath(fullfile(mdir, 'helpers'));
osDir = fullfile(here, '..', 'OpenSim_Gait2392');
[IK, lk] = read_opensim_file(pick(fullfile(osDir, 'subject01_walk1_ik.mot'), fullfile(mdir, 'data', 'subject01_walk1_ik.mot')));
[ID, li] = read_opensim_file(pick(fullfile(osDir, 'ResultsID_FullStride', 'ID_full_stride.sto'), fullfile(mdir, 'data', 'ID_full_stride.sto')));
fsIK = round(1/mean(diff(col(IK, lk, 'time'))));
tik  = col(IK, lk, 'time');  tik = tik(1) + (0:numel(tik)-1)'/fsIK;
qk   = bw_filtfilt(deg2rad(col(IK, lk, 'knee_angle_r')), fsIK, 6);
tHS1 = 0.6183; tHS2 = 1.8533; Tst = tHS2 - tHS1;
nStride = 3;
dt = 1e-3;  t = (0:dt:nStride*Tst)';
tc = tHS1 + mod(t, Tst);
qr   = bw_filtfilt(interp1(tik, qk, tc, 'pchip'), 1/dt, 6);
qrd  = central_diff(qr, t);  qrdd = central_diff(qrd, t);
tauBio = interp1(col(ID, li, 'time'), col(ID, li, 'knee_angle_r_moment'), tc, 'pchip');
tauBio = bw_filtfilt(tauBio, 1/dt, 6) * (100/72.6);

P = winter_leg_params(100, 1.80);
S.dt = dt;  S.Tend = t(end);
S.J  = P.I2 + P.m2*P.lc2^2 + 0.06;      % shank+foot+exo link about the knee [kg.m^2]
S.b  = 0.8;                             % joint damping [N.m.s/rad]
S.Tmax = 115;                           % knee design torque [N.m]
S.tauAct = 0.004;                       % motor current-loop lag [s]
S.aLag = dt/S.tauAct;                   % discrete lag gain (same Euler step as A1)
S.Kp = 900;  S.Kd = 40;  S.ffGain = 0.85;
S.tFault = 2.2;  S.thr = deg2rad(5);  S.thrTime = 0.010;
S.imuAmp = deg2rad(0.8);                % IMU "noise": imuAmp*sin(2*pi*13*t+0.7)
S.qMin = deg2rad(-110);  S.qMax = deg2rad(2);  S.Ks = 5000;  S.Bs = 60;
S.qr0 = qr(1);  S.qrd0 = qrd(1);
d = tauBio - S.J*qrdd - S.b*qrd;        % load the exo must overcome
% From Workspace matrices: [time value]
S.ts_qr = [t qr];  S.ts_qrd = [t qrd];  S.ts_qrdd = [t qrdd];
S.ts_d  = [t d];   S.ts_tauBio = [t tauBio];
S.t = t; S.qr = qr; S.tauBio = tauBio;
f = fieldnames(S);
for i = 1:numel(f), assignin('base', f{i}, S.(f{i})); end
end
