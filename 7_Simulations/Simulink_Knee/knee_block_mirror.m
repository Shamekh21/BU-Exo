function R = knee_block_mirror()
%KNEE_BLOCK_MIRROR  Steps the blocks of buexo_knee_simulink.slx one by one in plain
%  MATLAB/Octave code, in the same order Simulink runs them (1 kHz, ode4).
%  Use: check the block diagram logic without Simulink, and compare with A1.
S = knee_sl_params();
n = numel(S.t);  dt = S.dt;
d = S.ts_d(:,2);  qr = S.ts_qr(:,2);  qrd = S.ts_qrd(:,2);  qrdd = S.ts_qrdd(:,2);
x = [S.qr0; S.qrd0];
encHold = S.qr0;  cnt = 0;  modePrev = 0;  lockPrev = 0;  tauMprev = 0;
Q = zeros(n,1); TAU = Q; MODE = Q;
stopT = @(q, qd) (q < S.qMin)*(-S.Ks*(q - S.qMin) - S.Bs*qd) + (q > S.qMax)*(-S.Ks*(q - S.qMax) - S.Bs*qd);
for k = 1:n
    tk = (k-1)*dt;
    % sensors
    if tk > S.tFault + dt/2, qEnc = encHold; else, qEnc = x(1); end
    encHold = qEnc;
    qImu = x(1) + S.imuAmp*sin(2*pi*13*tk + 0.7);
    % monitor
    cnt  = (abs(qEnc - qImu) > S.thr) * (cnt + dt);
    mode = max(modePrev, cnt >= S.thrTime);
    if modePrev > 0, lock = lockPrev; else, lock = qImu; end
    % controller
    if tk >= S.tFault - dt/2, vel = 0; else, vel = x(2); end
    tauN = S.Kp*(qr(k) - qEnc) + S.Kd*(qrd(k) - vel) + S.ffGain*(S.J*qrdd(k) + S.b*qrd(k) + d(k));
    tauL = 3*S.Kp*(lock - qImu) - 4*S.Kd*x(2) + S.ffGain*d(k);
    if mode > 0, tauC = tauL; else, tauC = tauN; end
    tauC = max(-S.Tmax, min(S.Tmax, tauC));
    tauM = tauMprev + S.aLag*(tauC - tauMprev);
    % plant (ode4 = RK4 with held inputs)
    f = @(xx) [xx(2); (tauM - d(k) - S.b*xx(2) + stopT(xx(1), xx(2)))/S.J];
    Q(k) = x(1); TAU(k) = tauM; MODE(k) = mode;
    k1 = f(x); k2 = f(x + dt/2*k1); k3 = f(x + dt/2*k2); k4 = f(x + dt*k3);
    x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    modePrev = mode;  lockPrev = lock;  tauMprev = tauM;
end
R.t = S.t; R.q = Q; R.tau = TAU; R.mode = MODE;
end
