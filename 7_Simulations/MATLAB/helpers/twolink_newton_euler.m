function tau = twolink_newton_euler(q, qd, qdd, P)
%TWOLINK_NEWTON_EULER  Recursive Newton-Euler inverse dynamics (planar).
%   tau = twolink_newton_euler(q, qd, qdd, P)
%   Same inputs/outputs as twolink_dynamics, but solved segment by
%   segment starting from the distal (foot) end and moving up to the hip,
%   exactly as in the lecture. Used as an independent check: both
%   methods must give the same torques.

    g  = [0; -P.g];
    N  = size(q,1);
    tau = zeros(N,2);
    u  = @(th) [ sin(th); -cos(th)];   % unit vector along a segment
    du = @(th) [ cos(th);  sin(th)];   % d u / d theta
    cross2 = @(r,F) r(1)*F(2) - r(2)*F(1);

    for k = 1:N
        th1 = q(k,1);           th2 = q(k,1) + q(k,2);      % absolute angles
        w1  = qd(k,1);          w2  = qd(k,1) + qd(k,2);
        al1 = qdd(k,1);         al2 = qdd(k,1) + qdd(k,2);

        % positions (hip at origin)
        rK  = P.L1*u(th1);
        c1  = P.lc1*u(th1);
        c2  = rK + P.lc2*u(th2);

        % COM accelerations
        aK  = P.L1 *(du(th1)*al1 - u(th1)*w1^2);
        ac1 = P.lc1*(du(th1)*al1 - u(th1)*w1^2);
        ac2 = aK + P.lc2*(du(th2)*al2 - u(th2)*w2^2);

        % --- segment 2: shank + foot (free distal end during swing)
        FK   = P.m2*(ac2 - g);                     % force of thigh on shank
        tauK = P.I2*al2 - cross2(rK - c2, FK);     % moment of thigh on shank

        % --- segment 1: thigh
        FH   = P.m1*(ac1 - g) + FK;                % force of pelvis on thigh
        tauH = P.I1*al1 + tauK - cross2(-c1, FH) - cross2(rK - c1, -FK);

        tau(k,:) = [tauH tauK];
    end
end
