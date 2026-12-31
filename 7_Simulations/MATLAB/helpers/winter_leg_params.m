function P = winter_leg_params(M, H)
%WINTER_LEG_PARAMS  Segment parameters of the leg from Winter's tables.
%   P = winter_leg_params(M, H)   M = body mass [kg], H = height [m]
%
%   Source: D.A. Winter, "Biomechanics and Motor Control of Human
%   Movement", 4th ed., Wiley 2009, Table 4.1 (after Dempster).
%     Segment  mass/M   COM from proximal / L   radius of gyration / L
%     thigh    0.100    0.433                   0.323
%     leg      0.0465   0.433                   0.302
%     foot     0.0145   0.500                   0.475
%   Segment lengths from Winter Fig. 4.1: thigh 0.245H, leg 0.246H,
%   foot length 0.152H.
%
%   For the swing-phase model the leg (shank) and foot are lumped into
%   one rigid "shank+foot" body, with the foot COM placed at the ankle.

    g = 9.81;

    % thigh
    L1  = 0.245*H;   m1 = 0.100*M;
    lc1 = 0.433*L1;  I1 = m1*(0.323*L1)^2;          % about own COM

    % shank and foot
    L2  = 0.246*H;   ms = 0.0465*M;   mf = 0.0145*M;
    lcs = 0.433*L2;  Is = ms*(0.302*L2)^2;
    Lf  = 0.152*H;   If = mf*(0.475*Lf)^2;

    m2  = ms + mf;
    lc2 = (ms*lcs + mf*L2)/m2;                       % combined COM
    I2  = Is + ms*(lcs-lc2)^2 + If + mf*(L2-lc2)^2;  % parallel axis

    P = struct('M',M,'H',H,'g',g, ...
               'L1',L1,'m1',m1,'lc1',lc1,'I1',I1, ...
               'L2',L2,'m2',m2,'lc2',lc2,'I2',I2);
end
