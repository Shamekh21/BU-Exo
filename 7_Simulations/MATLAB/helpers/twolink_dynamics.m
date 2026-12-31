function [tau, G, Mq] = twolink_dynamics(q, qd, qdd, P)
%TWOLINK_DYNAMICS  Closed-form inverse dynamics of a planar two-link leg.
%   [tau, G, Mq] = twolink_dynamics(q, qd, qdd, P)
%   q, qd, qdd : N x 2  [hip, knee] angle, velocity, acceleration (rad)
%   P          : parameters from winter_leg_params
%   tau        : N x 2  joint torques [N.m]   (hip, knee)
%   G          : N x 2  gravity torques only
%   Mq         : 2 x 2 x N mass matrix
%
%   Convention (same as OpenSim gait2392, sagittal plane):
%     q1 = thigh angle from the downward vertical, + = flexion (forward)
%     q2 = knee angle relative to the thigh,       - = flexion
%   Equation of motion:  M(q) qdd + C(q,qd) qd + G(q) = tau

    m1=P.m1; m2=P.m2; L1=P.L1; lc1=P.lc1; lc2=P.lc2; I1=P.I1; I2=P.I2; g=P.g;
    q1=q(:,1); q2=q(:,2); w1=qd(:,1); w2=qd(:,2); a1=qdd(:,1); a2=qdd(:,2);
    N = size(q,1);

    c2 = cos(q2);  s2 = sin(q2);
    M11 = m1*lc1^2 + I1 + m2*(L1^2 + lc2^2 + 2*L1*lc2*c2) + I2;
    M12 = m2*(lc2^2 + L1*lc2*c2) + I2;
    M22 = m2*lc2^2 + I2*ones(N,1);
    h   = m2*L1*lc2*s2;

    G1 = (m1*lc1 + m2*L1)*g*sin(q1) + m2*lc2*g*sin(q1+q2);
    G2 = m2*lc2*g*sin(q1+q2);

    tau1 = M11.*a1 + M12.*a2 - h.*(2*w1.*w2 + w2.^2) + G1;
    tau2 = M12.*a1 + M22.*a2 + h.*w1.^2             + G2;

    tau = [tau1 tau2];
    G   = [G1 G2];
    Mq  = zeros(2,2,N);
    Mq(1,1,:)=M11; Mq(1,2,:)=M12; Mq(2,1,:)=M12; Mq(2,2,:)=M22;
end
