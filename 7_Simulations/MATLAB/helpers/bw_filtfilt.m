function y = bw_filtfilt(x, fs, fc)
%BW_FILTFILT  Zero-lag 4th-order Butterworth low-pass filter.
%   y = bw_filtfilt(x, fs, fc)
%   x  : signal (column vector or matrix, filtered column by column)
%   fs : sampling frequency [Hz]
%   fc : cut-off frequency  [Hz]  (6 Hz is standard for gait kinematics)
%
%   A 2nd-order Butterworth section is run forward and then backward,
%   which gives a 4th-order zero-phase filter (the same idea as MATLAB's
%   filtfilt + butter). Written by hand so the Signal Processing Toolbox
%   is NOT required. The backward pass doubles the order, so the cut-off
%   is corrected (Winter, Biomechanics and Motor Control of Human
%   Movement, 4th ed., Sec. 3.4.4.3).

    if isrow(x), x = x(:); end
    nPass = 2;                                   % forward + backward
    C  = (2^(1/nPass) - 1)^(1/4);                % Winter correction factor
    wc = tan(pi*fc/fs) / C;                      % pre-warped, corrected
    K1 = sqrt(2)*wc;  K2 = wc^2;
    a0 = K2/(1 + K1 + K2);  a1 = 2*a0;  a2 = a0;
    K3 = 2*a0/K2;
    b1 = -2*a0 + K3;  b2 = 1 - 2*a0 - K3;        % feedback coefficients

    y = zeros(size(x));
    for j = 1:size(x, 2)
        s  = x(:, j);
        n  = numel(s);
        np = min(n-1, round(fs/fc));              % reflection padding
        pre  = 2*s(1)   - s(np+1:-1:2);
        post = 2*s(end) - s(end-1:-1:end-np);
        sp = [pre; s; post];
        sp = one_pass(sp, a0, a1, a2, b1, b2);
        sp = flipud(one_pass(flipud(sp), a0, a1, a2, b1, b2));
        y(:, j) = sp(np+1:np+n);
    end
end

function y = one_pass(x, a0, a1, a2, b1, b2)
    y = x;                                        % initial conditions = data
    for k = 3:numel(x)
        y(k) = a0*x(k) + a1*x(k-1) + a2*x(k-2) + b1*y(k-1) + b2*y(k-2);
    end
end
