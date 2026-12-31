function dx = central_diff(x, t)
%CENTRAL_DIFF  Numerical derivative with central differences.
%   dx = central_diff(x, t)  works column by column.
%   Interior points use (x(k+1)-x(k-1))/(t(k+1)-t(k-1)); end points use
%   one-sided differences. Always filter x BEFORE calling this.
    if isrow(x), x = x(:); end
    t  = t(:);
    dx = zeros(size(x));
    dx(2:end-1, :) = (x(3:end, :) - x(1:end-2, :)) ./ (t(3:end) - t(1:end-2));
    dx(1, :)   = (x(2, :) - x(1, :))         ./ (t(2) - t(1));
    dx(end, :) = (x(end, :) - x(end-1, :))   ./ (t(end) - t(end-1));
end
