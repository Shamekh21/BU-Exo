function r = corr_coef(a, b)
%CORR_COEF  Pearson correlation coefficient (no toolbox needed).
    a = a(:) - mean(a); b = b(:) - mean(b);
    r = sum(a.*b)/sqrt(sum(a.^2)*sum(b.^2));
end
