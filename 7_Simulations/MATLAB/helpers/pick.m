function f = pick(preferred, fallback)
%PICK  Return PREFERRED if that file exists, otherwise FALLBACK.
%   Lets the scripts use your own OpenSim results when you have run
%   OpenSim, and the bundled copies in .\data\ when you have not.
    if exist(preferred, 'file'), f = preferred; else, f = fallback; end
end
