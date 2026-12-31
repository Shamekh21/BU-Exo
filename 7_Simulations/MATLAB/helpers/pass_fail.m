function s = pass_fail(ok)
%PASS_FAIL  Return 'PASS' or 'FAIL' for a logical test result.
    if ok, s = 'PASS'; else, s = 'FAIL'; end
end
