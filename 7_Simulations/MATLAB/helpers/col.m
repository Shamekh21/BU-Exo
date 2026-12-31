function v = col(data, labels, name)
%COL  Return the column called NAME from an OpenSim data matrix.
%   v = col(data, labels, 'knee_angle_r')
    idx = find(strcmp(labels, name), 1);
    if isempty(idx)
        error('col:missing', 'Column "%s" not found.', name);
    end
    v = data(:, idx);
end
