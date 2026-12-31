function [data, labels] = read_opensim_file(fname)
%READ_OPENSIM_FILE  Read an OpenSim .mot / .sto file (Storage format).
%   [data, labels] = read_opensim_file('file.mot')
%   data   : N x M numeric matrix (first column is time)
%   labels : 1 x M cell array of column names
%   Works in MATLAB (any version) and GNU Octave. No toolboxes needed.

    fid = fopen(fname, 'r');
    if fid < 0
        error('read_opensim_file:notFound', 'Cannot open file: %s', fname);
    end
    cleaner = onCleanup(@() fclose(fid));

    % --- skip header until the line "endheader"
    line = fgetl(fid);
    while ischar(line)
        if strcmpi(strtrim(line), 'endheader')
            break;
        end
        line = fgetl(fid);
    end
    if ~ischar(line)
        error('read_opensim_file:noHeader', 'No "endheader" line in %s', fname);
    end

    % --- column labels (tab separated)
    hdr = fgetl(fid);
    labels = regexp(strtrim(hdr), '\t', 'split');
    labels = cellfun(@strtrim, labels, 'UniformOutput', false);

    % --- numeric block
    nCol = numel(labels);
    fmt = repmat('%f', 1, nCol);
    C = textscan(fid, fmt, 'Delimiter', '\t', 'CollectOutput', true);
    data = C{1};
end
