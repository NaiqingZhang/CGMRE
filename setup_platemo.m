function setup_platemo(folder)
%SETUP_PLATEMO Install the CGMRE dependencies from an extracted PlatEMO v4.15.
%   setup_platemo                      Choose the extracted folder.
%   setup_platemo('path/to/PlatEMO-4.15')
%   Download the source archive from
%   https://github.com/BIMK/PlatEMO/releases/tag/v4.15
%
% SPDX-License-Identifier: MIT

    if nargin == 0
        folder = uigetdir(pwd,'Select the extracted PlatEMO-4.15 folder');
        if isequal(folder,0)
            return
        end
    end
    if isfolder(fullfile(folder,'PlatEMO','Algorithms'))
        folder = fullfile(folder,'PlatEMO');
    end
    assert(isfolder(fullfile(folder,'Algorithms')), 'CGMRE:PlatEMOFolder', ...
        'Choose PlatEMO-4.15 or its PlatEMO subfolder. See README.md.');

    % Map the upstream folders to the layout used by run_cgmre.
    groups = {
        'Algorithms', 'Core', "ALGORITHM"
        fullfile('Algorithms','Utility functions'), 'Core', ...
            ["CrowdingDistance","NDSort","OperatorDE","OperatorGAhalf","UniformPoint"]
        'Problems', 'Core', ["PROBLEM","SOLUTION"]
        'Metrics', 'Metrics', ["HV","IGD"]
    };
    families = {'CF','DAS-CMOP','LIR-CMOP'};
    counts = [10,9,14];
    for k = 1:numel(families)
        family = families{k};
        names = erase(string(family),"-") + string(1:counts(k));
        groups(end+1,:) = {fullfile('Problems','Multi-objective optimization',family), ...
            fullfile('Problems',family), names};
    end

    % Check all source paths and any existing installation before writing.
    dest = fullfile(fileparts(mfilename('fullpath')),'third_party','PlatEMO');
    pending = cell(0,2);
    for k = 1:size(groups,1)
        for name = groups{k,3}
            file = char(name + ".m");
            from = fullfile(folder,groups{k,1},file);
            to = fullfile(dest,groups{k,2},file);
            assert(isfile(from), 'CGMRE:PlatEMOSource', ...
                'Missing %s. Extract the complete PlatEMO v4.15 source archive.',from);
            if isfile(to)
                assert(isequal(fileread(from),fileread(to)), 'CGMRE:PlatEMOConflict', ...
                    'Existing file differs. Back up and move %s before retrying.',to);
            else
                pending(end+1,:) = {from,to}; %#ok<AGROW>
            end
        end
    end
    for k = 1:size(pending,1)
        target = fileparts(pending{k,2});
        if ~isfolder(target)
            mkdir(target);
        end
        copyfile(pending{k,1},pending{k,2});
    end
    fprintf('PlatEMO dependencies are ready. Run verify_installation next.\n');
end
