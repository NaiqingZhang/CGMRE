function ok = verify_installation()
%VERIFY_INSTALLATION Check the CGMRE package and run two short examples.
%   verify_installation             Print diagnostics and stop on failure.
%   ok = verify_installation();     Return true on success, false on failure.
%   The checks restore the MATLAB path and random stream and save no files.
%
% SPDX-License-Identifier: MIT

    ok = false;
    root = fileparts(mfilename('fullpath'));
    src = fullfile(root,'src');
    mec = fullfile(src,'UAV_MEC');
    plat = fullfile(root,'third_party','PlatEMO');
    oldPath = path;
    oldRng = rng;
    restorePath = onCleanup(@() path(oldPath));
    restoreRng = onCleanup(@() rng(oldRng));

    fprintf('CGMRE installation check | MATLAB %s\n', version('-release'));
    stage = 'MATLAB environment';
    try
        assert(~isempty(which('subtitle')) && ~isempty(which('exportgraphics')), ...
            'The plotting examples require subtitle and exportgraphics. Tested in MATLAB R2024a.');
        assert(usejava('jvm'), 'Start MATLAB with the JVM enabled for UAV-MEC configuration checks.');
        assert(~isempty(which('pdist2')) && ~isempty(which('unifrnd')), ...
            'Install Statistics and Machine Learning Toolbox (pdist2 and unifrnd).');
        % Exercise both functions to catch unavailable toolbox licenses.
        assert(pdist2([0 0],[3 4]) == 5 && isfinite(unifrnd(0,1)), ...
            'Statistics and Machine Learning Toolbox failed its numerical check.');
        fprintf('[OK] MATLAB, JVM and Statistics and Machine Learning Toolbox\n');

        stage = 'Package files';
        requireFiles(root, {'run_cgmre','plot_pareto_front'});
        requireFiles(src, {'CGMRE'});
        requireFiles(mec, {'CGMRESemanticMEC'});
        requireFiles(fullfile(mec,'+cgmre_mec'), {'decode','evaluate','fileHash', ...
            'hv2d','loadConfig','nondominated','semantic','validateConfig'});
        requireFiles(fullfile(plat,'Core'), {'ALGORITHM','PROBLEM','SOLUTION', ...
            'NDSort','CrowdingDistance','OperatorDE','OperatorGAhalf','UniformPoint'});
        requireFiles(fullfile(plat,'Metrics'), {'HV','IGD'});
        addpath(root,src,mec,genpath(plat),'-begin');
        fprintf('[OK] CGMRE, application model and PlatEMO dependencies\n');

        stage = 'Standard benchmarks';
        cases = run_cgmre('list');
        isMEC = cases.Suite == "UAV-MEC";
        folders = {'DAS-CMOP','CF','LIR-CMOP'};
        counts = [9 10 14];
        for k = 1:numel(folders)
            family = erase(folders{k},'-');
            names = cases.Name(cases.Suite == family);
            assert(numel(names) == counts(k), 'Unexpected number of %s cases.', family);
            requireFiles(fullfile(plat,'Problems',folders{k}), cellstr(names));
        end
        fprintf('[OK] 33 benchmark classes across DASCMOP, CF and LIRCMOP\n');

        stage = 'UAV-MEC configurations';
        assert(nnz(isMEC) == 11,'Expected 11 UAV-MEC cases in run_cgmre.');
        for i = find(isMEC).'
            name = cases.Name(i);
            stage = sprintf('UAV-MEC configuration %s', name);
            file = fullfile(mec,'configs',name + ".json");
            assert(isfile(file), 'Restore the missing file %s.',file);
            c = cgmre_mec.loadConfig(file);
            assert(strcmp(c.scenario_id,name) && c.K*(1+4*c.M) == cases.D(i), ...
                'Check the scenario ID and dimensions in %s.', file);
        end
        fprintf('[OK] 11 UAV-MEC configurations and decision dimensions\n');

        for name = ["CF1","typical"]
            stage = sprintf('Short run on %s',name);
            r = run_cgmre(name,12,60);
            assert(r.FE == 60 && isfinite(r.MinCV) && size(r.Front,2) == r.M ...
                && all(isfinite(r.Front),'all') && size(r.Front,1) == size(r.Decisions,1), ...
                'Invalid evaluation count or returned population.');
            assert(isfield(r,'ReferenceFront') && isempty(r.ReferenceFront) == (name == "typical"), ...
                'Check the reference front returned by run_cgmre.');
        end
        ok = true;
        fprintf('[OK] Both short runs completed. An empty front is valid at this budget.\n');
    catch failure
        message = sprintf('%s failed. %s',stage,failure.message);
        if nargout == 0
            error('CGMRE:Installation', '%s', message);
        end
        fprintf(2,'[FAIL] %s\n',message);
    end
end

function requireFiles(folder,names)
    for k = 1:numel(names)
        file = fullfile(folder,[names{k} '.m']);
        assert(isfile(file), 'Restore the missing file %s.',file);
    end
end
