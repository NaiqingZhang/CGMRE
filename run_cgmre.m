function result = run_cgmre(name, N, maxFE)
%RUN_CGMRE Credit-Guided Multi-Route Evolution for constrained optimization.
%   Run from the directory containing this file. Tested with MATLAB R2024a
%   and Statistics and Machine Learning Toolbox. Run setup_platemo once
%   with the extracted PlatEMO v4.15 source folder before the first run.
%
%   r = run_cgmre;                        % Short CF1 demo, N=30, 600 FE
%   plot_pareto_front(r);                 % Show the computed front
%   cases = run_cgmre("list");            % All cases and default budgets
%   r = run_cgmre("DASCMOP1");            % One run with the listed budget
%   r = run_cgmre("LIRCMOP13", 50, 5000); % Custom population and budget
%   r = run_cgmre("typical", 60, 6000);   % Multi-UAV semantic MEC
%
%   Each call uses the current MATLAB random stream and returns results in
%   memory. Front and Decisions are aligned rows of the final feasible
%   nondominated set. One run is a sample, not a multi-run statistic.
%   Standard tests use PlatEMO IGD and HV (NaN for an empty front).
%   ReferenceFront contains the PlatEMO reference samples, empty for MEC.
%   MEC uses the fixed HV reference [1.05, 0.50] and reports first feasible
%   FE (NaN if never feasible). An empty MEC front has zero HV.
%
%   PlatEMO reference: Y. Tian, R. Cheng, X. Zhang and Y. Jin, IEEE
%   Computational Intelligence Magazine, 12(4), 73-87, 2017.

    arguments
        name (1,1) string = "CF1"
        N (1,1) double {mustBeInteger, mustBePositive, mustBeFinite} = 30
        maxFE (1,1) double {mustBeInteger, mustBePositive, mustBeFinite} = 600
    end

    cases = problemList();
    if strcmpi(name, "list")
        result = cases;
        return
    end
    row = cases(strcmpi(name, cases.Name), :);
    assert(height(row) == 1, 'CGMRE:UnknownCase', ...
        'Unknown problem "%s". Use run_cgmre("list") to see the cases.', name);
    if nargin == 1
        N = row.N;
    end
    if nargin == 1 || nargin == 2
        maxFE = row.MaxFE;
    end
    assert(N >= 3 && mod(maxFE, N) == 0, 'CGMRE:Budget', ...
        'Use N >= 3 and a positive evaluation budget divisible by N.');

    root = fileparts(mfilename('fullpath'));
    mec = fullfile(root, 'src', 'UAV_MEC');
    assert(isfile(fullfile(root,'third_party','PlatEMO','Core','ALGORITHM.m')), ...
        'CGMRE:MissingPlatEMO', 'Run setup_platemo first. See README.md.');
    previousPath = path;
    cleanup = onCleanup(@() path(previousPath));
    addpath(fullfile(root, 'src'), mec, ...
        genpath(fullfile(root, 'third_party', 'PlatEMO')), '-begin');
    assert(~isempty(which('pdist2')), 'CGMRE:Toolbox', ...
        'The Statistics and Machine Learning Toolbox is required.');

    isMEC = row.Suite == "UAV-MEC";
    if isMEC
        file = fullfile(mec, 'configs', row.Name + ".json");
        assert(isfile(file), 'CGMRE:MissingConfig', 'Restore the missing file %s.',file);
        problem = CGMRESemanticMEC('N', N, 'maxFE', maxFE, 'parameter', {file});
    else
        problem = feval(char(row.Name), 'N', N, 'D', row.D, 'maxFE', maxFE);
    end
    algorithm = CGMRE('save', 1, 'outputFcn', @(~, ~) []);
    algorithm.Solve(problem);
    assert(problem.FE == maxFE && algorithm.result{end,1} == maxFE, ...
        'CGMRE:BudgetMismatch', 'The final population did not reach the budget.');

    population = algorithm.result{end,2};
    best = population.best;
    F = reshape(best.objs, [], problem.M);
    X = reshape(best.decs, [], problem.D);
    if isMEC
        keep = cgmre_mec.nondominated(F);
        F = F(keep,:);
        X = X(keep,:);
    end
    result = struct('Problem', row.Name, 'N', N, 'D', problem.D, ...
        'M', problem.M, 'FE', problem.FE, 'Front', F, 'Decisions', X, ...
        'MinCV', min(sum(max(0, population.cons), 2)));
    result.ReferenceFront = problem.optimum;
    if isMEC
        result.HV = cgmre_mec.hv2d(F, problem.Reference);
        result.FirstFeasibleFE = problem.FirstFeasibleFE;
    elseif isempty(F)
        result.HV = NaN;
        result.IGD = NaN;
    else
        result.HV = problem.CalMetric('HV', population);
        result.IGD = problem.CalMetric('IGD', population);
    end
    fprintf('CGMRE | %s | FE %d | feasible ND %d | HV %.6g', ...
        row.Name, result.FE, size(F,1), result.HV);
    if isMEC
        fprintf(' | first feasible FE %g\n', result.FirstFeasibleFE);
    else
        fprintf(' | IGD %.6g\n', result.IGD);
    end
end

function cases = problemList()
% DASCMOP1-2 use [0, 0.5, 0.5] and DASCMOP3-9 use [0.5, 0.5, 0.5].
% The difficulty factors are defined in the respective PlatEMO classes.
    standard = ["DASCMOP" + (1:9), "CF" + (1:10), "LIRCMOP" + (1:14)];
    mec = ["typical", "S1", "S2", "S3", "S4", "cpu_060", "cpu_080", ...
        "cpu_120", "distortion_050", "distortion_075", "distortion_125"];
    Name = [standard, mec].';
    Suite = [repmat("DASCMOP",1,9), repmat("CF",1,10), ...
        repmat("LIRCMOP",1,14), repmat("UAV-MEC",1,numel(mec))].';
    N = 100 * ones(size(Name));
    N(Suite == "UAV-MEC") = 60;
    MaxFE = 100000 * ones(size(Name));
    MaxFE(Suite == "LIRCMOP") = 300000;
    MaxFE(Suite == "UAV-MEC") = 60000;
    D = 30 * ones(size(Name));
    D(Suite == "CF") = 10;
    % Each instance has K terminals and U aircraft. D = K + 4*K*U.
    K = [18, 10, 16, 20, 16, repmat(18,1,6)];
    U = [6, 5, 3, 4, 7, repmat(6,1,6)];
    D(Suite == "UAV-MEC") = K .* (1 + 4*U);
    cases = table(Name, Suite, D, N, MaxFE);
end
