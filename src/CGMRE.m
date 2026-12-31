classdef CGMRE < ALGORITHM
% <2026> <multi> <real> <constrained>
% Credit-Guided Multi-Route Evolution
%
% The three routes are barrier crossing, feasible refinement, and
% coverage recovery. They share one evaluation budget per generation.
% Use the standard PlatEMO ALGORITHM constructor and Solve method.

    methods
        function main(Algorithm, Problem)
            settings = Algorithm.searchSettings();
            Population = Problem.Initialization();
            Archive = Population;
            Controller = initializeController(settings.UseCredit);
            [~, History] = buildSearchState(Population, Archive, Problem, ...
                [], zeros(1, 3));

            while Algorithm.NotTerminated(Population)
                % Allocate N evaluations across the three search routes.
                [state, History] = buildSearchState(Population, Archive, ...
                    Problem, History, History.lastReward);
                [routeProb, Controller, phi] = estimateRouteProbabilities( ...
                    Controller, state, settings.UseCredit);
                routeCount = allocateRouteBudget(routeProb, Problem.N);

                [offspringDec, route, parentIndex] = generateOffspring( ...
                    Population, Archive, routeCount, Problem, settings.UseGuidance);
                Offspring = Problem.Evaluation(offspringDec);

                % Select the next population and refresh the shared archive.
                progress = min(Problem.FE / Problem.maxFE, 1);
                Combined = [Population, Offspring];
                [Population, Next] = selectPopulation(Combined, Problem.N);
                if settings.UseArchive
                    objectiveQuota = round(Problem.N * routeProb(1));
                    Archive = updateSharedArchive(Archive, Combined, ...
                        Problem.N, progress, objectiveQuota);
                else
                    Archive = Population;
                end

                % Learn from evaluated offspring before the next generation.
                reward = measureRouteCredit(Combined, Next, route, ...
                    parentIndex, Problem.N);
                if settings.UseCredit
                    Controller = updateController(Controller, phi, reward);
                end
                History.lastReward = reward;
            end
        end
    end

    methods (Access = protected)
        function settings = searchSettings(~)
            % Fixed definitions for the main algorithm and experiment variants.
            settings = struct('UseCredit', true, 'UseGuidance', true, ...
                'UseArchive', true);
        end
    end
end

%% Search state and online credit estimation

function Controller = initializeController(useCredit)
% The fixed recurrent matrices avoid initialization randomness.
    stateDim = 11;
    if ~useCredit
        Controller = struct('step', 0);
        return;
    end
    H = stateDim;
    [row, col] = ndgrid(1:H, 0:stateDim);
    Win = sin(pi*row.*(col+1)/(H+stateDim+1));
    [row, col] = ndgrid(1:H, 1:H);
    Wrec = cos(pi*(row+col+row.*col)/(H+1));
    radius = max(abs(eig(Wrec)));
    if radius > 0
        Wrec = (1-1/(H+1))*Wrec/radius;
    end
    featureDim = 1 + stateDim + H;
    Controller = struct('Win', Win, 'Wrec', Wrec, 'Wout', zeros(3, featureDim), ...
        'P', eye(featureDim), 'hidden', zeros(H, 1), 'step', 0);
end

function [routeProb, Controller, phi] = estimateRouteProbabilities(Controller, state, useCredit)
    state = state(:);
    feasibleRate = state(2);
    coverageGap = max(0, 1-state(5));
    % The prior uses the infeasible fraction, feasible fraction, and coverage deficit.
    % Evaluation progress is part of the recurrent state.
    need = [1-feasibleRate, feasibleRate, coverageGap];
    statePrior = (need+eps)/sum(need+eps);

    if ~useCredit
        routeProb = statePrior;
        phi = [];
        return;
    end
    Controller.hidden = tanh(Controller.Win*[1; state] + ...
        Controller.Wrec*Controller.hidden);
    phi = [1; state; Controller.hidden];
    predictedCredit = Controller.Wout*phi;
    learned = softmaxProbabilities(predictedCredit-mean(predictedCredit))';

    % Samples per learned feature provide a dimension-aware cold-start
    % confidence; RLS predictive uncertainty reduces confidence further.
    featureDim = numel(phi);
    uncertainty = max(0, phi'*Controller.P*phi)/(1+phi'*phi);
    dataConfidence = Controller.step/(Controller.step+featureDim);
    learnedWeight = dataConfidence/(1+uncertainty);
    routeProb = (1-learnedWeight)*statePrior + learnedWeight*learned;
    routeProb = routeProb/sum(routeProb);
    Controller.step = Controller.step + 1;
end

function Controller = updateController(Controller, phi, reward)
% Unit-forgetting online least squares avoids an extra decay parameter.
    target = reward(:)-mean(reward);
    target = target/max(1, max(abs(target)));
    gain = Controller.P*phi/(1+phi'*Controller.P*phi);
    Controller.Wout = Controller.Wout+(target-Controller.Wout*phi)*gain';
    Controller.P = Controller.P-gain*(phi'*Controller.P);
    Controller.P = 0.5*(Controller.P+Controller.P');
end

function [state, History] = buildSearchState(Population, Archive, Problem, History, lastReward)
    CV = sum(max(0, Population.cons), 2);
    logCV = log1p(CV);
    positive = logCV(logCV > 0 & isfinite(logCV));
    if isempty(positive)
        cvLevel = 0;
        cvSpread = 0;
    else
        scale = max(positive);
        cvLevel = median(positive)/max(scale, eps);
        cvSpread = std(positive/scale, 0);
    end
    feasibleRate = mean(CV <= 1e-12);
    objectiveEntropy = mean([objectiveDirectionEntropy(Population), ...
        relativeDirectionCoverage(Population, Archive)]);
    feasible = CV <= 1e-12;
    if sum(feasible) >= 2
        feasibleEntropy = objectiveDirectionEntropy(Population(feasible));
    else
        feasibleEntropy = 0;
    end

    if isempty(History)
        deltaFeasible = 0;
        deltaCV = 0;
        stagnation = 0;
    else
        deltaFeasible = feasibleRate-History.feasibleRate;
        deltaCV = History.cvLevel-cvLevel;
        totalChange = abs(deltaFeasible)+abs(deltaCV)+ ...
            abs(objectiveEntropy-History.objectiveEntropy);
        if totalChange > sqrt(eps)
            stagnation = 0;
        else
            stagnation = History.stagnation+1;
        end
    end
    progress = min(Problem.FE/Problem.maxFE, 1);
    signedFeasible = deltaFeasible/(1+abs(deltaFeasible));
    signedCV = deltaCV/(1+abs(deltaCV));
    state = [progress; feasibleRate; cvLevel; min(cvSpread, 1); ...
        objectiveEntropy; feasibleEntropy; ...
        (1+signedFeasible)/2; (1+signedCV)/2; ...
        stagnation/(1+stagnation); ...
        min(max(mean(lastReward), 0), 1); min(std(lastReward), 1)];
    state(~isfinite(state)) = 0;
    History = struct('feasibleRate', feasibleRate, 'cvLevel', cvLevel, ...
        'objectiveEntropy', objectiveEntropy, 'stagnation', stagnation, ...
        'lastReward', reshape(lastReward, 1, []));
end

function coverage = relativeDirectionCoverage(Population, Archive)
    coreObj = Population.objs;
    evidenceObj = Archive.objs;
    allObj = [coreObj; evidenceObj];
    low = min(allObj, [], 1);
    span = max(max(allObj, [], 1)-low, 1e-12);
    coreObj = (coreObj-low)./span;
    evidenceObj = (evidenceObj-low)./span;
    [W, nW] = UniformPoint(length(Archive), size(allObj, 2));
    W = W./max(sqrt(sum(W.^2, 2)), 1e-12);
    coreObj = coreObj./max(sqrt(sum(coreObj.^2, 2)), 1e-12);
    evidenceObj = evidenceObj./max(sqrt(sum(evidenceObj.^2, 2)), 1e-12);
    [~, coreAssociate] = max(W*coreObj', [], 1);
    [~, evidenceAssociate] = max(W*evidenceObj', [], 1);
    coreOccupied = accumarray(coreAssociate(:), 1, [nW, 1]) > 0;
    evidenceOccupied = accumarray(evidenceAssociate(:), 1, [nW, 1]) > 0;
    coverage = sum(coreOccupied & evidenceOccupied)/max(sum(evidenceOccupied), 1);
end

function entropyValue = objectiveDirectionEntropy(Population)
    Obj = Population.objs;
    if size(Obj, 1) <= 1
        entropyValue = 0;
        return;
    end
    Obj = normalizeObjectives(Obj);
    [W, nW] = UniformPoint(size(Obj, 1), size(Obj, 2));
    W = W./max(sqrt(sum(W.^2, 2)), 1e-12);
    Obj = Obj./max(sqrt(sum(Obj.^2, 2)), 1e-12);
    [~, associate] = max(W*Obj', [], 1);
    count = accumarray(associate(:), 1, [nW, 1]);
    probability = count/sum(count);
    probability = probability(probability > 0);
    if nW <= 1 || isempty(probability)
        entropyValue = 0;
    else
        entropyValue = -sum(probability.*log(probability))/log(nW);
    end
end

%% Budget allocation and offspring generation

function count = allocateRouteBudget(probability, N)
% Preserve on-policy observability using a population-derived lower count.
    routeNumber = numel(probability);
    assert(N >= routeNumber, 'Population size must cover every search route.');
    minimum = min(floor(N/routeNumber), max(1, ceil(sqrt(N))));
    count = minimum*ones(1, routeNumber);
    left = N-sum(count);
    if left > 0
        exact = probability(:)'*left;
        extra = floor(exact);
        remainder = left-sum(extra);
        [~, order] = sort(exact-extra, 'descend');
        extra(order(1:remainder)) = extra(order(1:remainder))+1;
        count = count+extra;
    end
end

function [OffDec, route, parentIndex] = generateOffspring( ...
    Population, Archive, count, Problem, useGuidance)
    if ~useGuidance
        [OffDec, route, parentIndex] = generateUnguidedOffspring( ...
            Population, Archive, count, Problem);
        return;
    end
    N = length(Population);
    Obj = Population.objs;
    CV = sum(max(0, Population.cons), 2);

    constrainedFront = NDSort(Obj, Population.cons, inf);
    crowd = CrowdingDistance(Obj, constrainedFront);
    rankTable = [constrainedFront(:), -crowd(:), CV(:)];
    [~, rankOrder] = sortrows(rankTable, [1 2 3]);
    feasiblePool = rankOrder(CV(rankOrder) <= 1e-12);
    if isempty(feasiblePool)
        feasiblePool = rankOrder;
    end

    archiveObj = Archive.objs;
    archiveCV = sum(max(0, Archive.cons), 2);
    objectiveFront = NDSort(archiveObj, inf);
    targetPool = find(objectiveFront == 1);
    if isempty(targetPool)
        targetPool = 1:length(Archive);
    end
    positive = find(archiveCV > 1e-12);
    if isempty(positive)
        [~, boundaryPool] = sort(archiveCV, 'ascend');
    else
        [~, order] = sort(archiveCV(positive), 'ascend');
        boundaryPool = positive(order);
    end
    sparsePool = buildSparsePool(archiveObj);

    route = [ones(1, count(1)), 2*ones(1, count(2)), 3*ones(1, count(3))];
    parentIndex = zeros(1, N);
    OffDec = zeros(N, Problem.D);
    cursor = 0;
    useGAForArchiveRoutes = rand < 0.5;

    % Route 1: low-violation boundary base and objective-front guide.
    n = count(1);
    if n > 0
        base = sampleRankTournament(boundaryPool, n);
        target = sampleWithReplacement(targetPool, n);
        if useGAForArchiveRoutes
            Dec = OperatorGAhalf(Problem, [Archive(base).decs; Archive(target).decs]);
        else
            % DE's third parent is drawn from the whole archive with replacement.
            randomPeer = randi(length(Archive), 1, n);
            Dec = OperatorDE(Problem, Archive(base).decs, Archive(target).decs, ...
                Archive(randomPeer).decs);
        end
        OffDec(cursor+(1:n), :) = Dec;
        parentIndex(cursor+(1:n)) = nearestPopulationIndex(Archive(base).decs, Population.decs);
        cursor = cursor+n;
    end

    % Route 2: refine the feasible main population with GA.
    n = count(2);
    if n > 0
        base = sampleRankTournament(feasiblePool, n);
        pbest = sampleRankTournament(rankOrder, n);
        Dec = OperatorGAhalf(Problem, [Population(base).decs; Population(pbest).decs]);
        OffDec(cursor+(1:n), :) = Dec;
        parentIndex(cursor+(1:n)) = base;
        cursor = cursor+n;
    end

    % Route 3: independently sample the base and guide from the sparse pool.
    n = count(3);
    if n > 0
        base = sampleWithReplacement(sparsePool, n);
        sparseAnchor = sampleWithReplacement(sparsePool, n);
        if useGAForArchiveRoutes
            Dec = OperatorGAhalf(Problem, [Archive(base).decs; Archive(sparseAnchor).decs]);
        else
            randomPeer = randi(length(Archive), 1, n);
            Dec = OperatorDE(Problem, Archive(base).decs, Archive(sparseAnchor).decs, ...
                Archive(randomPeer).decs);
        end
        OffDec(cursor+(1:n), :) = Dec;
        parentIndex(cursor+(1:n)) = nearestPopulationIndex(Archive(base).decs, Population.decs);
    end
    OffDec = min(max(OffDec, repmat(Problem.lower, N, 1)), repmat(Problem.upper, N, 1));
end

function [OffDec, route, parentIndex] = generateUnguidedOffspring(Population, Archive, count, Problem)
% Keep all three routes and operator settings, but replace every
% route-specific parent pool by ordinary uniform sampling from its source.
    N = length(Population);
    route = [ones(1, count(1)), 2*ones(1, count(2)), 3*ones(1, count(3))];
    parentIndex = zeros(1, N);
    OffDec = zeros(N, Problem.D);
    cursor = 0;
    useGAForArchiveRoutes = rand < 0.5;

    n = count(1);
    if n > 0
        base = randi(length(Archive), 1, n);
        guide = randi(length(Archive), 1, n);
        if useGAForArchiveRoutes
            Dec = OperatorGAhalf(Problem, [Archive(base).decs; Archive(guide).decs]);
        else
            randomPeer = randi(length(Archive), 1, n);
            Dec = OperatorDE(Problem, Archive(base).decs, Archive(guide).decs, ...
                Archive(randomPeer).decs);
        end
        OffDec(cursor+(1:n), :) = Dec;
        parentIndex(cursor+(1:n)) = nearestPopulationIndex(Archive(base).decs, Population.decs);
        cursor = cursor+n;
    end

    n = count(2);
    if n > 0
        base = randi(length(Population), 1, n);
        mate = randi(length(Population), 1, n);
        Dec = OperatorGAhalf(Problem, [Population(base).decs; Population(mate).decs]);
        OffDec(cursor+(1:n), :) = Dec;
        parentIndex(cursor+(1:n)) = base;
        cursor = cursor+n;
    end

    n = count(3);
    if n > 0
        base = randi(length(Archive), 1, n);
        guide = randi(length(Archive), 1, n);
        if useGAForArchiveRoutes
            Dec = OperatorGAhalf(Problem, [Archive(base).decs; Archive(guide).decs]);
        else
            randomPeer = randi(length(Archive), 1, n);
            Dec = OperatorDE(Problem, Archive(base).decs, Archive(guide).decs, ...
                Archive(randomPeer).decs);
        end
        OffDec(cursor+(1:n), :) = Dec;
        parentIndex(cursor+(1:n)) = nearestPopulationIndex(Archive(base).decs, Population.decs);
    end
    OffDec = min(max(OffDec, repmat(Problem.lower, N, 1)), repmat(Problem.upper, N, 1));
end

function index = nearestPopulationIndex(Dec, CoreDec)
    Dec = normalizeDecisions(Dec, CoreDec);
    Core = normalizeDecisions(CoreDec, CoreDec);
    [~, index] = min(pdist2(Dec, Core), [], 2);
    index = index(:)';
end

function X = normalizeDecisions(X, reference)
    low = min(reference, [], 1);
    high = max(reference, [], 1);
    X = (X-low)./max(high-low, 1e-12);
end

function index = sampleWithReplacement(pool, n)
    pool = pool(:)';
    index = pool(randi(numel(pool), 1, n));
end

function index = sampleRankTournament(orderedPool, n)
% Draw two ranks independently with replacement and return the higher-ranked candidate.
    orderedPool = orderedPool(:)';
    first = randi(numel(orderedPool), 1, n);
    second = randi(numel(orderedPool), 1, n);
    index = orderedPool(min(first, second));
end

function pool = buildSparsePool(Obj)
    Obj = normalizeObjectives(Obj);
    [W, nW] = UniformPoint(size(Obj, 1), size(Obj, 2));
    Wn = W./max(sqrt(sum(W.^2, 2)), 1e-12);
    On = Obj./max(sqrt(sum(Obj.^2, 2)), 1e-12);
    [~, associate] = max(Wn*On', [], 1);
    occupancy = accumarray(associate(:), 1, [nW, 1]);
    individualOccupancy = occupancy(associate);
    threshold = median(individualOccupancy);
    pool = find(individualOccupancy <= threshold);
    if isempty(pool)
        pool = 1:size(Obj, 1);
    end
end

%% Population selection, archive update, and route feedback

function [Population, Next] = selectPopulation(Candidates, N)
    total = length(Candidates);
    Next = false(1, total);
    joint = objectiveCVNondominatedMask(Candidates);
    available = find(joint);
    allCV = sum(max(0, Candidates.cons), 2);
    if ~any(allCV <= 1e-12)
        [~, cvOrder] = sort(allCV, 'ascend');
        bridgeCount = max(1, N-numel(available));
        bridge = cvOrder(1:min(total, bridgeCount));
        available = unique([available(:); bridge(:)])';
    end
    if numel(available) < N
        missing = setdiff(1:total, available, 'stable');
        [~, order] = sort(allCV(missing), 'ascend');
        fill = missing(order(1:min(N-numel(available), numel(missing))));
        available = [available, fill];
    end
    CV = sum(max(0, Candidates(available).cons), 2);
    if numel(available) <= N
        chosen = available;
        if numel(chosen) < N
            chosen = [chosen, chosen(randi(numel(chosen), 1, N-numel(chosen)))];
        end
        Next(available) = true;
        Population = Candidates(chosen);
        return;
    end
    feasible = CV <= 1e-12;
    if sum(feasible) > N
        feasibleIndex = available(feasible);
        Obj = normalizeObjectives(Candidates(feasibleIndex).objs);
        delete = truncateByNearestNeighbors(Obj, numel(feasibleIndex)-N);
        selected = feasibleIndex(~delete);
        Next(selected) = true;
    else
        [~, order] = sort(CV, 'ascend');
        selected = available(order(1:N));
        Next(selected) = true;
    end
    Population = Candidates(Next);
end

function delete = truncateByNearestNeighbors(Obj, K)
    distance = pdist2(Obj, Obj);
    distance(1:size(distance, 1)+1:end) = inf;
    delete = false(1, size(Obj, 1));
    while sum(delete) < K
        remain = find(~delete);
        neighborDistance = sort(distance(remain, remain), 2);
        [~, order] = sortrows(neighborDistance);
        delete(remain(order(1))) = true;
    end
end

function keep = objectiveCVNondominatedMask(Candidates)
    Obj = Candidates.objs;
    CV = sum(max(0, Candidates.cons), 2);
    P = size(Obj, 1);
    dominated = false(1, P);
    for i = 1:P-1
        for j = i+1:P
            iNoWorse = all(Obj(i, :) <= Obj(j, :));
            jNoWorse = all(Obj(j, :) <= Obj(i, :));
            iStrict = any(Obj(i, :) < Obj(j, :));
            jStrict = any(Obj(j, :) < Obj(i, :));
            if iNoWorse && iStrict && CV(i) <= CV(j)
                dominated(j) = true;
            elseif jNoWorse && jStrict && CV(j) <= CV(i)
                dominated(i) = true;
            elseif ~iStrict && ~jStrict
                if CV(i) <= CV(j)
                    dominated(j) = true;
                else
                    dominated(i) = true;
                end
            end
        end
    end
    keep = ~dominated;
end

function Archive = updateSharedArchive(Archive, Combined, N, progress, requestedQuota)
    Candidates = [Archive, Combined];
    total = length(Candidates);
    Next = false(1, total);
    objectiveQuota = min(N, max(1, requestedQuota));
    unconstrained = zeros(total, 1);
    first = selectByFrontAndCrowding(Candidates, objectiveQuota, true(1, total), unconstrained);
    Next(first) = true;
    remaining = N-sum(Next);
    if remaining > 0
        feasibleRate = mean(sum(max(0, Candidates.cons), 2) <= 1e-12);
        second = selectByDirection(Candidates, remaining, ~Next, progress, feasibleRate);
        Next(second) = true;
    end
    Archive = Candidates(Next);
end

function selected = selectByDirection(Candidates, quota, allowed, progress, feasibleRate)
    available = find(allowed);
    if quota >= numel(available)
        selected = available;
        return;
    end
    Obj = normalizeObjectives(Candidates(available).objs);
    CV = sum(max(0, Candidates(available).cons), 2);
    CV = log1p(CV);
    CV = CV/max(max(CV), 1e-12);
    [W, nW] = UniformPoint(max(quota, 1), size(Obj, 2));
    Wn = W./max(sqrt(sum(W.^2, 2)), 1e-12);
    On = Obj./max(sqrt(sum(Obj.^2, 2)), 1e-12);
    angle = acos(min(max(Wn*On', -1), 1));
    selectedLocal = false(1, numel(available));
    cvWeight = 1-(1-progress)*(1-feasibleRate);
    for k = 1:min(quota, nW)
        rest = find(~selectedLocal);
        % Direction remains active even when feasibility pressure reaches 1.
        score = angle(k, rest)'/pi+cvWeight*CV(rest);
        [~, best] = min(score);
        selectedLocal(rest(best)) = true;
    end
    while sum(selectedLocal) < quota
        rest = find(~selectedLocal);
        if any(selectedLocal)
            distance = pdist2(Obj(rest, :), Obj(selectedLocal, :));
            diversity = min(distance, [], 2);
        else
            diversity = ones(numel(rest), 1);
        end
        score = diversity+cvWeight*(1-CV(rest));
        [~, best] = max(score);
        selectedLocal(rest(best)) = true;
    end
    selected = available(selectedLocal);
end

function selected = selectByFrontAndCrowding(Candidates, quota, allowed, Constraint)
    available = find(allowed);
    quota = min(quota, numel(available));
    if quota <= 0
        selected = [];
        return;
    end
    Obj = Candidates(available).objs;
    if size(Constraint, 1) == length(Candidates)
        Con = Constraint(available, :);
    else
        Con = Constraint;
    end
    FrontNo = NDSort(Obj, Con, inf);
    CrowdDis = CrowdingDistance(Obj, FrontNo);
    [~, order] = sortrows([FrontNo(:), -CrowdDis(:)], [1 2]);
    selected = available(order(1:quota));
end

function reward = measureRouteCredit(Combined, Next, route, parentIndex, N)
    Obj = normalizeObjectives(Combined.objs);
    CV = sum(max(0, Combined.cons), 2);
    logCV = log1p(CV);
    cvScale = median(logCV(logCV > 0 & isfinite(logCV)));
    if isempty(cvScale) || cvScale <= 0
        cvScale = 1;
    end
    parentObj = Obj(parentIndex, :);
    childObj = Obj(N+(1:N), :);
    parentCV = logCV(parentIndex);
    childCV = logCV(N+(1:N));
    reward = zeros(1, 3);
    for r = 1:3
        take = find(route == r);
        survival = mean(Next(N+take));
        cvGain = mean((tanh((parentCV(take)-childCV(take))/cvScale)+1)/2);
        objGain = mean((tanh(sum(parentObj(take, :), 2)-sum(childObj(take, :), 2))+1)/2);
        distance = pdist2(childObj(take, :), Obj(1:N, :));
        nearest = min(distance, [], 2);
        novelty = mean(nearest./(1+nearest));
        reward(r) = mean([survival, cvGain, objGain, novelty]);
    end
    reward(~isfinite(reward)) = 0;
end

function X = normalizeObjectives(X)
    low = min(X, [], 1);
    high = max(X, [], 1);
    X = (X-low)./max(high-low, 1e-12);
    X(~isfinite(X)) = 0;
end

function probability = softmaxProbabilities(value)
    value = value(:)-max(value);
    probability = exp(value);
    probability = probability/sum(probability);
end
