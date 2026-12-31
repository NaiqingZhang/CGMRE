classdef CGMRESemanticMEC < PROBLEM
% <2026> <multi> <real> <constrained>
% Static multi-UAV semantic mobile edge computing.
%
% Decisions are decoded deterministically. The evaluator tracks the first
% feasible solution at evaluation granularity and enforces the exact FE cap.

    properties (SetAccess = private)
        Config
        FirstFeasibleFE = NaN
        EvaluationLedger = zeros(0, 3) % FE before call, requested rows, evaluated rows
        Reference = [1.05, 0.50]
    end

    methods
        function Setting(Problem)
            source = Problem.ParameterSet('typical');
            Problem.Config = cgmre_mec.loadConfig(source);
            K = Problem.Config.K;
            M = Problem.Config.M;
            Problem.M = 2;
            Problem.D = K + 4*K*M;
            Problem.lower = zeros(1, Problem.D);
            Problem.upper = ones(1, Problem.D);
            Problem.encoding = ones(1, Problem.D);
        end

        function Population = Initialization(Problem, N)
            if nargin < 2
                N = Problem.N;
            end
            Population = Problem.Evaluation(rand(N, Problem.D));
        end

        function Population = Evaluation(Problem, decisions, varargin)
            requested = size(decisions, 1);
            if requested == 0
                Population = SOLUTION.empty(1, 0);
                return;
            end
            before = Problem.FE;
            remaining = Problem.maxFE - before;
            if remaining <= 0
                error('CGMRE:MECBudgetStop', 'The exact evaluation budget is exhausted.');
            end

            count = min(requested, remaining);
            if count < requested
                decisions = decisions(1:count, :);
                for j = 1:numel(varargin)
                    if size(varargin{j}, 1) == requested
                        varargin{j} = varargin{j}(1:count, :);
                    end
                end
            end
            decisions = Problem.CalDec(decisions);
            [F, G] = cgmre_mec.evaluate(decisions, Problem.Config);
            if isnan(Problem.FirstFeasibleFE)
                first = find(all(G <= 0, 2), 1);
                if ~isempty(first)
                    Problem.FirstFeasibleFE = before + first;
                end
            end

            Population = SOLUTION(decisions, F, G, varargin{:});
            Problem.FE = before + count;
            Problem.EvaluationLedger(end+1, :) = [before, requested, count];
            if count < requested
                error('CGMRE:MECBudgetStop', ...
                    'Terminal batch clipped after %d evaluated candidates.', count);
            end
        end

        function F = CalObj(Problem, decisions)
            F = cgmre_mec.evaluate(decisions, Problem.Config);
        end

        function G = CalCon(Problem, decisions)
            [~, G] = cgmre_mec.evaluate(decisions, Problem.Config);
        end

        function reference = GetOptimum(~, ~)
            reference = [];
        end

        function reference = GetPF(~)
            reference = [];
        end
    end
end
