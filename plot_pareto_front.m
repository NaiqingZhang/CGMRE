function ax = plot_pareto_front(result, options)
%PLOT_PARETO_FRONT Plot the feasible nondominated solutions from run_cgmre.
%   r = run_cgmre;
%   ax = plot_pareto_front(r);
%   plot_pareto_front(r, 'ShowReference', false);
%   exportgraphics(ax, 'front.png', 'Resolution', 300);
%
%   Standard cases use the same reference sample as the benchmark metrics.
%   UAV-MEC has no known reference front. All points use original objective
%   coordinates. Discontinuous regions are never joined by lines.
%
% SPDX-License-Identifier: MIT

    arguments
        result (1,1) struct
        options.ShowReference (1,1) logical = true
    end
    assert(all(isfield(result, {'Problem','M','FE','Front'})), ...
        'CGMRE:PlotInput', 'Pass a single result from run_cgmre.');
    m = result.M;
    validateattributes(m, {'numeric'}, {'scalar','integer','>=',2,'<=',3});
    F = result.Front;
    validateattributes(F, {'numeric'}, {'real','finite','2d','ncols',m});
    isMEC = isfield(result, 'FirstFeasibleFE');
    ref = [];
    if options.ShowReference && ~isMEC && isfield(result, 'ReferenceFront')
        ref = result.ReferenceFront;
        if ~isempty(ref)
            validateattributes(ref, {'numeric'}, {'real','finite','2d','ncols',m});
        end
    end

    name = string(result.Problem);
    labels = {'f_1','f_2','f_3'};
    if isMEC
        name = "UAV-MEC / " + name;
        labels = {'Mean normalized latency','Mean semantic distortion'};
    end
    fig = figure('Color','w','Name',char("CGMRE / " + name), ...
        'NumberTitle','off','Units','pixels','Position',[100 100 720 540]);
    ax = axes('Parent',fig,'FontSize',11,'LineWidth',0.8, ...
        'TickDir','out','GridAlpha',0.12,'Box','off');
    hold(ax,'on');
    grid(ax,'on');

    % Give discrete and densely sampled reference sets distinct marker sizes.
    if ~isempty(ref)
        if size(ref,1) < 150
            drawPoints(ax, ref, 'x', 8, [0.25 0.36 0.49], 'PlatEMO reference');
        else
            drawPoints(ax, ref, '.', 4, [0.64 0.73 0.81], 'PlatEMO reference');
        end
    end
    if ~isempty(F)
        drawPoints(ax, F, 'o', 6, [0.82 0.26 0.09], 'CGMRE');
    end
    if m == 3
        box(ax,'on');
        view(ax, 42, 25);
        zlabel(ax,labels{3});
    end
    xlabel(ax,labels{1});
    ylabel(ax,labels{2});
    title(ax, name, 'Interpreter','none','FontSize',15);
    if isempty(F)
        info = sprintf('%d evaluations  |  No feasible solution in the final population', result.FE);
    else
        info = sprintf('%d evaluations  |  %d feasible nondominated solutions', ...
            result.FE, size(F,1));
    end
    subtitle(ax,{info, ' '},'Interpreter','none','FontSize',10,'Color',[0.24 0.29 0.36]);
    if ~isempty(F) || ~isempty(ref)
        axis(ax,'padded');
        legend(ax,'Location','southoutside','Orientation','horizontal','Box','off');
    else
        set(ax,'XTick',[],'YTick',[],'ZTick',[]);
        text(ax,0.5,0.5,'Try a larger evaluation budget.', ...
            'Units','normalized','HorizontalAlignment','center','Color',[0.34 0.39 0.45]);
    end
    hold(ax,'off');
end

function drawPoints(ax, values, marker, markerSize, color, label)
    coords = num2cell(values,1);
    style = {'LineStyle','none','Marker',marker,'Color',color, ...
        'MarkerFaceColor',color,'MarkerSize',markerSize,'LineWidth',1.1, ...
        'DisplayName',label};
    if size(values,2) == 2
        plot(ax,coords{:},style{:});
    else
        plot3(ax,coords{:},style{:});
    end
end
