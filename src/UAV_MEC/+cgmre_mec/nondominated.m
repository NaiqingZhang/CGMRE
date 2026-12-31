function idx = nondominated(F)
% Exact two-objective minimization front, one row per unique objective pair.
    if isempty(F)
        idx = zeros(0, 1);
        return;
    end
    assert(size(F, 2)==2 && all(isfinite(F(:))), 'cgmre_mec:Front', 'Expected finite 2-D objectives.');
    [~, order] = sortrows(F, [1, 2]);
    best = inf;
    keep = false(size(order));
    for j = 1:numel(order)
        if F(order(j), 2)<best
            keep(j) = true;
            best = F(order(j), 2);
        end
    end
    idx = order(keep);
end
