function d = decode(X, c)
%DECODE Map unit-box decisions to Top-1 associations and physical resources.
% Link blocks use user-major order: k1m1,k1m2,...,k2m1,... .
    K = c.K;
    M = c.M;
    KM = K*M;
    n = size(X, 1);
    assert(isnumeric(X) && ismatrix(X) && size(X, 2)==K+4*KM && all(isfinite(X(:))), ...
        'cgmre_mec:Decision', 'Expected finite n-by-(K+4KM) decisions.');
    assert(all(X(:)>=0 & X(:)<=1), 'cgmre_mec:UnitBox', 'Decisions must be in [0,1].');
    block = @(start) permute(reshape(X(:, start+(1:KM)).', M, K, n), [3, 2, 1]);
    scores = block(0);
    [~, selected] = max(scores, [], 3); % deterministic ties choose smallest UAV ID
    A = selected == reshape(1:M, 1, 1, M);
    pUnit = block(KM+K);
    bUnit = block(2*KM+K);
    fUnit = block(3*KM+K);
    beta = c.beta_min+(1-c.beta_min)*X(:, KM+(1:K));
    power = A.*(c.P_min_w+(reshape(c.P_max_w, 1, K, 1)-c.P_min_w).*pUnit);
    bw = zeros(n, K, M);
    cpu = bw;
    for m = 1:M
        active = A(:, :, m);
        count = sum(active, 2);
        bCap = max(0, c.B_hz(m)-count*c.b_min_hz);
        fCap = max(0, c.F_hz(m)-count*c.f_min_hz);
        bRequest = bUnit(:, :, m).*active;
        fRequest = fUnit(:, :, m).*active;
        % <= budgets: under-requested capacity remains unused.
        bw(:, :, m) = active*c.b_min_hz + bRequest./max(1, sum(bRequest, 2)).*bCap;
        cpu(:, :, m) = active*c.f_min_hz + fRequest./max(1, sum(fRequest, 2)).*fCap;
    end
    d = struct('association', A, 'selected', selected, 'beta', beta, ...
        'power', power, 'bandwidth', bw, 'cpu', cpu);
end
