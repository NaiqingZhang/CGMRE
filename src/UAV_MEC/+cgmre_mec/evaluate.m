function [F, G, r] = evaluate(X, c)
%EVALUATE Return latency and distortion objectives, constraint residuals, and optional diagnostics.
    d = cgmre_mec.decode(X, c);
    s = cgmre_mec.semantic(d.beta, c);
    n = size(X, 1);
    K = c.K;
    M = c.M;
    A = d.association;
    h = reshape(c.h_gain, 1, K, M);
    pd = reshape(c.uav_downlink_power_w, 1, 1, M);
    safeB = d.bandwidth + ~A;
    Rul = safeB.*log1p(d.power.*h./(c.N0_w_per_hz*safeB))/log(2);
    Rdl = safeB.*log1p(pd.*h./(c.N0_w_per_hz*safeB))/log(2);
    Rul(~A) = 0;
    Rdl(~A) = 0;
    Tenc = s.Wenc./reshape(c.f_local_hz, 1, K);
    tul = A.*reshape(s.payload, n, K, 1)./(Rul+~A);
    tdec = A.*reshape(s.Wdec, n, K, 1)./(d.cpu+~A);
    tdl = A.*reshape(c.L_out_bits, 1, K, 1)./(Rdl+~A);
    Tul = sum(tul, 3);
    Tdec = sum(tdec, 3);
    Tdl = sum(tdl, 3);
    T = Tenc+Tul+Tdec+Tdl;
    EuEnc = reshape(c.user_kappa.*c.f_local_hz.^2, 1, K).*s.Wenc;
    EuTx = sum(d.power.*tul, 3);
    EuRx = Tdl.*reshape(c.user_rx_power_w, 1, K);
    Eu = EuEnc+EuTx+EuRx;
    EaRx = reshape(sum(tul.*reshape(c.uav_receive_power_w, 1, 1, M), 2), n, M);
    EaCpu = reshape(sum(d.cpu.^2.*reshape(s.Wdec, n, K, 1).*reshape(c.uav_kappa, 1, 1, M), 2), n, M);
    EaTx = reshape(sum(tdl.*pd, 2), n, M);
    Ea = EaRx+EaCpu+EaTx;
    G = [T./reshape(c.T_max_s, 1, K)-1, ...
        s.distortion./reshape(c.D_max, 1, K)-1, ...
        Eu./reshape(c.user_energy_budget_j, 1, K)-1, ...
        Ea./reshape(c.uav_energy_budget_j, 1, M)-1];
    F = [mean(T./reshape(c.T_max_s, 1, K), 2), mean(s.distortion, 2)];
    if nargout > 2
        r = d;
        r.F = F;
        r.G = G;
        r.CV = sum(max(G, 0), 2);
        r.payload = s.payload;
        r.Wenc = s.Wenc;
        r.Wdec = s.Wdec;
        r.distortion = s.distortion;
        r.Rul = Rul;
        r.Rdl = Rdl;
        r.Tenc = Tenc;
        r.Tul = Tul;
        r.Tdec = Tdec;
        r.Tdl = Tdl;
        r.T = T;
        r.Eu = Eu;
        r.Ea = Ea;
        r.EuEnc = EuEnc;
        r.EuTx = EuTx;
        r.EuRx = EuRx;
        r.EaRx = EaRx;
        r.EaCpu = EaCpu;
        r.EaTx = EaTx;
    end
end
