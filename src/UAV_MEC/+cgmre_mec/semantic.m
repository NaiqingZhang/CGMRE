function s = semantic(beta, c)
%SEMANTIC Payload size, coding workload, and normalized semantic distortion.
    rho = c.rho;
    if isfield(c, 'rho_user')
        rho = reshape(c.rho_user, 1, []);
    end
    L = reshape(c.L_bits, 1, []);
    s.payload = beta.*L;
    s.Wenc = c.a_enc*c.C_enc_cycles_per_bit*L./beta.^(c.r_enc-1);
    s.Wdec = c.a_dec*c.C_dec_cycles_per_bit*L./beta.^(c.r_dec-1);
    % expm1 avoids cancellation when rho is small.
    s.distortion = exp(-2*log(2)*rho*1).*expm1(2*log(2)*rho.*(1-beta)) ...
        ./(-expm1(-2*log(2)*rho));
end
