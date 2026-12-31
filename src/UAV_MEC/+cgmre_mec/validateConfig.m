function validateConfig(c)
%VALIDATECONFIG Check input dimensions, parameter bounds, and resource floors.
    validateattributes(c.K, {'numeric'}, {'scalar', 'integer', 'positive', 'finite'});
    validateattributes(c.M, {'numeric'}, {'scalar', 'integer', 'positive', 'finite'});
    userFields = {'L_bits', 'L_out_bits', 'P_max_w', 'f_local_hz', ...
        'user_energy_budget_j', 'user_rx_power_w', 'user_kappa', 'T_max_s', 'D_max'};
    uavFields = {'B_hz', 'F_hz', 'uav_energy_budget_j', 'uav_downlink_power_w', ...
        'uav_receive_power_w', 'uav_kappa'};
    for name = userFields
        validateattributes(c.(name{1}), {'numeric'}, {'vector', 'numel', c.K, 'positive', 'finite'});
    end
    for name = uavFields
        validateattributes(c.(name{1}), {'numeric'}, {'vector', 'numel', c.M, 'positive', 'finite'});
    end
    validateattributes(c.h_gain, {'numeric'}, {'size', [c.K, c.M], 'positive', 'finite'});
    scalarFields = {'P_min_w', 'beta_min', 'rho', 'C_enc_cycles_per_bit', ...
        'C_dec_cycles_per_bit', 'a_enc', 'a_dec', 'r_enc', 'r_dec', ...
        'N0_w_per_hz', 'b_min_hz', 'f_min_hz'};
    for name = scalarFields
        validateattributes(c.(name{1}), {'numeric'}, {'scalar', 'positive', 'finite'});
    end
    assert(c.beta_min < 1 && c.r_enc > 1 && c.r_dec > 1, 'cgmre_mec:Semantic', 'Invalid semantic parameters.');
    assert(all(c.D_max <= 1) && all(c.P_max_w >= c.P_min_w), 'cgmre_mec:Bounds', 'Invalid physical bounds.');
    assert(all(c.B_hz >= c.K*c.b_min_hz) && all(c.F_hz >= c.K*c.f_min_hz), ...
        'cgmre_mec:ResourceFloor', 'Each UAV must support K resource floors for unrestricted Top-1 association.');
    if isfield(c, 'rho_user')
        validateattributes(c.rho_user, {'numeric'}, {'vector', 'numel', c.K, 'positive', 'finite'});
    end
end
