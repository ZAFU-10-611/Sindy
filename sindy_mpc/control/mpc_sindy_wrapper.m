function u = mpc_sindy_wrapper(x, obstacle, ref, sparse_correction, base_dynamics_fun, mpc_params)
%% mpc_sindy_wrapper - 使用 SINDy 修正模型的 MPC
    if isempty(sparse_correction) || ~isfield(sparse_correction, 'Xi') || isempty(sparse_correction.Xi)
        u = mpc_standard_wrapper(x, obstacle, ref, base_dynamics_fun, mpc_params);
        return;
    end

    Xi = sparse_correction.Xi;
    poly_order = sparse_correction.poly_order;

    model_fcn = @(x,u,dt) corrected_dynamics(x, u, dt, base_dynamics_fun, Xi, poly_order);

    if isnumeric(ref) && length(ref)==2
        ref_fun = @(k) ref;
    else
        ref_fun = ref;
    end
    [u, ~] = mpc_solver(x, model_fcn, mpc_params, ref_fun, obstacle);
end

function x_next = corrected_dynamics(x, u, dt, base_fcn, Xi, poly_order)
    x_base = base_fcn(x, u, dt);
    theta = build_feature_library_single(x, u, poly_order);  % 1 x n_features
    correction = (theta * Xi)';  % n_states x 1
    x_next = x_base + correction * dt;
end