function u = mpc_ekf_wrapper(x_est, obstacle, ref, base_dynamics_fun, mpc_params)
%% mpc_ekf_wrapper - 基于 EKF 估计状态的 MPC（模型仍用基准动力学）
    if isnumeric(ref) && length(ref)==2
        ref_fun = @(k) ref;
    else
        ref_fun = ref;
    end
    [u, ~] = mpc_solver(x_est, base_dynamics_fun, mpc_params, ref_fun, obstacle);
end