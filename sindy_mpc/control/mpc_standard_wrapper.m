function u = mpc_standard_wrapper(x, obstacle, ref, base_dynamics_fun, mpc_params)
%% mpc_standard_wrapper - 使用基准动力学模型的 MPC
%   ref: 可以是固定目标点 [x; y] 或函数句柄
    if isnumeric(ref) && length(ref)==2
        ref_fun = @(k) ref;  % 固定点
    else
        ref_fun = ref;       % 已经是函数句柄
    end
    [u, ~] = mpc_solver(x, base_dynamics_fun, mpc_params, ref_fun, obstacle);
end