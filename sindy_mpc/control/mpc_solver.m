function [u_opt, solve_time] = mpc_solver(x0, model_fcn, mpc_params, ref_fun, obstacle)
%% mpc_solver - 通用非线性MPC求解器（基于fmincon），支持参考路径
%   ref_fun: 函数句柄 @(k) 返回第 k 步的参考位置 [x; y]（相对于当前时刻）
    Np = mpc_params.Np;
    dt = 0.05;  % 采样时间，可从参数传入，但此处简化
    nx = length(x0);
    nu = length(mpc_params.u_min);

    U0 = zeros(nu*Np, 1);  % 初始猜测

    % 代价函数
    cost_fun = @(U) mpc_cost(U, x0, model_fcn, ref_fun, obstacle, mpc_params, dt, Np);

    % 控制量上下限约束
    lb = repmat(mpc_params.u_min, Np, 1);
    ub = repmat(mpc_params.u_max, Np, 1);

    % 求解
    options = optimoptions('fmincon', 'Display', 'off', 'Algorithm', 'sqp', 'MaxFunctionEvaluations', 1e4);
    tic;
    [U_opt, ~] = fmincon(cost_fun, U0, [], [], [], [], lb, ub, [], options);
    solve_time = toc;

    u_opt = U_opt(1:nu);
end

function J = mpc_cost(U, x0, model_fcn, ref_fun, obstacle, p, dt, Np)
    nu = length(p.u_min);
    x = x0;
    J = 0;
    for k = 1:Np
        uk = U((k-1)*nu+1 : k*nu);
        x_next = model_fcn(x, uk, dt);
        
        % 参考位置
        ref = ref_fun(k);
        
        % 跟踪代价（仅对位置）
        err = x_next(1:2) - ref;
        J = J + err' * p.Q(1:2,1:2) * err;

        % 控制代价
        J = J + uk' * p.R * uk;

        % 障碍物惩罚
        dist = norm(x_next(1:2) - obstacle.position);
        if dist < obstacle.influence_distance
            penalty = p.obs_weight * exp(- (dist - obstacle.safe_distance)^2 / 0.5);
            J = J + penalty;
        end

        x = x_next;
    end
end