function result = run_scenario(scenario, params, update_mode)
%% run_scenario - 运行单个场景，包含所有对比方法
    if nargin < 3
        update_mode = 'triggered';
    end
    
    result.scenario_name = scenario.name;
    % 仅保留四种方法
    methods = {'sindy', 'standard', 'ekf', 'ideal'};

    for i = 1:length(methods)
        method = methods{i};
        fprintf('  运行 %s ...\n', method);
        result.(method) = simulate_one_method(scenario, params, method, update_mode);
    end
end

function out = simulate_one_method(scenario, params, method, update_mode)
    dt = params.dt;
    T = scenario.T;
    n_steps = floor(T/dt);

    x0 = [0;0;0;0.5;0];
    x_traj = zeros(5, n_steps);
    u_traj = zeros(2, n_steps-1);
    x_traj(:,1) = x0;

    if scenario.dynamic_obstacle
        obs_pos0 = scenario.obstacles.position;
        obs_vel = scenario.obstacle_velocity;
    end

    % 根据方法初始化特定模块
    switch method
        case 'sindy'
            buffer_states = zeros(5, params.sindy.window_size);
            buffer_inputs = zeros(2, params.sindy.window_size);
            buffer_idx = 1;
            sparse_correction = struct('Xi', [], 'n_nonzero', 0, 'poly_order', params.sindy.poly_order);
            sindy_info = struct('error', inf, 'sparsity', 1, 'Xi', []);
            forced_sparse = [];
        case 'ekf'
            ekf = initialize_ekf(dt);
        otherwise
            % 无需额外初始化
    end

    % 参考函数：固定目标点
    goal = scenario.goal;
    ref_fun = @(k) goal;

    min_dist = inf;
    collision = false;

    for k = 1:n_steps-1
        terrain_params = get_terrain_params(scenario, k*dt);

        if scenario.dynamic_obstacle
            current_obs_pos = obs_pos0 + obs_vel * k * dt;
            obstacle = struct('position', current_obs_pos, ...
                'safe_distance', scenario.obstacles.safe_distance, ...
                'influence_distance', scenario.obstacles.influence_distance);
        else
            obstacle = scenario.obstacles;
        end

        sensor_data = generate_sensor_data(x_traj(:,k), terrain_params, obstacle);

        % ========== 控制量计算 ==========
        switch method
            case 'sindy'
                % 更新缓冲区
                if k > 1
                    buffer_states(:, buffer_idx) = x_traj(:,k);
                    buffer_inputs(:, buffer_idx) = u_traj(:,k-1);
                    buffer_idx = mod(buffer_idx, params.sindy.window_size) + 1;
                end

                % 强制触发 SINDy 辨识（时间步50）
                if k == 50
                    fprintf('    时间步 %d：强制触发 SINDy\n', k);
                    if buffer_idx == 1
                        buf_states = buffer_states;
                        buf_inputs = buffer_inputs;
                    else
                        buf_states = [buffer_states(:, buffer_idx:end), buffer_states(:, 1:buffer_idx-1)];
                        buf_inputs = [buffer_inputs(:, buffer_idx:end), buffer_inputs(:, 1:buffer_idx-1)];
                    end
                    valid_cols = ~all(buf_states == 0, 1);
                    buf_states = buf_states(:, valid_cols);
                    buf_inputs = buf_inputs(:, valid_cols);
                    fprintf('        有效数据长度: %d\n', size(buf_states,2));
                    
                    [forced_sparse, forced_info] = sindy_online(buf_states, buf_inputs, ...
                        @base_dynamics, params.sindy);
                    
                    if isempty(forced_sparse) || isempty(forced_sparse.Xi)
                        fprintf('        SINDy 返回空数据\n');
                    else
                        fprintf('        SINDy 成功，Xi 大小 %dx%d，非零项 %d\n', ...
                            size(forced_sparse.Xi,1), size(forced_sparse.Xi,2), forced_sparse.n_nonzero);
                    end
                    sparse_correction = forced_sparse;
                    sindy_info = forced_info;
                end

                % 异常检测触发更新
                if strcmp(update_mode, 'triggered')
                    [anomaly_flag, ~, conf] = anomaly_detector(sensor_data, @base_dynamics, []);
                    if anomaly_flag && conf > params.detection.confidence_thresh
                        if buffer_idx == 1
                            buf_states = buffer_states;
                            buf_inputs = buffer_inputs;
                        else
                            buf_states = [buffer_states(:, buffer_idx:end), buffer_states(:, 1:buffer_idx-1)];
                            buf_inputs = [buffer_inputs(:, buffer_idx:end), buffer_inputs(:, 1:buffer_idx-1)];
                        end
                        valid_cols = ~all(buf_states == 0, 1);
                        buf_states = buf_states(:, valid_cols);
                        buf_inputs = buf_inputs(:, valid_cols);
                        [sparse_correction, sindy_info] = sindy_online(buf_states, buf_inputs, ...
                            @base_dynamics, params.sindy);
                    end
                end

                u_k = mpc_sindy_wrapper(x_traj(:,k), obstacle, ref_fun, ...
                    sparse_correction, @base_dynamics, params.mpc);

            case 'standard'
                u_k = mpc_standard_wrapper(x_traj(:,k), obstacle, ref_fun, ...
                    @base_dynamics, params.mpc);

            case 'ekf'
                z = x_traj(1:3, k) + 0.01*randn(3,1);
                ekf = ekf_predict(ekf, u_traj(:, max(1,k-1)));
                ekf = ekf_update(ekf, z);
                x_est = ekf.x;
                u_k = mpc_ekf_wrapper(x_est, obstacle, ref_fun, ...
                    @base_dynamics, params.mpc);

            case 'ideal'
                true_model = @(x,u,dt) true_dynamics(x,u,dt,terrain_params);
                u_k = mpc_solver(x_traj(:,k), true_model, params.mpc, ref_fun, obstacle);
        end

        x_next = true_dynamics(x_traj(:,k), u_k, dt, terrain_params);

        dist = norm(x_next(1:2) - obstacle.position);
        min_dist = min(min_dist, dist);
        if dist < obstacle.safe_distance
            collision = true;
        end

        x_traj(:,k+1) = x_next;
        u_traj(:,k) = u_k;

        if norm(x_next(1:2) - scenario.goal) < 0.3
            x_traj = x_traj(:,1:k+1);
            u_traj = u_traj(:,1:k);
            break;
        end
    end

    out = struct();
    out.x_traj = x_traj;
    out.u_traj = u_traj;
    out.success = ~collision;
    out.min_obstacle_distance = min_dist;
    out.completion_time = size(x_traj,2) * dt;
    out.control_energy = sum(sum(u_traj.^2,1)) * dt;
    
    if strcmp(method, 'sindy')
        if exist('forced_sparse', 'var') && ~isempty(forced_sparse) && ~isempty(forced_sparse.Xi)
            out.sparse_correction = forced_sparse;
            out.sindy_info = forced_info;
        elseif exist('sparse_correction', 'var') && ~isempty(sparse_correction) && ~isempty(sparse_correction.Xi)
            out.sparse_correction = sparse_correction;
            out.sindy_info = sindy_info;
        else
            out.sparse_correction = struct('Xi', [], 'n_nonzero', 0, 'poly_order', params.sindy.poly_order);
            out.sindy_info = struct('error', inf, 'sparsity', 1, 'Xi', []);
        end
    end
end

function ekf = initialize_ekf(dt)
    ekf = struct();
    ekf.dt = dt;
    ekf.x = [0;0;0;0.5;0];
    ekf.P = eye(5);
    ekf.Q = diag([0.01,0.01,0.01,0.1,0.1]);
    ekf.R = diag([0.01,0.01,0.01]);
end

function ekf = ekf_predict(ekf, u)
    x = ekf.x;
    dt = ekf.dt;
    x_pred = base_dynamics(x, u, dt);
    F = [1,0,-dt*x(4)*sin(x(3)), dt*cos(x(3)),0;
         0,1, dt*x(4)*cos(x(3)), dt*sin(x(3)),0;
         0,0,1,0,dt;
         0,0,0,1,0;
         0,0,0,0,1];
    ekf.x = x_pred;
    ekf.P = F * ekf.P * F' + ekf.Q;
end

function ekf = ekf_update(ekf, z)
    H = [eye(3), zeros(3,2)];
    y = z - H * ekf.x;
    S = H * ekf.P * H' + ekf.R;
    K = ekf.P * H' / S;
    ekf.x = ekf.x + K * y;
    ekf.P = (eye(5) - K * H) * ekf.P;
end