function [sparse_correction, sindy_info] = sindy_online(buffer_states, buffer_inputs, base_dynamics_fun, sindy_params)
%% sindy_online - 基于滑动窗口的在线SINDy辨识
    [n_states, window_size] = size(buffer_states);
    n_inputs = size(buffer_inputs, 1);

    fprintf('    [SINDy] 输入数据维度: states %d x %d, inputs %d x %d\n', n_states, window_size, n_inputs, size(buffer_inputs,2));

    % 检查数据是否足够
    if window_size < 10
        fprintf('    [SINDy] 窗口大小 %d < 10，返回空\n', window_size);
        sparse_correction = struct('Xi', [], 'n_nonzero', 0, 'poly_order', sindy_params.poly_order);
        sindy_info = struct('error', inf, 'sparsity', 1, 'Xi', []);
        return;
    end

    % 计算基准模型的预测
    X_base = zeros(n_states, window_size-1);
    for k = 1:window_size-1
        X_base(:,k) = base_dynamics_fun(buffer_states(:,k), buffer_inputs(:,k), 0.05);
    end

    % 残差：真实下一时刻状态 - 基准预测
    X_true = buffer_states(:, 2:end);
    residual = X_true - X_base;
    fprintf('    [SINDy] 残差范数: %f\n', norm(residual,'fro'));

    % 构建特征库
    Theta = build_feature_library(buffer_states(:,1:end-1), buffer_inputs(:,1:end-1), sindy_params.poly_order);
    % Theta 应为 n_samples × n_features
    [n_samples, n_features] = size(Theta);
    fprintf('    [SINDy] 特征库维度: %d 样本 × %d 特征\n', n_samples, n_features);

    % 稀疏回归
    Xi = zeros(n_features, n_states);  % 特征数 × 状态数

    for i = 1:n_states
        Xi(:,i) = sparsify_dynamics(Theta, residual(i,:)', sindy_params.lambda, sindy_params.threshold);
        fprintf('    [SINDy] 状态 %d 非零系数: %d\n', i, sum(Xi(:,i)~=0));
    end

    % 输出
    sparse_correction = struct();
    sparse_correction.Xi = Xi;
    sparse_correction.n_nonzero = sum(Xi(:) ~= 0);
    sparse_correction.poly_order = sindy_params.poly_order;

    % 计算辨识误差
    residual_pred = Theta * Xi;  % n_samples × n_states
    identification_error = norm(residual - residual_pred', 'fro') / (norm(residual, 'fro') + 1e-6);
    sparsity = sparse_correction.n_nonzero / numel(Xi);

    sindy_info = struct();
    sindy_info.error = identification_error;
    sindy_info.sparsity = sparsity;
    sindy_info.Xi = Xi;

    fprintf('    [SINDy] 总非零系数: %d/%d (稀疏度 %.2f%%), 辨识误差: %f\n', ...
        sparse_correction.n_nonzero, numel(Xi), sparsity*100, identification_error);
end