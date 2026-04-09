function Theta = build_feature_library(X, U, poly_order)
%% build_feature_library - 构建SINDy特征库（批量）
    [n_states, n_samples] = size(X);
    n_inputs = size(U, 1);

    feature_list = {};

    % 常数项
    feature_list{end+1} = ones(1, n_samples);

    % 状态线性项
    for i = 1:n_states
        feature_list{end+1} = X(i,:);
    end

    % 状态二次项
    if poly_order >= 2
        for i = 1:n_states
            for j = i:n_states
                feature_list{end+1} = X(i,:) .* X(j,:);
            end
        end
    end

    % 状态三次项
    if poly_order >= 3
        for i = 1:n_states
            for j = i:n_states
                for k = j:n_states
                    feature_list{end+1} = X(i,:) .* X(j,:) .* X(k,:);
                end
            end
        end
    end

    % 控制输入项
    for i = 1:n_inputs
        feature_list{end+1} = U(i,:);
    end

    % 状态与控制交互项
    for i = 1:n_states
        for j = 1:n_inputs
            feature_list{end+1} = X(i,:) .* U(j,:);
        end
    end

    % 堆叠成矩阵 [n_features x n_samples]
    Theta = cell2mat(feature_list')';
end