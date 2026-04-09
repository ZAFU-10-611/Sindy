function theta = build_feature_library_single(x, u, poly_order)
%% build_feature_library_single - 为单个样本构建特征行向量
    x = x(:);  % 确保列向量
    u = u(:);
    n_states = length(x);
    n_inputs = length(u);

    feature_list = {};

    % 常数项
    feature_list{end+1} = 1;

    % 状态线性项
    for i = 1:n_states
        feature_list{end+1} = x(i);
    end

    % 状态二次项
    if poly_order >= 2
        for i = 1:n_states
            for j = i:n_states
                feature_list{end+1} = x(i) * x(j);
            end
        end
    end

    % 状态三次项
    if poly_order >= 3
        for i = 1:n_states
            for j = i:n_states
                for k = j:n_states
                    feature_list{end+1} = x(i) * x(j) * x(k);
                end
            end
        end
    end

    % 控制输入项
    for i = 1:n_inputs
        feature_list{end+1} = u(i);
    end

    % 状态与控制交互项
    for i = 1:n_states
        for j = 1:n_inputs
            feature_list{end+1} = x(i) * u(j);
        end
    end

    % 将特征列表转换为行向量
    theta = cell2mat(feature_list(:)');  % 行向量
    theta = theta(:)';  % 强制为行向量
end