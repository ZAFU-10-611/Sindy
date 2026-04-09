function Xi = sparsify_dynamics(Theta, y, lambda, threshold)
%% sparsify_dynamics - 顺序阈值最小二乘（STLS）
    Theta = real(Theta);
    y = real(y);

    % 初始解（岭回归）
    Xi = (Theta' * Theta + lambda * eye(size(Theta,2))) \ (Theta' * y);

    for iter = 1:10
        small_inds = abs(Xi) < threshold;
        Xi(small_inds) = 0;

        big_inds = ~small_inds;
        if sum(big_inds) > 0
            Xi(big_inds) = (Theta(:,big_inds)' * Theta(:,big_inds) + lambda * eye(sum(big_inds))) \ ...
                           (Theta(:,big_inds)' * y);
        end
    end

    Xi = real(Xi);
end