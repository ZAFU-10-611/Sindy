function plot_results(all_results, scenarios, save_path)
%% plot_results - 生成论文级图表并保存（支持四个场景、四种方法）
    n_scenes = length(scenarios);
    
    % ========== 图1：各场景轨迹对比（自动适应行列布局） ==========
    n_cols = ceil(sqrt(n_scenes));
    n_rows = ceil(n_scenes / n_cols);
    figure('Position', [50, 50, 500*n_cols, 400*n_rows]);

    methods = {'sindy', 'standard', 'ekf', 'ideal'};
    method_names = {'SINDy-MPC', '标准MPC', 'EKF-MPC', '理想MPC'};
    colors = lines(4);
    line_styles = {'-', '--', '-.', ':'};

    for s = 1:n_scenes
        subplot(n_rows, n_cols, s);
        hold on; grid on; box on;

        res = all_results{s};
        obs = scenarios(s).obstacles;

        % 绘制障碍物安全区域
        th = 0:pi/50:2*pi;
        x_safe = obs.safe_distance * cos(th) + obs.position(1);
        y_safe = obs.safe_distance * sin(th) + obs.position(2);
        fill(x_safe, y_safe, 'r', 'FaceAlpha', 0.1, 'EdgeColor', 'r', 'LineWidth', 1);

        x_infl = obs.influence_distance * cos(th) + obs.position(1);
        y_infl = obs.influence_distance * sin(th) + obs.position(2);
        plot(x_infl, y_infl, 'r--', 'LineWidth', 1);

        plot(obs.position(1), obs.position(2), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');

        % 目标点
        plot(scenarios(s).goal(1), scenarios(s).goal(2), 'g*', 'MarkerSize', 15, 'LineWidth', 2);

        % 绘制各方法轨迹
        legend_entries = [];
        legend_names = {};
        for m = 1:length(methods)
            if isfield(res, methods{m}) && isfield(res.(methods{m}), 'x_traj')
                x_traj = res.(methods{m}).x_traj;
                h = plot(x_traj(1,:), x_traj(2,:), 'Color', colors(m,:), ...
                    'LineStyle', line_styles{m}, 'LineWidth', 1.5);
                legend_entries = [legend_entries, h];
                legend_names{end+1} = method_names{m};
            end
        end

        xlabel('X (m)'); ylabel('Y (m)');
        title(sprintf('场景 %d: %s', s, scenarios(s).name));
        if s == 1 && ~isempty(legend_entries)
            legend(legend_entries, legend_names, 'Location', 'best', 'FontSize', 8);
        end
        axis equal; xlim([-1,12]); ylim([-1,7]);
    end

    sgtitle('避障轨迹对比', 'FontSize', 16, 'FontWeight', 'bold');
    saveas(gcf, fullfile(save_path, 'trajectories.fig'));
    print(fullfile(save_path, 'trajectories'), '-dpng', '-r300');

    % ========== 图2：性能指标柱状图（四种方法） ==========
    figure('Position', [100, 100, 1200, 400]);

    % 收集指标
    min_dist_data = zeros(n_scenes, length(methods));
    energy_data = zeros(n_scenes, length(methods));
    time_data = zeros(n_scenes, length(methods));

    for s = 1:n_scenes
        res = all_results{s};
        for m = 1:length(methods)
            min_dist_data(s,m) = res.(methods{m}).min_obstacle_distance;
            energy_data(s,m) = res.(methods{m}).control_energy;
            time_data(s,m) = res.(methods{m}).completion_time;
        end
    end

    % 最小距离
    subplot(1,3,1);
    bar(min_dist_data);
    set(gca, 'XTickLabel', {scenarios.name});
    ylabel('最小距离 (m)'); title('避障安全性');
    legend(method_names, 'Location', 'best'); grid on;

    % 控制能量
    subplot(1,3,2);
    bar(energy_data);
    set(gca, 'XTickLabel', {scenarios.name});
    ylabel('控制能量'); title('能耗对比');
    grid on;

    % 完成时间
    subplot(1,3,3);
    bar(time_data);
    set(gca, 'XTickLabel', {scenarios.name});
    ylabel('完成时间 (s)'); title('效率对比');
    grid on;

    sgtitle('性能指标对比', 'FontSize', 14, 'FontWeight', 'bold');
    saveas(gcf, fullfile(save_path, 'metrics.fig'));
    print(fullfile(save_path, 'metrics'), '-dpng', '-r300');

    % ========== 图3：SINDy稀疏模式热力图（仅当有数据时） ==========
    has_sparse = false;
    for s = 1:n_scenes
        if isfield(all_results{s}, 'sindy') && isfield(all_results{s}.sindy, 'sparse_correction') && ...
           ~isempty(all_results{s}.sindy.sparse_correction) && ...
           isfield(all_results{s}.sindy.sparse_correction, 'Xi') && ...
           ~isempty(all_results{s}.sindy.sparse_correction.Xi)
            has_sparse = true;
            break;
        end
    end

    if has_sparse
        sparse_scenes = [];
        for s = 1:n_scenes
            if isfield(all_results{s}, 'sindy') && isfield(all_results{s}.sindy, 'sparse_correction') && ...
               ~isempty(all_results{s}.sindy.sparse_correction) && ...
               isfield(all_results{s}.sindy.sparse_correction, 'Xi') && ...
               ~isempty(all_results{s}.sindy.sparse_correction.Xi)
                sparse_scenes = [sparse_scenes, s];
            end
        end
        n_sparse = length(sparse_scenes);
        if n_sparse > 0
            figure('Position', [150, 150, 400*n_sparse, 400]);
            for idx = 1:n_sparse
                s = sparse_scenes(idx);
                subplot(1, n_sparse, idx);
                Xi = all_results{s}.sindy.sparse_correction.Xi;
                imagesc(abs(Xi));
                colorbar;
                xlabel('状态变量 (x,y,θ,v,ω)');
                ylabel('特征函数索引');
                title(sprintf('场景%d: %s', s, scenarios(s).name));
                sparsity = sum(Xi(:)~=0) / numel(Xi);
                text(0.5, -0.1, sprintf('稀疏度: %.2f%%', sparsity*100), ...
                     'Units', 'normalized', 'HorizontalAlignment', 'center');
            end
            sgtitle('SINDy稀疏系数矩阵', 'FontSize', 14);
            saveas(gcf, fullfile(save_path, 'sparsity.fig'));
            print(fullfile(save_path, 'sparsity'), '-dpng', '-r300');
        end
    else
        fprintf('警告：所有场景的 sparse_correction.Xi 均为空，跳过热图生成。\n');
    end
end