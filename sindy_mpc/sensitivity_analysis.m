%% sensitivity_analysis.m
% 参数敏感性分析：阈值、窗口大小、多项式阶数对SINDy-MPC性能的影响
clear; close all; clc;

% 加载参数和场景
params = set_params();
scenarios = define_scenarios();
scene_idx = 1;  % 使用场景1（湿滑地面）进行分析

% 定义要分析的参数范围
thresholds = [0.01, 0.03, 0.05, 0.08, 0.1];
window_sizes = [15, 20, 30, 40, 50];
poly_orders = [1, 2, 3];

% 存储结果
results_threshold = [];
results_window = [];
results_poly = [];

%% 1. 分析阈值 threshold 的影响
fprintf('\n===== 阈值敏感性分析 =====\n');
for i = 1:length(thresholds)
    params.sindy.threshold = thresholds(i);
    % 运行场景（只运行sindy方法，不跑其他对比以节省时间）
    result = run_scenario(scenarios(scene_idx), params);
    sindy_res = result.sindy;
    
    % 提取指标
    res.threshold = thresholds(i);
    res.min_dist = sindy_res.min_obstacle_distance;
    res.control_energy = sindy_res.control_energy;
    res.completion_time = sindy_res.completion_time;
    if isfield(sindy_res, 'sindy_info')
        res.sindy_error = sindy_res.sindy_info.error;
        res.sparsity = sindy_res.sindy_info.sparsity;
    else
        res.sindy_error = NaN;
        res.sparsity = NaN;
    end
    results_threshold = [results_threshold; res];
    fprintf('阈值 %.2f 完成\n', thresholds(i));
end

%% 2. 分析窗口大小 window_size 的影响
fprintf('\n===== 窗口大小敏感性分析 =====\n');
params = set_params();  % 重置参数
for i = 1:length(window_sizes)
    params.sindy.window_size = window_sizes(i);
    result = run_scenario(scenarios(scene_idx), params);
    sindy_res = result.sindy;
    
    res.window_size = window_sizes(i);
    res.min_dist = sindy_res.min_obstacle_distance;
    res.control_energy = sindy_res.control_energy;
    res.completion_time = sindy_res.completion_time;
    if isfield(sindy_res, 'sindy_info')
        res.sindy_error = sindy_res.sindy_info.error;
        res.sparsity = sindy_res.sindy_info.sparsity;
    else
        res.sindy_error = NaN;
        res.sparsity = NaN;
    end
    results_window = [results_window; res];
    fprintf('窗口大小 %d 完成\n', window_sizes(i));
end

%% 3. 分析多项式阶数 poly_order 的影响
fprintf('\n===== 多项式阶数敏感性分析 =====\n');
params = set_params();
for i = 1:length(poly_orders)
    params.sindy.poly_order = poly_orders(i);
    result = run_scenario(scenarios(scene_idx), params);
    sindy_res = result.sindy;
    
    res.poly_order = poly_orders(i);
    res.min_dist = sindy_res.min_obstacle_distance;
    res.control_energy = sindy_res.control_energy;
    res.completion_time = sindy_res.completion_time;
    if isfield(sindy_res, 'sindy_info')
        res.sindy_error = sindy_res.sindy_info.error;
        res.sparsity = sindy_res.sindy_info.sparsity;
    else
        res.sindy_error = NaN;
        res.sparsity = NaN;
    end
    results_poly = [results_poly; res];
    fprintf('阶数 %d 完成\n', poly_orders(i));
end

%% 4. 绘图
figure('Position', [100, 100, 1200, 600]);

% 阈值影响
subplot(2,3,1);
plot([results_threshold.threshold], [results_threshold.min_dist], '-o');
xlabel('阈值'); ylabel('最小距离 (m)'); title('阈值 vs 安全性'); grid on;

subplot(2,3,2);
plot([results_threshold.threshold], [results_threshold.control_energy], '-o');
xlabel('阈值'); ylabel('控制能量'); title('阈值 vs 能耗'); grid on;

subplot(2,3,3);
plot([results_threshold.threshold], [results_threshold.sindy_error], '-o');
xlabel('阈值'); ylabel('辨识误差'); title('阈值 vs 辨识误差'); grid on;

% 窗口大小影响
subplot(2,3,4);
plot([results_window.window_size], [results_window.min_dist], '-o');
xlabel('窗口大小'); ylabel('最小距离 (m)'); title('窗口 vs 安全性'); grid on;

subplot(2,3,5);
plot([results_window.window_size], [results_window.control_energy], '-o');
xlabel('窗口大小'); ylabel('控制能量'); title('窗口 vs 能耗'); grid on;

subplot(2,3,6);
plot([results_window.window_size], [results_window.sindy_error], '-o');
xlabel('窗口大小'); ylabel('辨识误差'); title('窗口 vs 辨识误差'); grid on;

sgtitle('参数敏感性分析', 'FontSize', 14);

% 保存图片
saveas(gcf, fullfile('data/figures', 'sensitivity_analysis.fig'));
print(fullfile('data/figures', 'sensitivity_analysis'), '-dpng', '-r300');

fprintf('\n敏感性分析完成，结果已保存。\n');