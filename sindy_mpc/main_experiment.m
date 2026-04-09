%% main_experiment.m
% 主脚本：运行所有场景与对比方法
% 调用外部函数：set_params, define_scenarios, run_scenario, plot_results

clear; close all; clc;

%% 0. 初始化路径与数据文件夹
root_path = fileparts(mfilename('fullpath'));
addpath(genpath(root_path));

data_path = fullfile(root_path, 'data');
figures_path = fullfile(data_path, 'figures');
results_path = fullfile(data_path, 'results');

if ~exist(data_path,'dir'), mkdir(data_path); end
if ~exist(figures_path,'dir'), mkdir(figures_path); end
if ~exist(results_path,'dir'), mkdir(results_path); end

fprintf('数据将保存至: %s\n', data_path);

%% 1. 加载参数与场景
params = set_params();
scenarios = define_scenarios();

%% 2. 运行实验
all_results = {};
for s = 1:length(scenarios)
    fprintf('\n===== 场景 %d: %s =====\n', s, scenarios(s).name);
    result = run_scenario(scenarios(s), params);
    all_results{s} = result;
end

%% 3. 保存结果
save(fullfile(results_path, 'all_results.mat'), 'all_results', 'scenarios', 'params');
fprintf('\n结果已保存至: %s\n', results_path);

%% 4. 绘图（调用外部独立的 plot_results.m 文件）
plot_results(all_results, scenarios, figures_path);
fprintf('\n=== 实验完成 ===\n');