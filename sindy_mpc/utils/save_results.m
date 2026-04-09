function save_results(all_results, scenarios, params, filepath)
%% save_results - 保存结果到.mat文件
    save(filepath, 'all_results', 'scenarios', 'params');
end