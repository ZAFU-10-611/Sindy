实验结果与图表保存说明：
========================
- 所有生成的图片请保存至 data/figures/
- 所有 .mat 结果文件请保存至 data/results/
- 日志文件可保存至 data/logs/

在代码中可以使用以下相对路径：
  figures_path = fullfile('data', 'figures');
  results_path = fullfile('data', 'results');
若需自动创建文件夹，可添加：
  if ~exist(figures_path, 'dir'), mkdir(figures_path); end
