function metrics = compute_metrics(result)
%% compute_metrics - 从仿真结果计算性能指标
    metrics.success = result.success;
    metrics.min_dist = result.min_obstacle_distance;
    metrics.completion_time = result.completion_time;
    metrics.control_energy = result.control_energy;
end