function [anomaly_flag, anomaly_type, confidence] = anomaly_detector(sensor_data, base_dynamics, history_buffer)
%% anomaly_detector - 基于多模态感知的异常检测
% 输入:
%   sensor_data: 结构体，包含 ultrasonic, imu.acceleration, depth_image
%   base_dynamics: 基准动力学模型函数句柄
%   history_buffer: 历史数据缓冲区（简化起见未使用）
% 输出:
%   anomaly_flag: 是否检测到异常
%   anomaly_type: 异常类型 'obstacle'/'dynamics'/'terrain'/'none'
%   confidence: 检测置信度

    % 默认参数（可从外部传入，这里硬编码）
    ultrasonic_thresh = 0.8;
    acc_error_thresh = 0.5;
    depth_var_thresh = 100;

    % 1. 基于超声波的近距障碍检测
    ultrasonic_dist = sensor_data.ultrasonic;
    if ultrasonic_dist < ultrasonic_thresh
        obstacle_detected = true;
        obstacle_conf = 1 - ultrasonic_dist/ultrasonic_thresh;
    else
        obstacle_detected = false;
        obstacle_conf = 0;
    end

    % 2. 基于IMU的动力学异常检测（简化：比较实际加速度与期望）
    % 这里假设 sensor_data 包含 imu.acceleration 实际值
    % 期望加速度用基准模型粗略估计（这里简化，直接使用当前速度变化）
    acc_actual = sensor_data.imu.acceleration;
    % 如果没有历史数据，使用默认值
    if isfield(history_buffer, 'states') && ~isempty(history_buffer.states)
        % 这里可以更复杂计算，但简化
        acc_error = abs(acc_actual - 0.5);  % 假设期望加速度0.5
    else
        acc_error = 0;
    end
    if acc_error > acc_error_thresh
        dynamics_anomaly = true;
        dynamics_conf = min(acc_error / (2*acc_error_thresh), 1.0);
    else
        dynamics_anomaly = false;
        dynamics_conf = 0;
    end

    % 3. 基于深度相机的视觉异常检测（简化：深度图方差）
    depth_image = sensor_data.depth_image;
    if ~isempty(depth_image)
        depth_var = var(depth_image(:));
        if depth_var > depth_var_thresh
            terrain_anomaly = true;
            terrain_conf = min(depth_var / (5*depth_var_thresh), 1.0);
        else
            terrain_anomaly = false;
            terrain_conf = 0;
        end
    else
        terrain_anomaly = false;
        terrain_conf = 0;
    end

    % 4. 综合决策
    confidences = [obstacle_conf, dynamics_conf, terrain_conf];
    types = {'obstacle', 'dynamics', 'terrain'};
    [max_conf, idx] = max(confidences);

    if max_conf > 0.6
        anomaly_flag = true;
        anomaly_type = types{idx};
        confidence = max_conf;
    else
        anomaly_flag = false;
        anomaly_type = 'none';
        confidence = 0;
    end
end