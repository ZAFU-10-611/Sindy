function sensor_data = generate_sensor_data(x, terrain_params, obstacle)
%% generate_sensor_data - 根据真实状态生成模拟传感器数据
    sensor_data = struct();

    % 超声波距离（到障碍物的距离）
    dist_to_obs = norm(x(1:2) - obstacle.position);
    sensor_data.ultrasonic = dist_to_obs + 0.05*randn();  % 加噪声

    % IMU加速度（简化为实际加速度 + 噪声）
    % 这里用当前速度近似，实际应基于动力学
    sensor_data.imu.acceleration = x(4) + 0.1*randn();

    % 深度图像（模拟方差）
    if terrain_params.friction_v < 0.8
        depth_var = 150 + 50*randn();  % 湿滑地面可能深度图像方差大
    else
        depth_var = 50 + 20*randn();
    end
    sensor_data.depth_image = depth_var * ones(10,10);  % 模拟图像
end