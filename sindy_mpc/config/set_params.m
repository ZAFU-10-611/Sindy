function params = set_params()
%% set_params - 设置仿真、MPC、SINDy参数
    params = struct();

    % 仿真参数
    params.dt = 0.05;                 % 采样时间 (s)
    params.T = 45;                     % 最大仿真时间 (s)

    % MPC参数
    params.mpc.Np = 20;                 % 预测时域
    params.mpc.Nc = 10;                 % 控制时域
    params.mpc.Q = diag([10,10,1,0.1,0.1]);   % 状态权重 [x,y,theta,v,omega]
    params.mpc.R = diag([0.1, 0.5]);     % 控制权重 [v, omega]
    params.mpc.u_min = [0; -1.0];        % 最小控制量 [速度; 角速度]
    params.mpc.u_max = [2.0; 1.0];       % 最大控制量
    params.mpc.obs_weight = 100;          % 障碍物惩罚权重
    params.mpc.safe_dist = 0.5;           % 安全距离 (m)
    params.mpc.influence_dist = 2.0;      % 障碍物影响距离 (m)

    % SINDy参数
    params.sindy.window_size = 30;        % 滑动窗口大小
    params.sindy.update_freq = 5;          % 更新频率（步数）
    params.sindy.poly_order = 2;           % 多项式阶数
    params.sindy.lambda = 1e-4;            % 正则化系数
    params.sindy.threshold = 0.05;         % 稀疏阈值

    % 异常检测参数
    params.detection.ultrasonic_thresh = 0.8;   % 超声波阈值 (m)
    params.detection.acc_error_thresh = 0.5;    % 加速度误差阈值 (m/s^2)
    params.detection.depth_var_thresh = 100;    % 深度图像方差阈值
    params.detection.confidence_thresh = 0.6;   % 置信度阈值
end