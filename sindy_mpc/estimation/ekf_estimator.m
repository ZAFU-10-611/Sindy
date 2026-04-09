function ekf = ekf_estimator(ekf, u, z, dt)
%% ekf_estimator - 扩展卡尔曼滤波器一步更新
% 输入:
%   ekf: 上一时刻的EKF结构体，包含 x, P, Q, R
%   u: 控制输入 [2x1]
%   z: 观测值 [3x1] (位置和航向)
%   dt: 采样时间
% 输出:
%   ekf: 更新后的EKF结构体

    % 预测步
    x_pred = base_dynamics(ekf.x, u, dt);
    % 计算雅可比 F = df/dx (解析形式)
    theta = ekf.x(3);
    v = ekf.x(4);
    F = [1, 0, -v*sin(theta)*dt, cos(theta)*dt, 0;
         0, 1,  v*cos(theta)*dt, sin(theta)*dt, 0;
         0, 0, 1, 0, dt;
         0, 0, 0, 1, 0;
         0, 0, 0, 0, 1];
    P_pred = F * ekf.P * F' + ekf.Q;

    % 更新步
    H = [eye(3), zeros(3,2)];  % 观测矩阵
    y = z - H * x_pred;
    S = H * P_pred * H' + ekf.R;
    K = P_pred * H' / S;
    x_upd = x_pred + K * y;
    P_upd = (eye(5) - K * H) * P_pred;

    % 存储
    ekf.x = x_upd;
    ekf.P = P_upd;
end