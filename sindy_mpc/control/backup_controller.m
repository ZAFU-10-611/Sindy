function u = backup_controller(x, goal, params)
%% backup_controller - 备份控制器（势场法）
    if nargin < 3
        params = struct('u_min', [0; -1.0], 'u_max', [2.0; 1.0]);
    end

    error_pos = goal - x(1:2);
    dist = norm(error_pos);
    u = zeros(2,1);
    u(1) = min(1.0, 0.5 + 0.5*dist);  % 速度随距离增加

    if dist > 0.1
        desired_theta = atan2(error_pos(2), error_pos(1));
        theta_error = desired_theta - x(3);
        theta_error = atan2(sin(theta_error), cos(theta_error));
        u(2) = 0.5 * theta_error;
    end

    % 限幅
    u = max(min(u, params.u_max), params.u_min);
end