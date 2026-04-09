function params = get_terrain_params(scenario, t)
%% get_terrain_params - 根据场景和时间获取地形参数
    params = struct('friction_v', 1.0, 'friction_omega', 1.0);
    
    switch scenario.terrain_type
        case 0  % 平整
            params.friction_v = 1.0;
            params.friction_omega = 1.0;
        case 1  % 坑洼（随时间波动）
            params.friction_v = 0.8 + 0.1*sin(2*pi*t);
            params.friction_omega = 0.85 + 0.1*cos(2*pi*t);
        case 2  % 湿滑
            params.friction_v = 0.6;
            params.friction_omega = 0.7;
        case 3  % 斜坡
            params.friction_v = 0.9;
            params.friction_omega = 0.95;
        case 4  % 连续变化地形（新增）
            % 从 t=0 到 t=T，摩擦系数线性下降
            T_total = scenario.T;  % 总仿真时间
            params.friction_v = 1.0 - 0.4 * (t / T_total);    % 从1.0降至0.6
            params.friction_omega = 1.0 - 0.3 * (t / T_total); % 从1.0降至0.7
    end
    
    % 不对称摩擦（场景2专用）
    if isfield(scenario, 'asymmetric_friction') && scenario.asymmetric_friction
        params.friction_omega = params.friction_omega * 0.5;
    end
end