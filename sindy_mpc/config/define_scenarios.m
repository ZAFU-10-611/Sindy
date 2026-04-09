function scenarios = define_scenarios()
%% define_scenarios - 定义测试场景（仅避障任务）
    scenarios = [];

    %% 场景1: 湿滑地面避障
    s1.name = '湿滑地面避障';
    s1.terrain_type = 2;
    s1.obstacles = struct('position', [3.5; 2.2], 'safe_distance', 0.5, 'influence_distance', 2.0);
    s1.goal = [8; 2];
    s1.T = 45;
    s1.asymmetric_friction = false;
    s1.dynamic_obstacle = false;
    s1.obstacle_velocity = [0;0];
    s1.tracking = false;  % 统一添加字段，便于后续扩展

    %% 场景2: 单侧陷入泥坑
    s2.name = '单侧陷入泥坑';
    s2.terrain_type = 1;
    s2.obstacles = struct('position', [5.5; 1.2], 'safe_distance', 0.4, 'influence_distance', 2.0);
    s2.goal = [9; 1.5];
    s2.T = 45;
    s2.asymmetric_friction = true;
    s2.dynamic_obstacle = false;
    s2.obstacle_velocity = [0;0];
    s2.tracking = false;

    %% 场景3: 动态障碍物
    s3.name = '动态障碍物紧急避障';
    s3.terrain_type = 0;
    s3.obstacles = struct('position', [4.5; 2.5], 'safe_distance', 0.38, 'influence_distance', 2.2);
    s3.goal = [8; 3.5];
    s3.T = 45;
    s3.asymmetric_friction = false;
    s3.dynamic_obstacle = true;
    s3.obstacle_velocity = [0.07; 0];
    s3.tracking = false;

    %% 场景4: 连续变化地形
    s4.name = '连续变化地形';
    s4.terrain_type = 4;
    s4.obstacles = struct('position', [5.0; 2.0], 'safe_distance', 0.45, 'influence_distance', 2.0);
    s4.goal = [9; 2.5];
    s4.T = 45;
    s4.asymmetric_friction = false;
    s4.dynamic_obstacle = false;
    s4.obstacle_velocity = [0;0];
    s4.tracking = false;

    scenarios = [s1, s2, s3, s4];
end