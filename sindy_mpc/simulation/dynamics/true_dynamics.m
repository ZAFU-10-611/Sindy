function x_next = true_dynamics(x, u, dt, terrain_params)
%% true_dynamics - 真实动力学模型（含地形影响）
    if nargin < 4
        terrain_params = struct('friction_v',1, 'friction_omega',1);
    end
    u = u(:); x = x(:);
    v_actual = u(1) * terrain_params.friction_v;
    omega_actual = u(2) * terrain_params.friction_omega;
    x_next = zeros(5,1);
    x_next(1) = x(1) + v_actual * cos(x(3)) * dt;
    x_next(2) = x(2) + v_actual * sin(x(3)) * dt;
    x_next(3) = x(3) + omega_actual * dt;
    x_next(4) = v_actual;
    x_next(5) = omega_actual;
end