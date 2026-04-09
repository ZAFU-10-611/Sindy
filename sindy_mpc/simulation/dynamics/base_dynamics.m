function x_next = base_dynamics(x, u, dt)
%% base_dynamics - 基准动力学模型（假设理想地形）
    if nargin < 3, dt = 0.05; end
    u = u(:); x = x(:);
    v = u(1); omega = u(2);
    x_next = zeros(5,1);
    x_next(1) = x(1) + v * cos(x(3)) * dt;
    x_next(2) = x(2) + v * sin(x(3)) * dt;
    x_next(3) = x(3) + omega * dt;
    x_next(4) = v;
    x_next(5) = omega;
end