function p = default_params()
% DEFAULT_PARAMS 返回全工程统一的默认参数（SI 单位：m, s, rad）
% 说明：
%   1. 所有模块（场景、规划、控制、仿真）都从这里取参数，保证报告与代码一致。
%   2. 坐标约定：x 沿道路向前，y 向左；航向 psi 从 x 轴逆时针为正。
%   3. 车道下标：1 = 下方车道（终点车道），2 = 中间车道，3 = 上方车道（起点车道）。

p = struct();

% ---------- 道路 ----------
p.road.length      = 120;                        % 道路长度 (m)
p.road.width       = 10.5;                       % 道路总宽 (m)
p.road.lane_count  = 3;                          % 车道数
p.road.lane_width  = 3.5;                        % 单车道宽 (m)
p.road.lane_centers = [1.75, 5.25, 8.75];        % 三条车道中心线 y 坐标 (m)

% ---------- 自车 ----------
p.ego.length    = 4.5;                           % 车长 (m)
p.ego.width     = 1.9;                           % 车宽 (m)
p.ego.wheelbase = 2.7;                           % 轴距 L (m)

% ---------- 起点 / 终点参考 ----------
p.start = struct('x', 8, 'y', 8.75, 'psi', 0, 'v', 0);   % 上方车道起点，初速 0
p.goal  = struct('x', 112, 'y', 1.75, 'psi', 0);         % 下方车道终点参考

% ---------- 到达判定（交接包 3.2） ----------
p.arrival.x_min   = 110.5;                       % x >= 110.5 m
p.arrival.y_tol   = 0.50;                        % |y - 1.75| <= 0.50 m
p.arrival.psi_tol = 0.50;                        % |psi| <= 0.50 rad

% ---------- 车辆模型输入限幅 ----------
p.vehicle.delta_max = 0.55;                      % 前轮转角上限 (rad)
p.vehicle.a_min     = -2.0;                      % 纵向加速度下限 (m/s^2)
p.vehicle.a_max     = 2.0;                       % 纵向加速度上限 (m/s^2)

% ---------- 仿真时间设置 ----------
p.dt                = 0.02;                      % 仿真步长 (s)
p.sim.t_max         = 60;                        % 单场景最大仿真时长 (s)
p.sim.control_dt    = p.dt;                      % 控制周期 = 仿真步长（报告需写明该假设）

% ---------- 设定车速 ----------
p.speed.v_set = 4.5;                             % 设定车速 (m/s)，约 16.2 km/h

% ---------- 障碍物 ----------
p.obstacle.length       = 4.5;                   % 障碍车长 (m)，按车辆尺寸建模
p.obstacle.width        = 1.9;                   % 障碍车宽 (m)
p.obstacle.count_min    = 4;                     % 随机场景障碍数下限
p.obstacle.count_max    = 6;                     % 随机场景障碍数上限
p.obstacle.x_min        = 16;                    % 随机障碍中心 x 允许下限 (m)
p.obstacle.x_max        = 106;                   % 随机障碍中心 x 允许上限 (m)
p.obstacle.same_lane_gap = 9.0;                  % 同车道障碍中心最小间距 (m)
p.obstacle.wall_halfwidth = 9.0;                 % "横墙"近似判定半宽 (m)，见 scenario.m
p.obstacle.max_sample_tries = 200;               % 单个障碍位置抽样最大尝试次数
p.obstacle.max_resample_attempts = 200;          % 随机场景整体重采样最大次数
end
