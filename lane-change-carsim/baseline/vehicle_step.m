function [state, info] = vehicle_step(state, delta_cmd, a_cmd, params)
% VEHICLE_STEP 运动学自行车模型单步积分（显式欧拉）
% 模型（交接包 3.3）：
%   dx/dt   = v * cos(psi)
%   dy/dt   = v * sin(psi)
%   dpsi/dt = v / L * tan(delta)
%   dv/dt   = a
% 状态参考点为车辆几何中心（与路径点、纯跟踪参考点、碰撞矩形中心一致）。
% 低速、小转角假设：忽略轮胎侧滑、悬架/载荷转移、空气阻力。
%
% 输入：
%   state      : 结构体，字段 x, y, psi, v（其中 psi 单位 rad）
%   delta_cmd  : 前轮转角指令 (rad)，本函数内做饱和限幅
%   a_cmd      : 纵向加速度指令 (m/s^2)，本函数内做饱和限幅
%   params     : default_params 返回的参数结构体
% 输出：
%   state : 更新后的状态结构体
%   info  : 实际执行的控制量与饱和标志

% ---------- 1. 输入饱和 ----------
delta = min(max(delta_cmd, -params.vehicle.delta_max), params.vehicle.delta_max);
a     = min(max(a_cmd,     params.vehicle.a_min),     params.vehicle.a_max);

dt = params.dt;
L  = params.ego.wheelbase;

% 记录本步开始时状态（显式欧拉：用 k 时刻状态计算增量）
x0   = state.x;
y0   = state.y;
psi0 = state.psi;
v0   = state.v;

% ---------- 2. 显式欧拉积分 ----------
x_new   = x0 + v0 * cos(psi0) * dt;
y_new   = y0 + v0 * sin(psi0) * dt;
psi_new = psi0 + (v0 / L) * tan(delta) * dt;
v_raw   = v0 + a * dt;

% ---------- 3. 速度非负保护（本仿真不允许倒车） ----------
speed_clamped = false;
if v_raw < 0
    v_raw = 0;
    speed_clamped = true;
end

state.x   = x_new;
state.y   = y_new;
state.psi = psi_new;
state.v   = v_raw;

% ---------- 4. 输出实际执行量与饱和标志 ----------
info.delta             = delta;
info.accel             = a;
info.delta_saturated   = abs(delta_cmd) > params.vehicle.delta_max;
info.accel_saturated   = (a_cmd > params.vehicle.a_max) || (a_cmd < params.vehicle.a_min);
info.speed_clamped     = speed_clamped;
end
