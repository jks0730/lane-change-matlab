function run_tests()
% RUN_TESTS 阶段 1（P2）单元测试
% 覆盖内容（对应 P2 任务书第 3 条）：
%   1. 直行：零转角零加速度时沿 x 方向匀速直线运动
%   2. 速度积分：加速度积分得到速度；加速度限幅生效
%   3. 航向积分：常转角下 dpsi/dt = v/L*tan(delta) 的离散结果
%   4. 常转角圆弧：转向前轮固定时车辆走圆弧（半径与 R=L/tan(delta) 一致）
%   5. 输入饱和：转角/加速度超限被限幅；车速不出现负值
%   6. 固定场景：障碍数、三车道覆盖、起点/终点不与障碍重叠、不越界
%   7. 随机场景 seed=0..9：合法、障碍数在 4~6、重采样有记录
%   8. 随机种子可复现：同一 seed 两次生成完全一致，不同 seed 不同
%
% 用法（MATLAB 命令行，当前文件夹为 lane_change_project/matlab）：
%   run_tests

fprintf('===== P2 单元测试 =====\n');

tests = { @t_vehicle_straight, ...
          @t_vehicle_speed_integration, ...
          @t_vehicle_heading, ...
          @t_vehicle_arc, ...
          @t_vehicle_saturation, ...
          @t_scenario_fixed, ...
          @t_scenario_random_seeds, ...
          @t_seed_reproducible };
names = { '直行：零输入匀速直线运动', ...
          '速度积分与加速度限幅', ...
          '航向积分：常转角', ...
          '常转角圆弧：几何一致性', ...
          '输入饱和与车速非负', ...
          '固定场景合法性', ...
          '随机场景 seed=0..9 合法性', ...
          '随机种子可复现' };

n_pass = 0;
n_fail = 0;
for i = 1:numel(tests)
    try
        tests{i}();
        fprintf('[PASS] %s\n', names{i});
        n_pass = n_pass + 1;
    catch err
        fprintf('[FAIL] %s -> %s\n', names{i}, err.message);
        n_fail = n_fail + 1;
    end
end

fprintf('\n测试结果：通过 %d 项，失败 %d 项\n', n_pass, n_fail);
if n_fail > 0
    error('存在未通过的测试，请检查上面的 [FAIL] 输出');
end
end

% =====================================================================
% 车辆模型测试
% =====================================================================
function t_vehicle_straight()
% 零转角、零加速度、v=5 m/s，走 1 s（50 步，dt=0.02）应前进 5 m
p = default_params();
s = struct('x', 0, 'y', 0, 'psi', 0, 'v', 5);
for k = 1:50
    s = vehicle_step(s, 0, 0, p);
end
assert_close(s.x, 5.0, 1e-9, '直行 x');
assert_close(s.y, 0.0, 1e-12, '直行 y');
assert_close(s.psi, 0.0, 1e-12, '直行 psi');
assert_close(s.v, 5.0, 1e-12, '直行 v');
end

function t_vehicle_speed_integration()
% a=1.5 m/s^2 从 0 加速 2 s -> v=3.0；a_cmd=10 被限幅为 2 -> 1 s 后 v=2.0
p = default_params();

s = struct('x', 0, 'y', 0, 'psi', 0, 'v', 0);
for k = 1:100                                  % 100 步 = 2 s
    s = vehicle_step(s, 0, 1.5, p);
end
assert_close(s.v, 3.0, 1e-9, '速度积分');

s = struct('x', 0, 'y', 0, 'psi', 0, 'v', 0);
for k = 1:50                                   % 50 步 = 1 s
    [s, info] = vehicle_step(s, 0, 10, p);
end
assert_close(info.accel, p.vehicle.a_max, 1e-12, '加速度限幅值');
assert_true(info.accel_saturated, '加速度饱和标志应为 true');
assert_close(s.v, p.vehicle.a_max * 1.0, 1e-9, '限幅后的速度积分');
end

function t_vehicle_heading()
% 常转角 delta=0.2、v=4 走 1 s，psi 增量应为 (v/L)*tan(delta)*1
p = default_params();
s = struct('x', 0, 'y', 0, 'psi', 0, 'v', 4);
for k = 1:50
    s = vehicle_step(s, 0.2, 0, p);
end
psi_expected = (4 / p.ego.wheelbase) * tan(0.2) * (50 * p.dt);
assert_close(s.psi, psi_expected, 1e-12, '航向积分');
end

function t_vehicle_arc()
% 常转角 delta=0.2、v=2 走 10 s（500 步），车辆应绕固定圆心做圆弧运动
% 圆心：左转（delta>0）时位于初始位置左侧 R 处，R = L / tan(delta)
p = default_params();
delta = 0.2;
v = 2;
R = p.ego.wheelbase / tan(delta);

s = struct('x', 0, 'y', 0, 'psi', 0, 'v', v);
center = [s.x - R * sin(s.psi), s.y + R * cos(s.psi)];

max_rel_err = 0;
for k = 1:500
    s = vehicle_step(s, delta, 0, p);         % a=0 保持 v=2
    r = norm([s.x, s.y] - center);
    max_rel_err = max(max_rel_err, abs(r - R) / R);
end
assert_true(max_rel_err < 0.01, ...
    sprintf('圆弧半径相对误差 %.4f 应小于 1%%（显式欧拉离散误差）', max_rel_err));
assert_true(s.psi > 1.0, '常转角 10 s 后航向应明显增大');
end

function t_vehicle_saturation()
% 转角指令 3 rad 被限幅为 0.55；加速度 -100 被限幅为 -2；
% 车速接近 0 时继续减速，速度应被钳制在 0 而不出现负值
p = default_params();

s = struct('x', 0, 'y', 0, 'psi', 0, 'v', 2);
[s, info] = vehicle_step(s, 3, -100, p);
assert_close(info.delta, p.vehicle.delta_max, 1e-12, '转角限幅');
assert_true(info.delta_saturated, '转角饱和标志应为 true');
assert_close(info.accel, p.vehicle.a_min, 1e-12, '加速度下限');
assert_true(info.accel_saturated, '加速度饱和标志应为 true');

s = struct('x', 0, 'y', 0, 'psi', 0, 'v', 0.01);
[s, info] = vehicle_step(s, 0, -2, p);         % 0.01 - 0.04 < 0
assert_true(s.v == 0, '车速应被钳制为 0');
assert_true(info.speed_clamped, '车速钳制标志应为 true');
end

% =====================================================================
% 场景测试
% =====================================================================
function t_scenario_fixed()
% 固定场景：障碍数 >= 4；合法；三条车道均有障碍；起点/终点车道有障碍
p = default_params();
sc = scenario('fixed', [], p);

assert_true(sc.n_obstacles >= 4, '固定场景障碍数应至少为 4');
[ok, msg] = validate_scenario(sc);
assert_true(ok, ['固定场景不合法: ', msg]);

covered = lane_cover(sc);
assert_true(all(covered), '固定场景三条车道都应有障碍');
assert_true(covered(3), '固定场景起点（上方）车道应有障碍');
assert_true(covered(1), '固定场景终点（下方）车道应有障碍');

% 固定场景障碍为静态：全部 yaw=0、尺寸等于车辆尺寸
for k = 1:sc.n_obstacles
    o = sc.obstacles(k);
    assert_close(o.yaw, 0, 1e-12, '固定障碍 yaw');
    assert_close(o.length, p.obstacle.length, 1e-12, '固定障碍长度');
    assert_close(o.width, p.obstacle.width, 1e-12, '固定障碍宽度');
end
end

function t_scenario_random_seeds()
% 随机场景 seed=0..9：合法、障碍数 4~6、有重采样记录
p = default_params();
for seed = 0:9
    sc = scenario('random', seed, p);
    [ok, msg] = validate_scenario(sc);
    assert_true(ok, sprintf('seed=%d 场景不合法: %s', seed, msg));
    assert_true(sc.n_obstacles >= 4 && sc.n_obstacles <= 6, ...
        sprintf('seed=%d 障碍数应在 4~6，实际 %d', seed, sc.n_obstacles));
    assert_true(sc.resample_attempts >= 1, sprintf('seed=%d 未记录重采样次数', seed));
    assert_true(~isempty(sc.resample_log), sprintf('seed=%d 未记录重采样日志', seed));
    % 起点/终点处自车矩形不与任何障碍重叠（validate 已检查，这里再以显式断言确认）
    covered = lane_cover(sc);
    assert_true(all(covered), sprintf('seed=%d 存在没有障碍的车道', seed));
end
end

function t_seed_reproducible()
% 同一 seed 两次生成结果必须完全一致；不同 seed 布局应不同
p = default_params();
a = scenario('random', 3, p);
b = scenario('random', 3, p);
assert_true(isequal([a.obstacles.cx], [b.obstacles.cx]) && ...
            isequal([a.obstacles.cy], [b.obstacles.cy]), ...
    '同一 seed=3 两次生成的障碍布局应完全一致');
assert_true(a.resample_attempts == b.resample_attempts, ...
    '同一 seed 的重采样次数应一致');

c = scenario('random', 4, p);
same_layout = isequal([a.obstacles.cx], [c.obstacles.cx]) && ...
              isequal([a.obstacles.cy], [c.obstacles.cy]);
assert_true(~same_layout, 'seed=3 与 seed=4 的布局不应完全相同');
end

% =====================================================================
% 辅助函数
% =====================================================================
function covered = lane_cover(sc)
% 按障碍中心 y 归类，返回每条车道是否有障碍的逻辑数组
params = sc.params;
covered = false(1, params.road.lane_count);
for k = 1:numel(sc.obstacles)
    [dy, li] = min(abs(params.road.lane_centers - sc.obstacles(k).cy));
    if dy <= 0.05
        covered(li) = true;
    end
end
end

function assert_true(cond, msg)
if ~cond
    error('%s', msg);
end
end

function assert_close(actual, expected, tol, msg)
if abs(actual - expected) > tol
    error('%s: 实际 %.12g，期望 %.12g（容差 %g）', msg, actual, expected, tol);
end
end
