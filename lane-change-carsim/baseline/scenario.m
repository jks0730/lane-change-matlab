function sc = scenario(kind, seed, params)
% SCENARIO 生成三车道直道场景（固定示意场景 或 随机静态障碍场景）
% 说明：
%   - 道路：直道 120 m x 10.5 m，3 条车道（宽 3.5 m），无曲率。
%   - 障碍：按车辆尺寸 4.5 m x 1.9 m 的静态矩形，沿车道方向摆放（yaw=0）。
%            "静态"含义：一次仿真开始后位置和形状不再变化；随机性只作用于初始化。
%   - 固定场景：对应课件示意图的示意布局，障碍坐标写死在 fixed_obstacles 中，
%               不代表对图片的精确测量。
%   - 随机场景：seed 决定全部随机数；同一条 seed 必须得到完全相同的障碍布局。
%               抽样不满足检查时，在同一随机流内继续抽样（确定性重采样），
%               并把重采样次数与原因记录在场景结构体中。
%
% 输入：
%   kind   : 'fixed'（默认）或 'random'
%   seed   : 仅 'random' 时使用，非负整数（如 0..9）
%   params : 可选，默认 default_params()
% 输出：
%   sc : 场景结构体，字段包括 road/start/goal/ego/obstacles/n_obstacles/seed/
%        resample_attempts/resample_log 等

if nargin < 1 || isempty(kind)
    kind = 'fixed';
end
if nargin < 3 || isempty(params)
    params = default_params();
end

% ---------- 公共字段 ----------
sc = struct();
sc.params = params;
sc.road   = params.road;
sc.ego    = params.ego;
sc.start  = params.start;
sc.goal   = params.goal;

% ---------- 按类型生成障碍 ----------
switch lower(kind)
    case {'fixed', 'fixed_scene'}
        obs = fixed_obstacles(params);
        sc.name = 'fixed_scene';
        sc.seed = -1;                       % 固定场景不使用随机数（JSON 中记 -1）
        sc.resample_attempts = 1;
        sc.resample_log = '固定示意场景，未使用随机数';
    case {'random', 'seed'}
        if nargin < 2 || isempty(seed)
            error('随机场景必须提供 seed');
        end
        [obs, attempts, log_txt] = random_obstacles(seed, params);
        sc.name = sprintf('seed_%d', seed);
        sc.seed = seed;
        sc.resample_attempts = attempts;
        sc.resample_log = log_txt;
    otherwise
        error('未知场景类型: %s（应为 fixed 或 random）', kind);
end

% ---------- 统一编号（从 1 开始） ----------
for k = 1:numel(obs)
    obs(k).id = k;
end

sc.obstacles   = obs;
sc.n_obstacles = numel(obs);

% ---------- 场景最终检查 ----------
[ok, msg] = validate_scenario(sc);
if ~ok
    error('场景不合法 (%s): %s', sc.name, msg);
end
end

% =====================================================================
% 局部函数：固定示意场景
% =====================================================================
function obs = fixed_obstacles(params)
% FIXED_OBSTACLES 固定示意场景的 4 个静态障碍
% 布局对照课件示意图（示意，非像素测量）：
%   上方车道（起点车道）1 个；中间车道 1 个；下方车道（终点车道）2 个。
% 坐标选取原则：给自车留出可换道的空间，三个车道均出现障碍。
cx = [40, 62, 80, 102];                 % 障碍中心 x (m)
lane_idx = [3, 2, 1, 1];                % 1=下方 2=中间 3=上方

obs = struct('id', {}, 'cx', {}, 'cy', {}, 'length', {}, 'width', {}, 'yaw', {});
for k = 1:numel(cx)
    obs(k) = struct('id', 0, ...
        'cx', cx(k), ...
        'cy', params.road.lane_centers(lane_idx(k)), ...
        'length', params.obstacle.length, ...
        'width',  params.obstacle.width, ...
        'yaw', 0);
end
end

% =====================================================================
% 局部函数：随机场景（确定性重采样）
% =====================================================================
function [obs, attempts, log_txt] = random_obstacles(seed, params)
% RANDOM_OBSTACLES 由 seed 确定性地生成随机静态障碍布局
% 过程：
%   1. rng(seed, 'twister') 固定随机数流；
%   2. 抽一个候选布局（draw_obstacles）；
%   3. 用 validate_obstacles 检查边界/起终点重叠/障碍互叠；
%   4. 用 no_wall 做"三车道同时被近似横墙封堵"的粗筛（帮助保证可达）；
%   5. 任一检查失败则在同一条随机流里继续抽下一次，最多 200 次；
%      不删除障碍、不放宽尺寸，只做确定性重采样，并把每次失败原因写入日志。

rng(seed, 'twister');                   % 固定随机种子，保证同 seed 可复现
max_attempts = params.obstacle.max_resample_attempts;
log_txt = '';

for attempt = 1:max_attempts
    obs = draw_obstacles(params);

    % 障碍级合法性检查
    [ok, msg] = validate_obstacles(obs, params);
    if ~ok
        log_txt = [log_txt, sprintf('第%d次抽样作废(%s)；', attempt, msg)]; %#ok<AGROW>
        continue;
    end

    % 近似"横墙"检查：三条车道在同一 x 附近都被障碍堵住则重新抽样
    if ~no_wall(obs, params)
        log_txt = [log_txt, sprintf('第%d次抽样作废(三条车道近似横墙封堵)；', attempt)]; %#ok<AGROW>
        continue;
    end

    attempts = attempt;
    log_txt = [log_txt, sprintf('第%d次抽样通过全部检查', attempt)];
    return;
end

error('随机场景 seed=%d 在 %d 次抽样内未找到合法布局', seed, max_attempts);
end

% =====================================================================
% 局部函数：一次候选障碍布局抽样
% =====================================================================
function obs = draw_obstacles(params)
% DRAW_OBSTACLES 抽一个候选障碍布局
% 规则：
%   - 障碍总数在 [count_min, count_max] 内均匀抽取（4~6）；
%   - 每条车道先保证 1 个，剩余障碍随机分配到三条车道之一；
%   - 每个障碍中心 y 取所在车道中心线，x 在 [x_min, x_max] 内均匀抽取；
%   - 同车道障碍中心间距 >= same_lane_gap（避免互相重叠或贴得太近）。

n = randi([params.obstacle.count_min, params.obstacle.count_max]);
counts = ones(1, params.road.lane_count);           % 每车道保底 1 个

% 剩余障碍随机分配车道
for k = 1:(n - params.road.lane_count)
    li = randi(params.road.lane_count);
    counts(li) = counts(li) + 1;
end

obs = struct('id', {}, 'cx', {}, 'cy', {}, 'length', {}, 'width', {}, 'yaw', {});
xmin = params.obstacle.x_min;
xmax = params.obstacle.x_max;

for li = 1:params.road.lane_count
    y = params.road.lane_centers(li);
    for j = 1:counts(li)
        placed = false;
        for tries = 1:params.obstacle.max_sample_tries
            cx = xmin + (xmax - xmin) * rand();      % 均匀抽样
            % 同车道间距检查
            ok_gap = true;
            for m = 1:numel(obs)
                if abs(obs(m).cy - y) < 0.05 && abs(obs(m).cx - cx) < params.obstacle.same_lane_gap
                    ok_gap = false;
                    break;
                end
            end
            if ok_gap
                obs(end + 1) = struct('id', 0, 'cx', cx, 'cy', y, ...
                    'length', params.obstacle.length, ...
                    'width',  params.obstacle.width, ...
                    'yaw', 0); %#ok<AGROW>
                placed = true;
                break;
            end
        end
        if ~placed
            error('障碍位置抽样失败：同车道间距约束过严');
        end
    end
end
end

% =====================================================================
% 局部函数：近似"横墙"检查
% =====================================================================
function ok = no_wall(obs, params)
% NO_WALL 粗筛：不允许存在某个 x 位置使三条车道在同一纵向窗口内都有障碍
% 判据（保守近似）：以每个障碍的 cx 为中心，窗口半宽 wall_halfwidth，
%   若三条车道在这个窗口内都能找到障碍，则认为形成了"横墙"，
%   自车难以从车道间穿过，返回 false 触发重采样。
% 说明：这只是帮助随机场景更易可行的粗筛，不是严格可达性证明；
%       严格的路径可行性在阶段 2（规划器）验证。

n = numel(obs);
ok = true;
for i = 1:n
    x0 = obs(i).cx;
    blocked = false(1, params.road.lane_count);
    for j = 1:n
        if abs(obs(j).cx - x0) < params.obstacle.wall_halfwidth
            [~, li] = min(abs(params.road.lane_centers - obs(j).cy));
            blocked(li) = true;
        end
    end
    if all(blocked)
        ok = false;
        return;
    end
end
end
