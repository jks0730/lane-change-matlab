function [ok, msg] = validate_scenario(sc)
% VALIDATE_SCENARIO 场景整体合法性检查
% 在 validate_obstacles 的基础上，额外检查：
%   - 三条车道每条都至少要有 1 个障碍（按障碍中心 y 归类）；
%   - 起点车道（上方）与终点车道（下方）必须有障碍（由上一项蕴含，单独写清以便报错）。
% 输入：
%   sc : scenario 返回的场景结构体
% 输出：
%   ok, msg 同 validate_obstacles

ok = true;
msg = '';
params = sc.params;
obs = sc.obstacles;

% 先做障碍级检查（边界、起终点重叠、障碍互不重叠）
[ok, msg] = validate_obstacles(obs, params);
if ~ok
    return;
end

% 按中心 y 将障碍归到最近的车道
covered = false(1, params.road.lane_count);
for k = 1:numel(obs)
    [dy, li] = min(abs(params.road.lane_centers - obs(k).cy));
    if dy <= 0.05
        covered(li) = true;
    end
end
if ~all(covered)
    ok = false;
    msg = sprintf('存在没有障碍的车道，覆盖情况 = [%d %d %d]', covered(1), covered(2), covered(3));
    return;
end

% 起点车道与终点车道（显式检查，便于报错定位）
[~, l_start] = min(abs(params.road.lane_centers - sc.start.y));
[~, l_goal]  = min(abs(params.road.lane_centers - sc.goal.y));
if ~covered(l_start)
    ok = false;
    msg = '起点车道没有障碍';
    return;
end
if ~covered(l_goal)
    ok = false;
    msg = '终点车道没有障碍';
    return;
end
end
