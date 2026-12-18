function [ok, msg] = validate_obstacles(obs, params)
% VALIDATE_OBSTACLES 检查障碍物集合是否合法
% 检查项：
%   1. 障碍数不为 0；
%   2. 每个障碍的出界检查：整个矩形（4 个角点）必须在道路区域内；
%   3. 障碍不能与"起点处的自车矩形"重叠；
%   4. 障碍不能与"终点处的自车矩形"重叠；
%   5. 障碍之间不能互相重叠。
% 输入：
%   obs    : 障碍结构体数组，字段 id, cx, cy, length, width, yaw
%   params : default_params 返回的参数结构体
% 输出：
%   ok  : true 表示全部检查通过
%   msg : 未通过时的原因描述

ok = true;
msg = '';

if isempty(obs)
    ok = false;
    msg = '障碍物集合为空';
    return;
end

tol = 1e-9;
Lr = params.road.length;
Wr = params.road.width;

% 起点/终点处自车的占用矩形（自车矩形即障碍检查的对比对象）
start_rect = rect_corners(params.start.x, params.start.y, ...
    params.ego.length, params.ego.width, params.start.psi);
goal_rect = rect_corners(params.goal.x, params.goal.y, ...
    params.ego.length, params.ego.width, params.goal.psi);

n = numel(obs);
C_all = cell(n, 1);

for k = 1:n
    o = obs(k);
    C = rect_corners(o.cx, o.cy, o.length, o.width, o.yaw);
    C_all{k} = C;

    % 1) 道路边界检查（矩形必须完全在道路内）
    if any(C(:, 1) < -tol) || any(C(:, 1) > Lr + tol) || ...
       any(C(:, 2) < -tol) || any(C(:, 2) > Wr + tol)
        ok = false;
        msg = sprintf('障碍 %d 越出道路边界', o.id);
        return;
    end

    % 2) 与起点自车矩形不重叠
    if rects_overlap(C, start_rect)
        ok = false;
        msg = sprintf('障碍 %d 与起点处自车矩形重叠', o.id);
        return;
    end

    % 3) 与终点自车矩形不重叠
    if rects_overlap(C, goal_rect)
        ok = false;
        msg = sprintf('障碍 %d 与终点处自车矩形重叠', o.id);
        return;
    end
end

% 4) 障碍之间互不重叠
for i = 1:n-1
    for j = i+1:n
        if rects_overlap(C_all{i}, C_all{j})
            ok = false;
            msg = sprintf('障碍 %d 与障碍 %d 互相重叠', obs(i).id, obs(j).id);
            return;
        end
    end
end
end
