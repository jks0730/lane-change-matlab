function plot_scenario(sc, out_png)
% PLOT_SCENARIO 绘制场景俯视图并保存为 PNG
% 图中内容：道路边界、两条车道分界虚线、起点自车、终点自车、全部静态障碍
% 输入：
%   sc      : scenario 返回的场景结构体
%   out_png : 输出 PNG 文件完整路径

p = sc.params;
fig = figure('Visible', 'off', 'Position', [100, 100, 1400, 420]); %#ok<NASGU>
hold on;
axis equal;
grid on;
box on;

% ---------- 1. 道路底色 ----------
rectangle('Position', [0, 0, p.road.length, p.road.width], ...
    'FaceColor', [0.93, 0.93, 0.93], 'EdgeColor', [0, 0, 0], 'LineWidth', 1.2);

% ---------- 2. 车道分界虚线（两条） ----------
for k = 1:p.road.lane_count-1
    y_lane = k * p.road.lane_width;
    plot([0, p.road.length], [y_lane, y_lane], '--', ...
        'Color', [0.35, 0.35, 0.35], 'LineWidth', 1.0);
end

% ---------- 3. 起点处自车（绿色） ----------
Cs = rect_corners(sc.start.x, sc.start.y, sc.ego.length, sc.ego.width, sc.start.psi);
patch(Cs(:, 1), Cs(:, 2), [0.20, 0.80, 0.60], 'EdgeColor', 'k', 'LineWidth', 1.0);
text(sc.start.x, sc.start.y + sc.ego.width/2 + 0.25, '起点', ...
    'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 10);

% ---------- 4. 终点处自车（绿色） ----------
Cg = rect_corners(sc.goal.x, sc.goal.y, sc.ego.length, sc.ego.width, sc.goal.psi);
patch(Cg(:, 1), Cg(:, 2), [0.20, 0.80, 0.60], 'EdgeColor', 'k', 'LineWidth', 1.0);
text(sc.goal.x, sc.goal.y - sc.ego.width/2 - 0.25, '终点', ...
    'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', 'FontSize', 10);

% ---------- 5. 静态障碍（蓝色，按车辆尺寸矩形） ----------
for k = 1:numel(sc.obstacles)
    o = sc.obstacles(k);
    Co = rect_corners(o.cx, o.cy, o.length, o.width, o.yaw);
    patch(Co(:, 1), Co(:, 2), [0.30, 0.55, 0.90], 'EdgeColor', [0, 0, 0.4], 'LineWidth', 1.0);
    text(o.cx, o.cy, sprintf('%d', o.id), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
        'Color', 'w', 'FontSize', 10, 'FontWeight', 'bold');
end

% ---------- 6. 坐标范围与标签 ----------
xlim([-3, p.road.length + 3]);
ylim([-1.2, p.road.width + 1.8]);
xlabel('x (m)', 'FontSize', 11);
ylabel('y (m)', 'FontSize', 11);
title(sprintf('场景 %s：%d 个静态障碍（seed=%d，重采样次数=%d）', ...
    sc.name, sc.n_obstacles, sc.seed, sc.resample_attempts), ...
    'Interpreter', 'none', 'FontSize', 12);

% ---------- 7. 导出 PNG ----------
exportgraphics(fig, out_png, 'Resolution', 150);
close(fig);
end
