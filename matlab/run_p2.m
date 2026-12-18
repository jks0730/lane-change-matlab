function run_p2()
% RUN_P2 阶段 1（P2）驱动脚本：生成场景、导出 JSON、绘制俯视图
% 用法（在 MATLAB 命令行，当前文件夹为 lane_change_project/matlab）：
%   run_p2
% 输出：
%   results/fixed_scene/scenario.json
%   results/fixed_scene/scenario_topview.png
%   results/seeds/seed_0/scenario.json
%   results/seeds/seed_0/scenario_topview.png
%   results/seeds/seed_0..9/scenario.json（全部随机种子的场景）

here = fileparts(mfilename('fullpath'));
res_dir = fullfile(here, 'results');

fprintf('===== P2：场景与车辆模型 · 场景生成 =====\n');

params = default_params();

% ---------- 1. 固定示意场景 ----------
fixed_dir = fullfile(res_dir, 'fixed_scene');
if ~exist(fixed_dir, 'dir'), mkdir(fixed_dir); end

sc_fixed = scenario('fixed', [], params);
save_scenario_json(sc_fixed, fullfile(fixed_dir, 'scenario.json'));
plot_scenario(sc_fixed, fullfile(fixed_dir, 'scenario_topview.png'));

fprintf('\n[固定场景] %s\n', sc_fixed.name);
fprintf('  障碍数 = %d\n', sc_fixed.n_obstacles);
for k = 1:sc_fixed.n_obstacles
    o = sc_fixed.obstacles(k);
    fprintf('  障碍 %d: 中心 (%.2f, %.2f) m, 尺寸 %.1f x %.1f m, yaw=%.2f rad\n', ...
        o.id, o.cx, o.cy, o.length, o.width, o.yaw);
end
[ok, msg] = validate_scenario(sc_fixed);
fprintf('  合法性检查: %s (%s)\n', tf2str(ok), msg);
fprintf('  已输出: %s\n', fullfile(fixed_dir, 'scenario.json'));
fprintf('  已输出: %s\n', fullfile(fixed_dir, 'scenario_topview.png'));

% ---------- 2. 随机场景 seed=0..9 ----------
fprintf('\n[随机场景 seed=0..9]\n');
fprintf('  %-8s %-6s %-10s %-8s %s\n', 'seed', '障碍数', '重采样次数', '合法性', '重采样记录');
fprintf('  %s\n', repmat('-', 1, 90));

seed_dir_root = fullfile(res_dir, 'seeds');
if ~exist(seed_dir_root, 'dir'), mkdir(seed_dir_root); end

for seed = 0:9
    sc = scenario('random', seed, params);
    sdir = fullfile(seed_dir_root, sprintf('seed_%d', seed));
    if ~exist(sdir, 'dir'), mkdir(sdir); end
    save_scenario_json(sc, fullfile(sdir, 'scenario.json'));

    % 仅为 seed=0 绘制俯视图（交接包要求：固定场景 + 一个随机场景的俯视图）
    if seed == 0
        plot_scenario(sc, fullfile(sdir, 'scenario_topview.png'));
    end

    [ok, ~] = validate_scenario(sc);
    fprintf('  seed=%-3d %-8d %-12d %-8s %s\n', seed, sc.n_obstacles, ...
        sc.resample_attempts, tf2str(ok), sc.resample_log);
end

fprintf('\n随机场景 JSON 已输出到: %s\\seed_*\\scenario.json\n', seed_dir_root);
fprintf('seed=0 俯视图已输出到: %s\n', fullfile(seed_dir_root, 'seed_0', 'scenario_topview.png'));
fprintf('\nP2 场景生成结束。下一步请运行 run_tests 检查单元测试。\n');
end

% ---------- 局部函数：布尔转文字 ----------
function s = tf2str(tf)
if tf
    s = '通过';
else
    s = '未通过';
end
end
