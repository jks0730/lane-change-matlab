function save_scenario_json(sc, out_json)
% SAVE_SCENARIO_JSON 把场景结构体导出为 JSON 文件（便于报告引用与复现）
% 输入：
%   sc       : scenario 返回的场景结构体
%   out_json : 输出 JSON 文件完整路径

% 组织要导出的字段（不导出函数句柄等不可序列化内容）
s = struct();
s.name               = sc.name;
s.seed               = sc.seed;                 % 固定场景为 -1；随机场景为 0..9
s.resample_attempts  = sc.resample_attempts;    % 随机重采样次数（固定场景为 1）
s.resample_log       = sc.resample_log;         % 重采样记录
s.units              = 'SI: m, rad, s';
s.road               = sc.road;
s.ego                = sc.ego;
s.start              = sc.start;                % 含 x, y, psi, v
s.goal               = sc.goal;                 % 含 x, y, psi
s.arrival            = sc.params.arrival;       % 到达判定阈值
s.obstacles          = sc.obstacles;            % 静态障碍：id, cx, cy, length, width, yaw
s.n_obstacles        = sc.n_obstacles;
s.note               = '障碍为静态矩形：仅初始化随机，仿真过程中位置与形状不变';

txt = jsonencode(s, 'PrettyPrint', true);

fid = fopen(out_json, 'w', 'n', 'UTF-8');
if fid < 0
    error('无法写入文件: %s', out_json);
end
fprintf(fid,'%s',txt);
fclose(fid);
end
