function run_all(draw)
% 一键回归；读取归档的 P2 初始布局，避免不同平台的随机流差异。
if nargin==0, draw=true; end
tic; run_tests(); p=default_params(); root=fullfile(fileparts(mfilename('fullpath')),'results');
out=fullfile(root,'closed_loop'); if ~exist(out,'dir'), mkdir(out); end
rows=[];
for seed=-1:9
    name='fixed_scene'; if seed>=0, name=fullfile('seeds',sprintf('seed_%d',seed)); end
    sc=jsondecode(fileread(fullfile(root,name,'scenario.json'))); sc.params=p;
    folder=fullfile(out,sc.name); if ~exist(folder,'dir'), mkdir(folder); end
    log={}; bank=fullfile(root,'inputs',[sc.name '.json']); candidates=[];
    if exist(bank,'file'), candidates=jsondecode(fileread(bank)); end
    for retry=0:200
        if retry<numel(candidates)
            item=candidates(retry+1); sc.obstacles=item.obstacles; sc.n_obstacles=numel(sc.obstacles);
            sc.resample_log=item.generation;
            if retry>0, sc.resample_attempts=scenario_draws(item.generation); end
        elseif retry>0
            candidate=seed+1000*retry; sc=scenario('random',candidate,p);
            sc.seed=seed; sc.name=sprintf('seed_%d',seed);
        end
        [ok,msg]=validate_scenario(sc); assert(ok,msg);
        [P,R,reason]=plan_path(sc);
        log{end+1}=struct('retry',retry,'rng_seed',seed+1000*retry,'reason',reason,'generation',sc.resample_log,'obstacles',sc.obstacles);
        if ~isempty(P) || seed<0, break; end
    end
    writejson(fullfile(folder,'attempts.json'),log); assert(~isempty(P),'planning failed: %d',seed);
    save_scenario_json(sc,fullfile(folder,'scenario.json'));
    csvout(fullfile(folder,'path.csv'),'x,y,s,kappa,psi_ref',P);
    csvout(fullfile(folder,'raw.csv'),'x,y',R);
    [gap,edge]=footprint(sc,P(:,1),P(:,2),P(:,5));
    assert(norm(P(1,1:2)-[sc.start.x sc.start.y])<1e-6 && norm(P(end,1:2)-[sc.goal.x sc.goal.y])<1e-6 && all(diff(P(:,3))>0));
    [T,m]=simulate(sc,P,[3.5 1 .2]);
    % 复算位置增量，排除参考路径回放。
    assert(max(abs(diff(T(:,2))-p.dt*T(1:end-1,5).*cos(T(1:end-1,4))))<1e-9);
    assert(max(abs(diff(T(:,3))-p.dt*T(1:end-1,5).*sin(T(1:end-1,4))))<1e-9);
    m.seed=seed; m.retry=retry; m.plan_gap=min(gap); m.plan_edge=min(edge); m.plan_ay=max(abs(P(:,4)))*p.speed.v_set^2;
    writejson(fullfile(folder,'metrics.json'),m);
    csvout(fullfile(folder,'trajectory.csv'),'t,x,y,psi,v,delta_cmd,a_cmd,v_ref,e_lat,e_yaw,v_err,collision,road_violation,s_ref,kappa_ref,ay,gap,edge',T);
    rows(end+1,:)=cellfun(@double,struct2cell(m))';
    fprintf('seed %d retry %d pass %d lat %.4f max %.4f ay %.3f gap %.3f edge %.3f speed %.3f OS %.2f settle %.2f\n',seed,retry,m.pass,m.lat_rmse,m.lat_max,m.max_abs_ay,m.min_gap,m.min_edge,m.speed_rmse,m.overshoot,m.settle_s);
    if draw, visualize(sc,R,P,T,folder); end
end
header=strjoin(fieldnames(m)',',');
csvout(fullfile(out,'summary.csv'),header,rows);
csvout(fullfile(out,'statistics.csv'),header,[min(rows);max(rows);mean(rows)]);
fprintf('PASS %d/11, %.2f seconds\n',sum(rows(:,find(strcmp(fieldnames(m),'pass')))),toc);
end

function n=scenario_draws(txt)
% 每条抽样记录对应一次尝试。
n=1+numel(strfind(txt,'；'));
end

function writejson(path,obj)
% 按 UTF-8 写入结构体。
f=fopen(path,'w','n','UTF-8'); assert(f>=0); fprintf(f,'%s',jsonencode(obj)); fclose(f);
end

function csvout(path,header,A)
% 行为采样点，保留足够精度用于独立复算。
f=fopen(path,'w'); assert(f>=0); fprintf(f,'%s\n',header);
fprintf(f,[repmat('%.13g,',1,size(A,2)-1) '%.13g\n'],A'); fclose(f);
end
