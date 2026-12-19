function result=run_carsim(kind,seed)
% run_carsim() runs fixed scene; run_carsim('probe') verifies actuator imports.
if nargin<1,kind='fixed';end
if nargin<2,seed=0;end
root=fileparts(mfilename('fullpath'));addpath(fullfile(root,'integration'));addpath(fullfile(root,'baseline'));
cfg=lc_config();addpath(fullfile(cfg.program,'Programs','solvers'));addpath(fullfile(cfg.program,'Programs','solvers','Matlab84+'));
lc_ensure_license(cfg);
p=default_params();p.ego.wheelbase=cfg.wheelbase;
if strcmp(kind,'probe')
 sc=scenario('fixed',[],p);cfg.mode='probe';cfg.stop_time=8;
else
 if strcmp(kind,'fixed'),sc=scenario('fixed',[],p);else
  data=jsondecode(fileread(fullfile(root,'baseline','results','closed_loop',sprintf('seed_%d',seed),'scenario.json')));
  sc=data;sc.params=p;sc.ego.wheelbase=cfg.wheelbase;
 end
end
if ~strcmp(kind,'probe'), sc=align_goal(sc); end
[cfg.path,cfg.raw_path,reason]=plan_path(sc);assert(~isempty(cfg.path),'Planner failed: %s',reason);
folder=fullfile(root,'results_aligned',sc.name);if strcmp(kind,'probe'),folder=fullfile(root,'results_aligned','probe');end
cfg=lc_prepare_vehicle(cfg,sc,folder);model=lc_build_model(cfg);
old=pwd;cleanup=onCleanup(@()cd(old));cd(cfg.database);
timer=tic;simout=sim(model);runtime=toc(timer);
result=struct('cfg',cfg,'simout',simout,'runtime_seconds',runtime);
save(fullfile(folder,'simulation.mat'),'result','-v7.3');
raw=simout.get('carsim_raw');assert(all(isfinite(raw.Data),'all'),'Non-finite CarSim state');
assert(abs(raw.Data(1,2)-(sc.start.x+cfg.origin_to_center*cos(sc.start.psi)))<1e-6 && ...
 abs(raw.Data(1,3)-(sc.start.y+cfg.origin_to_center*sin(sc.start.psi)))<1e-6,'Initial reference-point mismatch');
echo=fileread(fullfile(folder,'vehicle_echo.par'));
assert(~isempty(regexp(echo,'OPT_DM\s+0\s','once')) && ~isempty(regexp(echo,'OPT_SC\s+0\s','once')),'Internal driver was not disabled');
assert(~isempty(regexp(echo,'NIMPORT\s+3\s','once')) && ~isempty(regexp(echo,'NOUT_EXPORT\s+12\s','once')),'Unexpected import/export count');
assert(~isempty(regexp(echo,'LX_AXLE\(2\)\s+2330\s','once')),'Unexpected vehicle wheelbase');
writetable(array2table([raw.Time raw.Data],'VariableNames',[{'t'},cfg.exports]),fullfile(folder,'carsim_raw.csv'));
u=simout.get('actuator_commands');writetable(array2table([u.Time u.Data],...
 'VariableNames',{'t','steering_wheel_deg','throttle','brake_MPa'}),fullfile(folder,'actuators.csv'));
fprintf('CARSIM_RUN_COMPLETE %s %.3f s simulated, %.2f s wall time\n',kind,raw.Time(end),runtime);
disp(raw.Data([1,end],:));
if ~strcmp(kind,'probe'),result.metrics=lc_analyze(result);end
save(fullfile(folder,'simulation.mat'),'result','-v7.3');
close_system(model,0);
end
