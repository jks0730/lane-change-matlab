function test_alignment()
% 无需 CarSim：用归档布局、实际轴距和简化自行车验证末段与到达条件。
root=fileparts(mfilename('fullpath'));
addpath(fullfile(root,'baseline'),fullfile(root,'integration'));
p=default_params(); p.ego.wheelbase=2.330;
for seed=-1:9
    if seed<0
        sc=scenario('fixed',[],p);
    else
        sc=jsondecode(fileread(fullfile(root,'baseline','results','closed_loop',sprintf('seed_%d',seed),'scenario.json')));
        sc.params=p; sc.ego.wheelbase=p.ego.wheelbase;
    end
    obs=sc.obstacles; sc=align_goal(sc); assert(isequal(obs,sc.obstacles));
    [P,~,why]=plan_path(sc); assert(~isempty(P),'seed %d: %s',seed,why);
    assert(abs(P(end,1)-132)<1e-6 && max(abs(P(P(:,1)>124.5,2)-1.75))<1e-4);
    [T,m]=simulate(sc,P,[3.5 1 .2]);
    fprintf('seed %d: pass=%d x=%.3f y=%.3f heading=%.3f deg edge=%.3f m\n',seed,m.pass,T(end,2),T(end,3),rad2deg(m.final_psi),m.min_edge);
    assert(m.pass && abs(m.final_psi)<=deg2rad(3) && abs(T(end,3)-1.75)<=.2);
end
end
