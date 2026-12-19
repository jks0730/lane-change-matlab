function metrics=lc_analyze(result)
cfg=result.cfg;sc=cfg.sc;P=cfg.path;out=result.simout;
raw=out.get('carsim_raw');t=raw.Time;R=raw.Data;
psi=deg2rad(R(:,4));v=R(:,1)/3.6;
x=R(:,2)-cfg.origin_to_center*cos(psi);y=R(:,3)-cfg.origin_to_center*sin(psi);
[gap,edge]=footprint(sc,x,y,psi);
idx=1:round(cfg.control_dt/cfg.solver_dt):numel(t);idx=unique([idx numel(t)]);
q=zeros(numel(idx),1);for k=1:numel(idx),[~,q(k)]=min((P(:,1)-x(idx(k))).^2+(P(:,2)-y(idx(k))).^2);end
h=P(q,5);elat=(y(idx)-P(q,2)).*cos(h)-(x(idx)-P(q,1)).*sin(h);
ev=sc.params.speed.v_set-v(idx);
delta=deg2rad((R(:,8)+R(:,9))/2);ax=R(:,5)*9.80665;ay=R(:,6)*9.80665;
T=[t(idx),x(idx),y(idx),psi(idx),v(idx),delta(idx),ax(idx),...
 repmat(sc.params.speed.v_set,numel(idx),1),elat,psi(idx)-h,ev,...
 double(gap(idx)<=0),double(edge(idx)<0),P(q,3:4),ay(idx),gap(idx),edge(idx)];
metrics.reached=x(end)>=sc.params.arrival.x_min && abs(y(end)-sc.goal.y)<=sc.params.arrival.y_tol && abs(psi(end))<=sc.params.arrival.psi_tol && edge(end)>=0;
metrics.elapsed=t(end);metrics.collision_count=sum(gap<=0);metrics.road_violation_count=sum(edge<0);
metrics.lat_rmse=sqrt(mean(elat(t(idx)>=2).^2));metrics.lat_max=max(abs(elat(t(idx)>=2)));
metrics.speed_rmse=sqrt(mean(ev(t(idx)>=5).^2));metrics.speed_steady_abs=max(abs(ev(t(idx)>=t(end)-2)));
metrics.overshoot=100*max(0,max(v)/sc.params.speed.v_set-1);
metrics.rise_s=min([inf;t(v>=.9*sc.params.speed.v_set)])-min([inf;t(v>=.1*sc.params.speed.v_set)]);
b=find(abs(v-sc.params.speed.v_set)>.02*sc.params.speed.v_set,1,'last');
metrics.settle_s=inf;if isempty(b),metrics.settle_s=0;elseif b<numel(t),metrics.settle_s=t(b+1);end
metrics.max_abs_a=max(abs(ax));metrics.max_abs_ay=max(abs(ay));metrics.max_abs_delta=max(abs(delta));
metrics.min_gap=min(gap);metrics.min_edge=min(edge);metrics.final_psi=psi(end);
metrics.tracking_pass=metrics.reached && metrics.elapsed<=60 && metrics.collision_count==0 && metrics.road_violation_count==0 && metrics.lat_rmse<=.2 && metrics.lat_max<=.5 && metrics.speed_rmse<=.3 && metrics.speed_steady_abs<=.2 && metrics.overshoot<=10 && isfinite(metrics.settle_s);
metrics.pass=metrics.tracking_pass && metrics.max_abs_a<=2 && metrics.max_abs_ay<=2 && metrics.max_abs_delta<=.55;
writetable(array2table(T,'VariableNames',{'t','x','y','psi','v','delta_measured','ax_measured','v_ref','e_lat','e_yaw','v_err','collision','road_violation','s_ref','kappa_ref','ay_measured','gap','edge'}),fullfile(cfg.folder,'trajectory.csv'));
writematrix(P,fullfile(cfg.folder,'path.csv'));
save_scenario_json(sc,fullfile(cfg.folder,'scenario.json'));
fid=fopen(fullfile(cfg.folder,'metrics.json'),'w','n','UTF-8');fprintf(fid,'%s',jsonencode(metrics,PrettyPrint=true));fclose(fid);
visualize(sc,cfg.raw_path,P,T,cfg.folder);
disp(metrics);
end
