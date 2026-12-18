function [T,m]=simulate(sc,P,gains)
% 闭环积分，日志每行是施加控制前的状态；最后一行不再施加控制。
p=sc.params; st=sc.start; I=0; ref=p.speed.v_set; L=p.ego.wheelbase;
N=round(p.sim.t_max/p.dt)+1; T=zeros(N,18); reached=false;
for i=1:N
    [~,j]=min((P(:,1)-st.x).^2+(P(:,2)-st.y).^2);
    h=P(j,5); e=(st.y-P(j,2))*cos(h)-(st.x-P(j,1))*sin(h);
    ev=ref-st.v; yaw=st.psi-h;
    [dg,de]=footprint(sc,st.x,st.y,st.psi);
    reached=st.x>=p.arrival.x_min && abs(st.y-sc.goal.y)<=p.arrival.y_tol && abs(st.psi)<=p.arrival.psi_tol && de>=0;
    stop=reached || i==N || dg<=0 || de<0;
    d=0; a=0;
    if ~stop
        % 按弧长选前视点，末端用实际弦长计算转向。
        k=min(size(P,1),j+round(gains(1)/P(2,3)));
        dx=P(k,1)-st.x; dy=P(k,2)-st.y;
        delta=atan2(2*L*(dy*cos(st.psi)-dx*sin(st.psi)),max(dx^2+dy^2,1e-9));
        % 条件积分，饱和且误差推动进一步饱和时冻结积分。
        acc=gains(2)*ev+gains(3)*I;
        if ~(acc>=p.vehicle.a_max && ev>0 || acc<=p.vehicle.a_min && ev<0), I=I+p.dt*ev; end
        [next,u]=vehicle_step(st,delta,acc,p); d=u.delta; a=u.accel;
    end
    T(i,:)=[(i-1)*p.dt st.x st.y st.psi st.v d a ref e yaw ev dg<=0 de<0 P(j,3:4) st.v^2*tan(d)/L dg de];
    if stop, break; end
    st=next;
end
T=T(1:i,:); assert(all(isfinite(T(:))));
m=metrics(T,reached,p);
end

function m=metrics(T,reached,p)
% 指标固定窗口，短时失败视为不可评估。
t=T(:,1); v=T(:,5); ref=p.speed.v_set;
m.reached=reached; m.elapsed=t(end); m.steps=numel(t)-1;
m.collision_count=sum(T(:,12)); m.road_violation_count=sum(T(:,13));
m.lat_rmse=sqrt(mean(T(t>=2,9).^2)); m.lat_max=max([0;abs(T(t>=2,9))]);
m.speed_rmse=sqrt(mean(T(t>=5,11).^2)); m.speed_steady_abs=max(abs(T(t>=t(end)-2,11)));
m.overshoot=100*max(0,max(v)/ref-1);
m.rise_s=min([inf;t(v>=.9*ref)])-min([inf;t(v>=.1*ref)]);
b=find(abs(v-ref)>.02*ref,1,'last'); m.settle_s=inf; if b<numel(t), m.settle_s=t(b+1); end
m.max_abs_a=max(abs(T(:,7))); m.max_abs_delta=max(abs(T(:,6))); m.max_abs_ay=max(abs(T(:,16)));
m.min_gap=min(T(:,17)); m.min_edge=min(T(:,18)); m.final_psi=T(end,4);
m.pass=reached && ~m.collision_count && ~m.road_violation_count && m.lat_rmse<=.2 && m.lat_max<=.5 && m.speed_rmse<=.3 && m.speed_steady_abs<=.2 && m.overshoot<=10 && isfinite(m.settle_s) && m.max_abs_a<=2 && m.max_abs_delta<=.55 && m.max_abs_ay<=2;
end
