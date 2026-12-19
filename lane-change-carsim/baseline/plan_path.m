function [P,raw,reason]=plan_path(sc)
% 由栅格路线确定各障碍的绕行侧，在通道内最小化斜率和二阶差分。
raw=astar_grid(sc); P=[]; reason='no_grid_path'; if isempty(raw), return; end
reason='non_forward'; if any(diff(raw(:,1))<0), return; end
x=(sc.start.x:.25:sc.goal.x)'; n=numel(x);
lo=1.45*ones(n,1); hi=sc.road.width-lo;
for j=1:numel(sc.obstacles)
    o=sc.obstacles(j); ix=abs(x-o.cx)<=4.9;
    side=median(raw(abs(raw(:,1)-o.cx)<=4.9,2))-o.cy;
    if side>0, lo(ix)=max(lo(ix),o.cy+2.38); else, hi(ix)=min(hi(ix),o.cy-2.38); end
end
reason='corridor'; if any(lo>hi), return; end
% 起点航向固定；优先尝试水平收尾，空间不足时允许目标区内斜向到达。
E=speye(n); D=diff(E); B=diff(D);
slopes=[0 .36 .32 .38 .3];
if isfield(sc.params,'straight_tail'), slopes=0; end
for slope=slopes
    lock=[1;2;n;n-1];
    val=[sc.start.y;sc.start.y;sc.goal.y;sc.goal.y+.25*slope];
    if isfield(sc.params,'straight_tail')
        % 在进入目标区前完成换道，保留整段中心线供控制器收敛。
        tail=find(x>=sc.goal.x-sc.params.straight_tail);
        lock=[1;2;tail]; val=[sc.start.y;sc.start.y;repmat(sc.goal.y,numel(tail),1)];
    end
    for scale=[6 10 4 15]
        Q=D'*D+(scale/.25)^2*(B'*B);
        y=boxsolve(Q,lo,hi,lock,val); reason='box'; if isempty(y), continue; end
        % 按累计弧长重采样，用三次样条仅插值已正则化的稠密节点。
        arc=[0;cumsum(hypot(diff(x),diff(y)))]; s=linspace(0,arc(end),ceil(arc(end)/.05)+1)';
        xx=spline(arc,x,s); yy=spline(arc,y,s);
        h=unwrap(atan2(gradient(yy),gradient(xx))); k=gradient(h)./gradient(s);
        [gap,edge]=footprint(sc,xx,yy,h);
        reason='clearance'; if min(gap)<.12 || min(edge)<.08, continue; end
        reason='curvature'; if max(abs(k))*sc.params.speed.v_set^2>2, continue; end
        reason='heading'; if abs(h(end))>sc.params.arrival.psi_tol, continue; end
        P=[xx,yy,s,k,h]; reason='ok'; return
    end
end
end

function y=boxsolve(Q,lo,hi,lock,val)
% 活跃集法：增加违反的边界，移除乘子符号错误的约束。
n=numel(lo); y=zeros(n,1); y(lock)=val; active=zeros(n,1); active(lock)=2;
for it=1:120
    f=active==0; y(f)=Q(f,f)\(-Q(f,~f)*y(~f));
    [err,i]=max(max(lo-y,y-hi));
    if err>1e-8
        if active(i)==2, break; end
        if y(i)<lo(i), y(i)=lo(i); active(i)=1; else, y(i)=hi(i); active(i)=-1; end
    else
        z=active.*(Q*y); z(lock)=0; [v,i]=min(z);
        if v>=-1e-8, return; end
        active(i)=0;
    end
end
y=[];
end
