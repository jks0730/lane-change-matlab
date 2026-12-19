function raw=astar_grid(sc)
% 八邻域 A*，一致的八方向距离启发式；同优先级节点批量展开。
r=.25; [X,Y]=meshgrid(0:r:sc.road.length,0:r:sc.road.width);
free=X>=sc.ego.length/2 & X<=sc.road.length-sc.ego.length/2 & Y>=sc.ego.width/2 & Y<=sc.road.width-sc.ego.width/2;
for i=1:numel(sc.obstacles)
    o=sc.obstacles(i);
    free=free & (abs(X-o.cx)>(o.length+sc.ego.length)/2+.4 | abs(Y-o.cy)>(o.width+sc.ego.width)/2+.4);
end
src=find(X==sc.start.x & Y==sc.start.y); dst=find(X==sc.goal.x & Y==sc.goal.y);
raw=[]; if ~free(src)||~free(dst), return; end
dx=abs(X-sc.goal.x); dy=abs(Y-sc.goal.y);
H=max(dx,dy)+(sqrt(2)-1)*min(dx,dy);
G=inf(size(X)); G(src)=0; F=G+H; parent=zeros(size(X));
n=size(X,1); moves=[n,0;-n,0;0,1;0,-1;n,1;n,-1;-n,1;-n,-1];
while true
    best=min(F(:)); if isinf(best), return; end
    q=find(F<=best+1e-10); if any(q==dst), break; end
    F(q)=inf; free(q)=false;
    for j=1:8
        a=moves(j,1); b=moves(j,2); v=q+a+b;
        good=free(v);
        if j>4, good=good & allowed(q+a) & allowed(q+b); end
        g=G(q)+r*hypot(a/n,b); take=good & g<G(v)-1e-12;
        z=v(take); G(z)=g(take); parent(z)=q(take); F(z)=G(z)+H(z);
    end
end
idx=dst;
while idx(1)~=src, idx=[parent(idx(1));idx]; end
raw=[X(idx),Y(idx)];
    function flag=allowed(id)
        % 已展开的自由节点也允许作为对角相邻格。
        flag=free(id)|isfinite(G(id));
    end
end
