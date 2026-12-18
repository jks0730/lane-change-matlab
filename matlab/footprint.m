function [gap,edge] = footprint(sc,x,y,h)
% 批量分离轴检测：静态障碍沿道路摆放。正间隙是欧氏净距的保守下界。
c=cos(h); s=sin(h); a=sc.ego.length/2; b=sc.ego.width/2;
u=a*abs(c)+b*abs(s); w=a*abs(s)+b*abs(c);
edge=min([x-u,sc.road.length-x-u,y-w,sc.road.width-y-w],[],2);
gap=inf(size(x));
for k=1:numel(sc.obstacles)
    o=sc.obstacles(k); assert(o.yaw==0); dx=x-o.cx; dy=y-o.cy;
    A=o.length/2; B=o.width/2;
    sep=[abs(dx)-A-u,abs(dy)-B-w,abs(dx.*c+dy.*s)-a-A*abs(c)-B*abs(s), ...
        abs(dy.*c-dx.*s)-b-A*abs(s)-B*abs(c)];
    gap=min(gap,max(sep,[],2));
end
end
