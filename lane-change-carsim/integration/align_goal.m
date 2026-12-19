function sc=align_goal(sc)
% 仅延长末段，保留归档障碍。规划、在线停止和离线判定共用场景参数。
sc.road.length=140;
sc.goal.x=132;
sc.params.road=sc.road;
sc.params.goal=sc.goal;
sc.params.arrival.x_min=sc.goal.x-1.5;
sc.params.arrival.y_tol=.20;
sc.params.arrival.psi_tol=deg2rad(3);
sc.params.straight_tail=8;
end
