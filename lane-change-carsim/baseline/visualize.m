function visualize(sc,R,P,T,folder)
% 规划和闭环轨迹叠加，纵横坐标比例不同以突出横向偏差。
f=figure('Visible','off','Color','w','Position',[40 40 1220 820]);
subplot(3,2,[1 2]); hold on;
for y=[3.5 7], plot([0 sc.road.length],[y y],'--','color',[.65 .68 .72]); end
for i=1:numel(sc.obstacles)
    o=sc.obstacles(i); C=rect_corners(o.cx,o.cy,o.length,o.width,o.yaw);
    patch(C(:,1),C(:,2),[.18 .28 .43]);
end
a=plot(R(:,1),R(:,2),':','color',[.5 .4 .65],'linewidth',1.8);
b=plot(P(:,1),P(:,2),'-','color',[.94 .45 .1],'linewidth',3);
c=plot(T(:,2),T(:,3),'--','color',[0 .38 .42],'linewidth',1.6);
for i=[1,size(T,1)]
    C=rect_corners(T(i,2),T(i,3),sc.ego.length,sc.ego.width,T(i,4));
    patch(C(:,1),C(:,2),'w','FaceColor','none','EdgeColor',[0 .3 .32],'linewidth',1.6);
end
axis([0 sc.road.length 0 sc.road.width]); box on; ylabel('y (m)'); xlabel('x (m)');
title([strrep(sc.name,'_',' ') '  |  Lane change   /   lateral axis enlarged']);
legend([a b c],{'A*','Reference','Closed loop'},'location','northoutside','orientation','horizontal');
t=T(:,1);
subplot(3,2,3); series(t,T(:,9),'Lateral error (m)');
subplot(3,2,4); series(t,T(:,5),'Speed (m/s)'); hold on; plot(t,T(:,8),'--r'); legend('Actual','Setpoint','location','southeast');
subplot(3,2,5); series(t,T(:,6),'Steering (rad)');
subplot(3,2,6); series(t,T(:,7),'Acceleration (m/s^2)'); hold on; plot(t,T(:,16),'color',[.89 .39 .12]); legend('Longitudinal','Lateral');
dest=fullfile(folder,'tracking.png');
if exist('OCTAVE_VERSION','builtin')
    % 使用临时英文路径兼容 Ghostscript。
    tmp=[tempname '.png']; set(f,'visible','on'); drawnow; print(f,tmp,'-dpng','-r135');
    [ok,msg]=movefile(tmp,dest,'f'); assert(ok,msg);
else
    exportgraphics(f,dest,'Resolution',160);
end
close(f);
end

function series(t,y,label)
% 统一时间轴和单位。
plot(t,y,'color',[.02 .38 .45],'linewidth',1.6); grid on; xlim([0 t(end)]); xlabel('Time (s)'); ylabel(label);
end
