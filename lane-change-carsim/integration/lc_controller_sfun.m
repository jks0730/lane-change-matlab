function lc_controller_sfun(block)
% Discrete Pure Pursuit + PI. Outputs depend only on stored state: no algebraic loop.
block.NumDialogPrms=1; cfg=block.DialogPrm(1).Data;
block.NumInputPorts=1; block.NumOutputPorts=2;
block.SetPreCompInpPortInfoToDynamic;block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions=12;block.InputPort(1).DirectFeedthrough=false;
block.OutputPort(1).Dimensions=3;block.OutputPort(2).Dimensions=9;
block.SampleTimes=[cfg.control_dt 0];block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('PostPropagationSetup',@setup_work);
block.RegBlockMethod('InitializeConditions',@initialize);
block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Update',@update);
end
function setup_work(block)
block.NumDworks=1;block.Dwork(1).Name='ControllerMemory';block.Dwork(1).Dimensions=13;
block.Dwork(1).DatatypeID=0;block.Dwork(1).Complexity='Real';block.Dwork(1).UsedAsDiscState=true;
end
function initialize(block)
block.Dwork(1).Data=zeros(13,1);
end
function outputs(block)
z=block.Dwork(1).Data;block.OutputPort(1).Data=z(1:3);block.OutputPort(2).Data=z(5:13);
end
function update(block)
cfg=block.DialogPrm(1).Data;r=block.InputPort(1).Data;z=block.Dwork(1).Data;t=block.CurrentTime;
if strcmp(cfg.mode,'probe')
    % Three observable actuator pulses for independent interface verification.
    sw=0;th=0;br=0;
    if t<3,th=.12;elseif t<5,sw=40;elseif t<7,br=.5;end
    z(1:3)=[sw;th;br];block.Dwork(1).Data=z;return;
end
psi=deg2rad(r(4));v=r(1)/3.6;
center=[r(2)-cfg.origin_to_center*cos(psi),r(3)-cfg.origin_to_center*sin(psi)];
rear=[r(2)-cfg.wheelbase*cos(psi),r(3)-cfg.wheelbase*sin(psi)];
P=cfg.path; Pr=P(:,1:2)-cfg.origin_to_center*[cos(P(:,5)),sin(P(:,5))];
[~,j]=min(sum((Pr-rear).^2,2));
% Shorten preview smoothly near the finite path endpoint, rather than following
% a target permanently clamped at the last point while heading lags the curve.
preview=min(cfg.lookahead,max(cfg.terminal_lookahead,.5*(P(end,3)-P(j,3))));
k=find(P(:,3)>=P(j,3)+preview,1);if isempty(k),k=size(P,1);end
d=Pr(k,:)-rear;
delta=atan2(2*cfg.wheelbase*(d(2)*cos(psi)-d(1)*sin(psi)),max(sum(d.^2),1e-8));
delta=max(-.55,min(.55,delta));
sw=interp1(cfg.steer_delta,cfg.steer_sw,delta,'pchip','extrap');sw=max(-500,min(500,sw));
ev=cfg.sc.params.speed.v_set-v;I=z(4);acc=cfg.speed_kp*ev+cfg.speed_ki*I;
if ~(acc>=cfg.accel_limit && ev>0 || acc<=-cfg.accel_limit && ev<0),I=I+cfg.control_dt*ev;end
acc=max(-cfg.accel_limit,min(cfg.accel_limit,acc));
% Signed effort integrates the acceleration error, preserving real engine/brake
% dynamics. Acceleration feedback is in g from CarSim, converted to m/s^2.
effort=z(2)-z(3)/cfg.brake_effort_gain;
effort=max(-.15,min(.3,effort+cfg.accel_inner_gain*cfg.control_dt*(acc-r(5)*9.80665)));
th=max(0,effort);br=max(0,-effort*cfg.brake_effort_gain);
[gap,edge]=footprint(cfg.sc,center(1),center(2),psi);
reached=center(1)>=cfg.sc.params.arrival.x_min && abs(center(2)-cfg.sc.goal.y)<=cfg.sc.params.arrival.y_tol && abs(psi)<=cfg.sc.params.arrival.psi_tol && edge>=0;
failed=gap<=0 || edge<0 || ~all(isfinite(r));
if reached || failed,th=0;br=.5;end
[~,jc]=min(sum((P(:,1:2)-center).^2,2));h=P(jc,5);
elat=(center(2)-P(jc,2))*cos(h)-(center(1)-P(jc,1))*sin(h);
z(1:4)=[sw;th;br;I];
z(5:13)=[delta;acc;elat;ev;gap;edge;double(reached);double(failed);double(reached||failed)];
block.Dwork(1).Data=z;
end
