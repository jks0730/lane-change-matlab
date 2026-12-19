function cfg=lc_config()
% Local installation settings and documented adapter parameters.
cfg.root=fileparts(fileparts(mfilename('fullpath')));
cfg.program='E:\carsim'; cfg.database='E:\carsimdata';
cfg.source=fullfile(cfg.database,'Results','Run_2856146d-b1be-47b8-ac08-6ebab3ca95c3','Run_all.par');
cfg.solver_dt=.0005; cfg.control_dt=.02; cfg.stop_time=60;
cfg.wheelbase=2.330; % B-Class example: front axle x=0, rear axle x=-2.330 m.
cfg.origin_to_center=1.165; % Explicit project footprint reference: axle midpoint.
cfg.lookahead=3.5;cfg.terminal_lookahead=1.5;cfg.speed_kp=1;cfg.speed_ki=.2;
cfg.accel_limit=1.6;cfg.accel_inner_gain=.05;cfg.brake_effort_gain=20;
cfg.mode='closed_loop';
% Invert the installed rack/road-wheel kinematics, retaining CarSim steering.
kin=fileread(fullfile(cfg.database,'Steering','KinematicsRack2','RkKin2_624bff78-c420-468d-a519-60a78afdf7ca.par'));
tokens=regexp(kin,'RACK_KIN_TABLE SPLINE\s*([\s\S]*?)ENDTABLE','tokens');
assert(numel(tokens)==2,'Expected two front steering linkage tables.');
A=sscanf(strrep(tokens{1}{1},',',' '),'%f',[2 inf])';
B=sscanf(strrep(tokens{2}{1},',',' '),'%f',[2 inf])';
cfg.steer_delta=deg2rad((A(:,2)+B(:,2))/2);
cfg.steer_sw=A(:,1)/(.1111111111); % mm rack / (mm per deg pinion).
cfg.exports={'Vx','Xo','Yo','Yaw','Ax','Ay','AVz','Steer_L1','Steer_R1','Steer_SW','Throttle','Pbk_Con'};
end
