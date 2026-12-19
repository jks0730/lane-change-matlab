function model=lc_build_model(cfg)
model='lane_change_carsim';if bdIsLoaded(model),close_system(model,0);end
fprintf('LC_BUILD loading Simulink and CarSim library\n');
load_system('simulink');load_system('Solver_SF');
modelFile=fullfile(cfg.root,[model '.slx']);
if isfile(modelFile),load_system(modelFile);Simulink.BlockDiagram.deleteContents(model);else,new_system(model);end
ws=get_param(model,'ModelWorkspace');assignin(ws,'LC_CONFIG',cfg);
fprintf('LC_BUILD adding CarSim plant\n');
add_block('Solver_SF/CarSim S-Function',[model '/CarSim Vehicle'],...
 'SIMFILE',cfg.simfile,'Position',[440 120 610 225]);
fprintf('LC_BUILD adding controller\n');
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[model '/Pure Pursuit and PI'],...
 'FunctionName','lc_controller_sfun','Parameters','LC_CONFIG','Position',[160 120 335 225]);
fprintf('LC_BUILD connecting feedback\n');
add_line(model,'Pure Pursuit and PI/1','CarSim Vehicle/1','autorouting','on');
add_line(model,'CarSim Vehicle/1','Pure Pursuit and PI/1','autorouting','on');
names={'CarSim Raw','Actuator Commands','Controller Diagnostics'};
vars={'carsim_raw','actuator_commands','controller_diagnostics'};
sources={'CarSim Vehicle/1','Pure Pursuit and PI/1','Pure Pursuit and PI/2'};
for k=1:3
 add_block('simulink/Sinks/To Workspace',[model '/' names{k}],'VariableName',vars{k},...
 'SaveFormat','Timeseries','Position',[735 80+80*k 885 110+80*k]);
 add_line(model,sources{k},[names{k} '/1'],'autorouting','on');
end
add_block('simulink/Signal Routing/Selector',[model '/Stop Flag'],'NumberOfDimensions','1',...
 'IndexOptionArray',{'Index vector (dialog)'},'Indices','9','InputPortWidth','9','Position',[430 330 490 365]);
add_block('simulink/Sinks/Stop Simulation',[model '/Arrival or Safety Stop'],'Position',[565 330 710 365]);
add_line(model,'Pure Pursuit and PI/2','Stop Flag/1','autorouting','on');
add_line(model,'Stop Flag/1','Arrival or Safety Stop/1','autorouting','on');
fprintf('LC_BUILD setting solver\n');
set_param(model,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep',num2str(cfg.solver_dt,16),...
 'StopTime',num2str(cfg.stop_time),'ReturnWorkspaceOutputs','on','SaveTime','on',...
 'TimeSaveName','tout','EnableMultiTasking','off','InitFcn','lc_model_init(bdroot);');
note=Simulink.Annotation(model,sprintf(['A* reference from original MATLAB project\n' ...
 'Real CarSim plant | 0.5 ms solver | 20 ms control\n' ...
 'Imports: steering wheel deg / throttle 0..1 / brake MPa\n' ...
 'Feedback conversion and reference-point transform in controller']));
note.Position=[120 15];
fprintf('LC_BUILD saving model\n');
save(fullfile(cfg.root,'integration_config.mat'),'cfg');
save_system(model,fullfile(cfg.root,[model '.slx']));
end
