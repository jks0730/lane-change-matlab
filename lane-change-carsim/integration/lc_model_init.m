function lc_model_init(model)
folder=fileparts(get_param(model,'FileName'));
if isempty(folder),return;end
data=load(fullfile(folder,'integration_config.mat'),'cfg');
assignin(get_param(model,'ModelWorkspace'),'LC_CONFIG',data.cfg);
end
