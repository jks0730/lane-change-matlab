function open_carsim_model()
% Initialize interface paths and open the last built model (fixed scene after suite).
root=fileparts(mfilename('fullpath'));addpath(fullfile(root,'integration'),fullfile(root,'baseline'));
cfg=lc_config();lc_ensure_license(cfg);
addpath(fullfile(cfg.program,'Programs','solvers'),fullfile(cfg.program,'Programs','solvers','Matlab84+'));
cd(cfg.database);open_system(fullfile(root,'lane_change_carsim.slx'));
end
