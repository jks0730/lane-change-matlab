function summary=run_carsim_suite()
% No resampling or per-scene tuning: run the original eleven archived layouts.
root=fileparts(mfilename('fullpath'));rows=struct([]);first=[];
for seed=-1:9
 if seed<0,result=run_carsim('fixed');first=result.cfg;else,result=run_carsim('random',seed);end
 m=result.metrics;m.seed=seed;rows=[rows;m]; %#ok<AGROW>
 fprintf('CARSIM_SUITE seed=%d pass=%d lateral=%.4f speed=%.4f ax=%.3f ay=%.3f\n',...
 seed,m.pass,m.lat_rmse,m.speed_rmse,m.max_abs_a,m.max_abs_ay);
end
summary=struct2table(rows);writetable(summary,fullfile(root,'results_aligned','summary.csv'));
% Leave the editable model configured for the fixed course scene.
model=lc_build_model(first);close_system(model,0);
fprintf('CARSIM_SUITE_PASS %d/%d\n',sum(summary.pass),height(summary));
assert(all(summary.pass),'At least one CarSim scenario did not satisfy the original limits.');
end
