function lc_ensure_license(cfg)
% Use the installed official run-time manager when neither CarSim nor CSLM is open.
managers=System.Diagnostics.Process.GetProcessesByName('cslm');
browsers=System.Diagnostics.Process.GetProcessesByName('CarSim');
% Empty .NET arrays are wrapper objects in MATLAB: test Length explicitly.
if managers.Length>0 || browsers.Length>0,return;end
start=System.Diagnostics.ProcessStartInfo();
start.FileName=fullfile(cfg.program,'Programs','cslm.exe');start.Arguments='-min';
start.WorkingDirectory=cfg.program;start.UseShellExecute=false;start.CreateNoWindow=true;
start.WindowStyle=System.Diagnostics.ProcessWindowStyle.Hidden;
System.Diagnostics.Process.Start(start);pause(3);
fprintf('Started installed CarSim runtime license manager.\n');
end
