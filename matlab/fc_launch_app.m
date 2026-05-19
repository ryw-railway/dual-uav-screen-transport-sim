function app = fc_launch_app()
%FC_LAUNCH_APP Launch the App Designer compatible UI shell.

rootDir = fileparts(fileparts(mfilename('fullpath')));
matlabDir = fullfile(rootDir, 'matlab');
if exist('fc_load_scenario', 'file') ~= 2 || exist('fc_simulate_scenario', 'file') ~= 2
    addpath(genpath(matlabDir));
end

app = fc_app_shell();
end
