function fc = fc_sim_startup()
%FC_SIM_STARTUP Add project folders to MATLAB path and return root info.

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(rootDir, 'matlab')));

fc = struct();
fc.rootDir = rootDir;
fc.configDir = fullfile(rootDir, 'configs');
fc.outputDir = fullfile(rootDir, 'outputs');
end
