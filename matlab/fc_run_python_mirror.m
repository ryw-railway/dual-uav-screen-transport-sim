function result = fc_run_python_mirror(configPath, outputDir, options)
%FC_RUN_PYTHON_MIRROR Run the validated Python mirror solver and rehydrate result in MATLAB.

rootDir = fileparts(fileparts(mfilename('fullpath')));
if nargin < 3
    options = struct();
end
options = fc_normalize_run_options(options);
pythonExe = options.python_exe;
if isempty(pythonExe)
    pythonExe = getenv('FC_SIM_PYTHON_EXE');
end
if isempty(pythonExe)
    pythonExe = 'C:\Users\26410\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe';
end
runner = fullfile(rootDir, 'python', 'run_simulation.py');

if ~exist(pythonExe, 'file')
    error('fc_run_python_mirror:missingPython', 'Python mirror runtime not found.');
end

if nargin < 2 || isempty(outputDir)
    outputDir = fullfile(rootDir, 'outputs', 'matlab_python_bridge');
end

if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end

command = sprintf('"%s" "%s" --config "%s" --output "%s"', pythonExe, runner, configPath, outputDir);
[status, cmdout] = system(command);
if status ~= 0
    error('fc_run_python_mirror:pythonFailed', 'Python mirror solver failed: %s', cmdout);
end

T = readtable(fullfile(outputDir, 'timeseries.csv'));
metrics = jsondecode(fileread(fullfile(outputDir, 'metrics.json')));

result = struct();
result.time = T.time_s;
result.payloadPosition = [T.payload_x_m, T.payload_y_m, T.payload_z_m];
result.referencePosition = [T.reference_x_m, T.reference_y_m, T.reference_z_m];
result.swingAngleRad = T.swing_angle_rad;
result.vehicleThrustRatio = [T.thrust_ratio_v1, T.thrust_ratio_v2, T.thrust_ratio_v3, T.thrust_ratio_v4];
result.tensions = [T.tension_v1_n, T.tension_v2_n, T.tension_v3_n, T.tension_v4_n];
result.formationSpacingM = T.formation_spacing_m;
result.energyProxy = T.energy_proxy;
result.tensions = double(result.tensions);
result.formationSpacingM = double(result.formationSpacingM);
result.energyProxy = double(result.energyProxy);
result.metrics = metrics;
end
