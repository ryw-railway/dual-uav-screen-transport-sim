%RUN_DUAL_SCREEN_DEMO Run the main dual-UAV rigid display-panel demo.
%
% Execute from the project root:
%   run('matlab/run_dual_screen_demo.m')

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(rootDir, 'matlab')));

configPath = fullfile(rootDir, 'configs', 'scenarios', 'dual_screen_rigid_transport.json');
outputDir = fullfile(rootDir, 'outputs', 'dual_screen_rigid_transport');

options = struct();
options.solver_mode = 'matlab_local';
options.export_results = true;
options.export_animation = true;
options.strict = true;

result = fc_run_simulation(configPath, outputDir, options);
disp('双机刚性显示屏吊运物理仿真运行完成。关键指标如下：');
disp(result.metrics);
if isfield(result.metrics, 'terminal_settled') && ~logical(result.metrics.terminal_settled)
    warning(['当前结果尚未达到 terminal_settled。', ...
        '这说明它是保守的双索物理原型结果，不应包装成终端精确收敛演示。']);
end
fprintf('输出目录: %s\n', outputDir);
