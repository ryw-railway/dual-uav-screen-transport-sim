function options = fc_normalize_run_options(options)
%FC_NORMALIZE_RUN_OPTIONS Fill defaults for simulation run options.

if nargin < 1 || isempty(options)
    options = struct();
end

if ~isfield(options, 'solver_mode') || isempty(options.solver_mode)
    options.solver_mode = 'matlab_local';
end
options.solver_mode = lower(char(string(options.solver_mode)));

if ~isfield(options, 'export_results') || isempty(options.export_results)
    options.export_results = true;
end

if ~isfield(options, 'export_animation')
    options.export_animation = [];
end

if ~isfield(options, 'strict') || isempty(options.strict)
    options.strict = true;
end

if ~isfield(options, 'python_exe')
    options.python_exe = '';
end

validModes = {'matlab_local', 'python_mirror', 'compare'};
if ~ismember(options.solver_mode, validModes)
    error('fc_normalize_run_options:invalidSolverMode', ...
        'solver_mode must be one of: matlab_local, python_mirror, compare.');
end
end
