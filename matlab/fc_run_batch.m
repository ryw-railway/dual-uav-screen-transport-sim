function summary = fc_run_batch(configPaths, outputDir, options)
%FC_RUN_BATCH Run multiple scenarios and export aggregate research summaries.

if nargin < 3
    options = struct();
end
options = fc_normalize_run_options(options);

if ischar(configPaths) || isstring(configPaths)
    configPaths = cellstr(configPaths);
end

if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end
figDir = fullfile(outputDir, 'figures');
if ~exist(figDir, 'dir')
    mkdir(figDir);
end

runRows = struct([]);
for index = 1:numel(configPaths)
    scenario = fc_load_scenario(configPaths{index});
    runDir = fullfile(outputDir, scenario.meta.name);
    result = fc_run_simulation(configPaths{index}, runDir, options);
    row = localSummaryRow(scenario, result, runDir, options);
    runRows = [runRows; row]; %#ok<AGROW>
end

summary = struct();
summary.output_dir = outputDir;
summary.solver_mode = options.solver_mode;
summary.runs = runRows;

summaryTable = struct2table(runRows);
writetable(summaryTable, fullfile(outputDir, 'batch_summary.csv'));

fid = fopen(fullfile(outputDir, 'batch_manifest.json'), 'w', 'n', 'UTF-8');
fprintf(fid, '%s', jsonencode(summary, PrettyPrint=true));
fclose(fid);

localPlotBatchComparison(summaryTable, fullfile(figDir, 'comparison_metrics.png'));
end

function row = localSummaryRow(scenario, result, runDir, options)
row = struct();
row.scenario = char(string(scenario.meta.name));
row.preset = char(string(scenario.vehicle.preset));
row.solver_mode = char(string(options.solver_mode));
row.integrator = char(string(scenario.solver.integrator));
row.anti_swing_mode = char(string(scenario.controller.anti_swing_mode));
row.output_dir = runDir;

metricNames = fieldnames(result.metrics);
for metricIndex = 1:numel(metricNames)
    metricName = metricNames{metricIndex};
    metricValue = result.metrics.(metricName);
    if isnumeric(metricValue) && isscalar(metricValue)
        row.(metricName) = metricValue;
    end
end
end

function localPlotBatchComparison(summaryTable, outputPath)
metricNames = {'rms_payload_tracking_error_m', 'max_swing_deg', ...
    'peak_vehicle_thrust_ratio', 'tension_balance_index'};
available = metricNames(ismember(metricNames, summaryTable.Properties.VariableNames));
if isempty(available)
    return;
end

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 1200, 720]);
tiledlayout(2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
for index = 1:numel(available)
    nexttile;
    values = summaryTable.(available{index});
    bar(values);
    grid on;
    ylabel(strrep(available{index}, '_', '\_'));
    xticks(1:height(summaryTable));
    xticklabels(summaryTable.scenario);
    xtickangle(25);
end
exportgraphics(fig, outputPath, 'Resolution', 180);
close(fig);
end
