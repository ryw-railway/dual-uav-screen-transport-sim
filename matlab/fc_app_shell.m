function app = fc_app_shell()
%FC_APP_SHELL Interactive MATLAB UI for cooperative transport simulation.

root = fileparts(fileparts(mfilename('fullpath')));
configsDir = fullfile(root, 'configs', 'scenarios');
outputDefault = fullfile(root, 'outputs', 'matlab_run');
addpath(genpath(fullfile(root, 'matlab')));

app = struct();
app.RootDir = root;
app.ConfigsDir = configsDir;
app.State = struct( ...
    'scenario', [], ...
    'result', [], ...
    'playTimer', [], ...
    'playIndex', 1, ...
    'isPlaying', false, ...
    'lastPlaybackTick', [], ...
    'playbackRemainderS', 0.0, ...
    'lastLightPreviewIndex', 0, ...
    'lastExportDir', outputDefault, ...
    'temporaryConfigPath', fullfile(root, 'outputs', 'matlab_temp_scenario.json'), ...
    'trajectoryLimits', [], ...
    'graphics', struct(), ...
    'isPreviewing', false, ...
    'isDraggingSlider', false ...
);

app.UIFigure = uifigure( ...
    'Name', '多机协同吊运科研仿真平台', ...
    'Position', [70, 50, 1480, 900], ...
    'Color', [0.98, 0.985, 0.995] ...
);
app.UIFigure.CloseRequestFcn = @(src, ~) onClose(src);

mainGrid = uigridlayout(app.UIFigure, [2, 1]);
mainGrid.RowHeight = {88, '1x'};
mainGrid.Padding = [10, 10, 10, 10];

header = uigridlayout(mainGrid, [2, 6]);
header.RowHeight = {34, 34};
header.ColumnWidth = {'1.8x', '1.2x', 160, 120, 130, 130};
header.Padding = [0, 0, 0, 0];

app.ScenarioDropDown = uidropdown(header, ...
    'Items', localScenarioItems(configsDir), ...
    'Value', 'dual_screen_rigid_transport.json');
app.OutputField = uieditfield(header, 'text', 'Value', outputDefault);
app.StyleDropDown = uidropdown(header, 'Items', {'cn_paper', 'en_paper'}, 'Value', 'cn_paper');
app.PreviewButton = uibutton(header, 'Text', '刷新预览');
app.RunButton = uibutton(header, 'Text', '运行仿真');
app.ExportButton = uibutton(header, 'Text', '导出结果');

app.ModeDropDown = uidropdown(header, ...
    'Items', {'matlab_local', 'python_mirror', 'compare'}, ...
    'Value', 'matlab_local');
app.TempConfigField = uieditfield(header, 'text', 'Value', app.State.temporaryConfigPath);
app.LoadTempButton = uibutton(header, 'Text', '加载临时场景');
app.SaveTempButton = uibutton(header, 'Text', '保存临时场景');
app.OpenOutputButton = uibutton(header, 'Text', '打开输出目录');
app.StatusLabel = uilabel(header, 'Text', '就绪');
app.StatusLabel.HorizontalAlignment = 'right';

tabs = uitabgroup(mainGrid);
app.SceneTab = uitab(tabs, 'Title', '场景配置');
app.VehicleTab = uitab(tabs, 'Title', '四旋翼与载荷参数');
app.ControllerTab = uitab(tabs, 'Title', '控制器参数');
app.DisturbanceTab = uitab(tabs, 'Title', '扰动/故障');
app.RunTab = uitab(tabs, 'Title', '运行与动画');
app.AnalysisTab = uitab(tabs, 'Title', '结果分析导出');

buildSceneTab();
buildVehicleTab();
buildControllerTab();
buildDisturbanceTab();
buildRunTab();
buildAnalysisTab();

app.PreviewButton.ButtonPushedFcn = @(~, ~) loadAndRender();
app.RunButton.ButtonPushedFcn = @(~, ~) runScenario();
app.ExportButton.ButtonPushedFcn = @(~, ~) exportScenario();
app.LoadTempButton.ButtonPushedFcn = @(~, ~) loadTempScenario();
app.SaveTempButton.ButtonPushedFcn = @(~, ~) saveTempScenario();
app.OpenOutputButton.ButtonPushedFcn = @(~, ~) openOutputDir();
app.ScenarioDropDown.ValueChangedFcn = @(~, ~) loadAndRender();
app.RenderResultForTest = @renderResult;

loadAndRender();

    function buildSceneTab()
        sceneGrid = uigridlayout(app.SceneTab, [2, 2]);
        sceneGrid.RowHeight = {150, '1x'};
        sceneGrid.ColumnWidth = {'1.15x', '0.85x'};

        app.SceneSummary = uitextarea(sceneGrid, 'Editable', 'off');
        app.SceneSummary.Layout.Row = 1;
        app.SceneSummary.Layout.Column = 1;
        app.SceneSummary.Value = {
            '四机协同吊运科研仿真平台';
            '1. 选择预设场景或加载临时场景';
            '2. 在各页签内调整参数';
            '3. 点击“运行仿真”';
            '4. 使用时间轴播放动画并导出图表'
        };

        app.SceneMetaArea = uitextarea(sceneGrid, 'Editable', 'off');
        app.SceneMetaArea.Layout.Row = 1;
        app.SceneMetaArea.Layout.Column = 2;

        app.SceneTable = uitable(sceneGrid, 'Data', table(), 'ColumnSortable', true);
        app.SceneTable.Layout.Row = 2;
        app.SceneTable.Layout.Column = [1 2];
    end

    function buildVehicleTab()
        vehicleGrid = uigridlayout(app.VehicleTab, [1, 2]);
        vehicleGrid.ColumnWidth = {'1x', '1x'};

        app.VehicleTable = createEditableTable(vehicleGrid);
        app.PayloadTable = createEditableTable(vehicleGrid);
    end

    function buildControllerTab()
        controlGrid = uigridlayout(app.ControllerTab, [2, 2]);
        controlGrid.RowHeight = {'1x', 180};
        controlGrid.ColumnWidth = {'1x', '1x'};

        app.ControllerTable = createEditableTable(controlGrid);
        app.ControllerTable.Layout.Row = 1;
        app.ControllerTable.Layout.Column = 1;

        app.GainsTable = createEditableTable(controlGrid);
        app.GainsTable.Layout.Row = 1;
        app.GainsTable.Layout.Column = 2;

        app.ControllerModeArea = uitextarea(controlGrid, 'Editable', 'off');
        app.ControllerModeArea.Layout.Row = 2;
        app.ControllerModeArea.Layout.Column = 1;

        app.MetricsPreview = uitextarea(controlGrid, 'Editable', 'off');
        app.MetricsPreview.Layout.Row = 2;
        app.MetricsPreview.Layout.Column = 2;
    end

    function buildDisturbanceTab()
        distGrid = uigridlayout(app.DisturbanceTab, [2, 2]);
        distGrid.RowHeight = {'1x', '1x'};
        distGrid.ColumnWidth = {'1x', '1x'};

        app.DisturbanceTable = createEditableTable(distGrid);
        app.DisturbanceTable.Layout.Row = 1;
        app.DisturbanceTable.Layout.Column = 1;

        app.SensorNoiseTable = createEditableTable(distGrid);
        app.SensorNoiseTable.Layout.Row = 1;
        app.SensorNoiseTable.Layout.Column = 2;

        app.GustTable = uitable(distGrid, ...
            'ColumnName', {'t_start_s', 't_end_s', 'vx', 'vy', 'vz'}, ...
            'ColumnEditable', true(1, 5), ...
            'Data', zeros(0, 5));
        app.GustTable.Layout.Row = 2;
        app.GustTable.Layout.Column = 1;

        app.FaultTable = uitable(distGrid, ...
            'ColumnName', {'type', 'uav_index', 't_start_s', 't_end_s', 'scale'}, ...
            'ColumnEditable', [true true true true true], ...
            'Data', cell(0, 5));
        app.FaultTable.Layout.Row = 2;
        app.FaultTable.Layout.Column = 2;
    end

    function buildRunTab()
        runGrid = uigridlayout(app.RunTab, [3, 3]);
        runGrid.RowHeight = {'1x', 34, 86};
        runGrid.ColumnWidth = {'1.35x', '1.35x', '0.9x'};

        app.TrajectoryAxes = uiaxes(runGrid);
        app.TrajectoryAxes.Layout.Row = 1;
        app.TrajectoryAxes.Layout.Column = [1 2];
        title(app.TrajectoryAxes, '3D 载荷刚体与四旋翼协同吊运');
        xlabel(app.TrajectoryAxes, 'X (m)');
        ylabel(app.TrajectoryAxes, 'Y (m)');
        zlabel(app.TrajectoryAxes, 'Z (m)');
        grid(app.TrajectoryAxes, 'on');
        view(app.TrajectoryAxes, 35, 24);

        app.TopViewAxes = uiaxes(runGrid);
        app.TopViewAxes.Layout.Row = 1;
        app.TopViewAxes.Layout.Column = 3;
        title(app.TopViewAxes, '俯视图');
        xlabel(app.TopViewAxes, 'X (m)');
        ylabel(app.TopViewAxes, 'Y (m)');
        grid(app.TopViewAxes, 'on');

        displayGrid = uigridlayout(runGrid, [1, 7]);
        displayGrid.Layout.Row = 2;
        displayGrid.Layout.Column = [1 3];
        displayGrid.ColumnWidth = {110, 130, 140, 110, 90, 90, 120};
        displayGrid.Padding = [0, 0, 0, 0];
        app.ShowReferenceCheckBox = uicheckbox(displayGrid, 'Text', '期望轨迹', 'Value', true);
        app.ShowPayloadTrailCheckBox = uicheckbox(displayGrid, 'Text', '载荷质心历史轨迹', 'Value', true);
        app.ShowUavTrailCheckBox = uicheckbox(displayGrid, 'Text', '无人机历史轨迹', 'Value', true);
        app.ShowRecentTrailCheckBox = uicheckbox(displayGrid, 'Text', '2s延时轨迹', 'Value', true);
        app.ShowCablesCheckBox = uicheckbox(displayGrid, 'Text', '吊索', 'Value', true);
        app.ShowObstaclesCheckBox = uicheckbox(displayGrid, 'Text', '障碍物', 'Value', true);
        app.RecentTrailDurationField = uieditfield(displayGrid, 'numeric', 'Value', 2.0, 'Limits', [0 Inf], ...
            'Tooltip', '载荷质心最近 N 秒轨迹尾迹时长，数值越大尾迹越长，用于观察载荷运动方向和趋势');

        playerGrid = uigridlayout(runGrid, [2, 6]);
        playerGrid.Layout.Row = 3;
        playerGrid.Layout.Column = [1 3];
        playerGrid.ColumnWidth = {90, 90, 90, '1x', 80, 200};
        playerGrid.RowHeight = {34, 34};

        app.PlayButton = uibutton(playerGrid, 'Text', '播放');
        app.PauseButton = uibutton(playerGrid, 'Text', '暂停');
        app.ResetButton = uibutton(playerGrid, 'Text', '复位');
        app.FrameSlider = uislider(playerGrid, 'Limits', [1 2], 'Value', 1);
        app.FrameSlider.Layout.Row = 1;
        app.FrameSlider.Layout.Column = [4 6];
        app.FrameLabel = uilabel(playerGrid, 'Text', '帧 0 / 0');
        app.FrameLabel.Layout.Row = 2;
        app.FrameLabel.Layout.Column = 1;
        app.TimeLabel = uilabel(playerGrid, 'Text', 't = 0.00 s');
        app.TimeLabel.Layout.Row = 2;
        app.TimeLabel.Layout.Column = 2;
        app.SpacingLabel = uilabel(playerGrid, 'Text', '编队间距 = -');
        app.SpacingLabel.Layout.Row = 2;
        app.SpacingLabel.Layout.Column = 3;
        app.SpeedDropDown = uidropdown(playerGrid, ...
            'Items', {'0.5x', '1x', '2x', '4x'}, ...
            'Value', '1x');
        app.SpeedDropDown.Layout.Row = 2;
        app.SpeedDropDown.Layout.Column = 5;
        app.PlayerHint = uilabel(playerGrid, 'Text', '拖动时间轴查看动画；显示开关不会重置当前帧。');
        app.PlayerHint.Layout.Row = 2;
        app.PlayerHint.Layout.Column = 6;

        app.PlayButton.ButtonPushedFcn = @(~, ~) playAnimation();
        app.PauseButton.ButtonPushedFcn = @(~, ~) pauseAnimation();
        app.ResetButton.ButtonPushedFcn = @(~, ~) resetAnimation();
        app.FrameSlider.ValueChangingFcn = @(~, event) localSliderChanging(app, round(event.Value));
        app.FrameSlider.ValueChangedFcn = @(~, event) localSliderChanged(app, round(event.Value));
        app.ShowReferenceCheckBox.ValueChangedFcn = @(~, ~) previewFrame(app.State.playIndex, false);
        app.ShowPayloadTrailCheckBox.ValueChangedFcn = @(~, ~) previewFrame(app.State.playIndex, false);
        app.ShowUavTrailCheckBox.ValueChangedFcn = @(~, ~) previewFrame(app.State.playIndex, false);
        app.ShowRecentTrailCheckBox.ValueChangedFcn = @(~, ~) previewFrame(app.State.playIndex, false);
        app.ShowCablesCheckBox.ValueChangedFcn = @(~, ~) previewFrame(app.State.playIndex, false);
        app.ShowObstaclesCheckBox.ValueChangedFcn = @(~, ~) previewFrame(app.State.playIndex, false);
        app.RecentTrailDurationField.ValueChangedFcn = @(~, ~) previewFrame(app.State.playIndex, false);
    end

    function buildAnalysisTab()
        analysisGrid = uigridlayout(app.AnalysisTab, [3, 2]);
        analysisGrid.RowHeight = {'1x', '1x', 170};
        analysisGrid.ColumnWidth = {'1x', '1x'};

        app.MetricsTable = uitable(analysisGrid, 'Data', table(), 'ColumnSortable', true);
        app.MetricsTable.Layout.Row = 1;
        app.MetricsTable.Layout.Column = 1;

        app.AnalysisAxes = uiaxes(analysisGrid);
        app.AnalysisAxes.Layout.Row = 1;
        app.AnalysisAxes.Layout.Column = 2;
        title(app.AnalysisAxes, '张力分布概览');
        xlabel(app.AnalysisAxes, '无人机');
        ylabel(app.AnalysisAxes, 'Time index');

        app.SwingAxes = uiaxes(analysisGrid);
        app.SwingAxes.Layout.Row = 2;
        app.SwingAxes.Layout.Column = 1;
        title(app.SwingAxes, '摆角时序');
        xlabel(app.SwingAxes, 'Time (s)');
        ylabel(app.SwingAxes, 'deg');
        grid(app.SwingAxes, 'on');

        app.ThrustAxes = uiaxes(analysisGrid);
        app.ThrustAxes.Layout.Row = 2;
        app.ThrustAxes.Layout.Column = 2;
        title(app.ThrustAxes, '推力占比');
        xlabel(app.ThrustAxes, 'Time (s)');
        ylabel(app.ThrustAxes, 'ratio');
        grid(app.ThrustAxes, 'on');

        app.ExportLog = uitextarea(analysisGrid, 'Editable', 'off');
        app.ExportLog.Layout.Row = 3;
        app.ExportLog.Layout.Column = [1 2];
    end

    function tableHandle = createEditableTable(parent)
        tableHandle = uitable(parent, ...
            'ColumnName', {'Field', 'Value'}, ...
            'ColumnEditable', [false true], ...
            'Data', cell(0, 2), ...
            'CellEditCallback', @(src, event) onKeyValueEdited(src, event));
    end

    function loadAndRender()
        stopTimerIfNeeded();
        configPath = fullfile(configsDir, app.ScenarioDropDown.Value);
        scenario = fc_load_scenario(configPath);
        app.State.scenario = scenario;
        app.State.result = [];
        app.State.playIndex = 1;
        app.State.trajectoryLimits = [];
        app.State.graphics = struct();
        updateScenarioViews();
        app.ExportLog.Value = {'尚未运行仿真。'};
        catalog = fc_scenario_catalog(configsDir);
        match = strcmp({catalog.file_name}, app.ScenarioDropDown.Value);
        if any(match)
            app.StatusLabel.Text = sprintf('场景: %s', catalog(find(match, 1)).display_name);
        else
            app.StatusLabel.Text = sprintf('场景: %s', app.ScenarioDropDown.Value);
        end
    end

    function loadTempScenario()
        path = app.TempConfigField.Value;
        if ~isfile(path)
            app.StatusLabel.Text = sprintf('临时场景不存在: %s', path);
            return;
        end
        stopTimerIfNeeded();
        scenario = fc_load_scenario(path);
        app.State.scenario = scenario;
        app.State.result = [];
        app.State.trajectoryLimits = [];
        app.State.graphics = struct();
        updateScenarioViews();
        app.ExportLog.Value = {
            '已加载临时场景。'
            sprintf('来源: %s', path)
            '说明: 临时场景不会出现在预设下拉列表中。'
        };
        app.StatusLabel.Text = sprintf('临时场景: %s', localRelativePath(path, root));
    end

    function saveTempScenario()
        if isempty(app.State.scenario)
            return;
        end
        applyEditorsToScenario();
        path = app.TempConfigField.Value;
        folder = fileparts(path);
        if ~isempty(folder) && ~exist(folder, 'dir')
            mkdir(folder);
        end
        payload = localScenarioToSerializable(app.State.scenario);
        payload.meta.source = 'app_temp';
        payload.meta.base_scenario = app.ScenarioDropDown.Value;
        fid = fopen(path, 'w', 'n', 'UTF-8');
        fprintf(fid, '%s', jsonencode(payload, PrettyPrint=true));
        fclose(fid);
        app.StatusLabel.Text = sprintf('临时场景已保存: %s', localRelativePath(path, root));
    end

    function runScenario()
        if isempty(app.State.scenario)
            return;
        end
        app.RunButton.Enable = 'off';
        buttonCleanup = onCleanup(@() localSetButtonEnabled(app.RunButton, 'on'));
        app.StatusLabel.Text = '正在准备场景...';
        drawnow limitrate;
        stopTimerIfNeeded();
        applyEditorsToScenario();
        scenario = app.State.scenario;
        scenario.outputs.figure_style = app.StyleDropDown.Value;

        app.State.scenario = scenario;
        saveTempScenario();

        options = struct( ...
            'solver_mode', app.ModeDropDown.Value, ...
            'export_results', false, ...
            'export_animation', false, ...
            'strict', true ...
        );
        app.StatusLabel.Text = sprintf('正在运行求解器: %s', app.ModeDropDown.Value);
        drawnow limitrate;
        try
            result = fc_run_simulation(app.TempConfigField.Value, app.OutputField.Value, options);
        catch err
            app.ExportLog.Value = localErrorSummary(sprintf('%s 运行失败', app.ModeDropDown.Value), err);
            app.StatusLabel.Text = sprintf('%s 运行失败', app.ModeDropDown.Value);
            app.RunButton.Enable = 'on';
            return;
        end

        app.StatusLabel.Text = '正在渲染结果...';
        drawnow limitrate;
        app.State.result = result;
        app.State.playIndex = 1;
        app.State.trajectoryLimits = localComputeTrajectoryLimits(result, scenario);
        renderResult();
        previewFrame(1, false);
        playAnimation();
        app.StatusLabel.Text = sprintf('运行完成: %s', localRelativePath(app.TempConfigField.Value, root));
        app.ExportLog.Value = localRunLogLines(result, scenario, app.OutputField.Value, app.ModeDropDown.Value);
        app.RunButton.Enable = 'on';
    end

    function exportScenario()
        if isempty(app.State.result) || isempty(app.State.scenario)
            app.ExportLog.Value = {'请先运行仿真，再导出结果。'};
            return;
        end
        stopTimerIfNeeded();
        app.State.isPlaying = false;
        app.State.playbackRemainderS = 0.0;
        outputDir = app.OutputField.Value;
        fc_export_results(app.State.result, app.State.scenario, outputDir);
        app.State.lastExportDir = outputDir;
        app.ExportLog.Value = {
            '导出完成。';
            ['输出目录: ' outputDir];
            '已生成 timeseries.csv / timeseries.mat / metrics.json / run_manifest.json / figures/summary.png / figures/summary_cn.png / figures/summary_en.png'
        };
        app.StatusLabel.Text = sprintf('导出完成: %s', outputDir);
    end

    function openOutputDir()
        folder = app.OutputField.Value;
        if ~exist(folder, 'dir')
            mkdir(folder);
        end
        winopen(folder);
    end

    function applyEditorsToScenario()
        scenario = app.State.scenario;
        scenario.vehicle = applyKeyValueTable(scenario.vehicle, app.VehicleTable.Data);
        scenario.payload = applyKeyValueTable(scenario.payload, app.PayloadTable.Data);
        scenario.controller.gains = applyKeyValueTable(scenario.controller.gains, app.GainsTable.Data);
        controllerCore = rmfield(scenario.controller, 'gains');
        controllerCore = applyKeyValueTable(controllerCore, app.ControllerTable.Data);
        controllerCore.gains = scenario.controller.gains;
        scenario.controller = controllerCore;
        scenario.disturbance = applyKeyValueTable(scenario.disturbance, app.DisturbanceTable.Data);
        scenario.disturbance.sensor_noise_std = applyKeyValueTable(scenario.disturbance.sensor_noise_std, app.SensorNoiseTable.Data);
        scenario.disturbance.gust_schedule = readGustTable();
        scenario.faults.events = readFaultTable();
        scenario.faults.enabled = ~isempty(scenario.faults.events);
        app.State.scenario = scenario;
    end

    function updateScenarioViews()
        scenario = app.State.scenario;
        app.SceneTable.Data = struct2table(localFlattenScenario(scenario));
        app.SceneMetaArea.Value = localStructLines(scenario.meta, '元数据');
        app.VehicleTable.Data = localStructTable(scenario.vehicle);
        app.PayloadTable.Data = localStructTable(scenario.payload);
        controllerCore = rmfield(scenario.controller, 'gains');
        app.ControllerTable.Data = localStructTable(controllerCore);
        app.GainsTable.Data = localStructTable(scenario.controller.gains);
        app.ControllerModeArea.Value = {
            sprintf('payload_tracking: %s', localValueToString(scenario.controller.payload_tracking))
            sprintf('tension_allocator: %s', localValueToString(scenario.controller.tension_allocator))
            sprintf('uav_tracking: %s', localValueToString(scenario.controller.vehicle_tracking))
            sprintf('self_stabilize_enabled: %s', localValueToString(fc_controller_self_stabilize_enabled(scenario)))
            sprintf('anti_swing_mode: %s', localValueToString(localStructField(scenario.controller, 'anti_swing_mode', 'none')))
        };
        distCore = scenario.disturbance;
        if isfield(distCore, 'sensor_noise_std')
            distCore = rmfield(distCore, 'sensor_noise_std');
        end
        if isfield(distCore, 'gust_schedule')
            distCore = rmfield(distCore, 'gust_schedule');
        end
        app.DisturbanceTable.Data = localStructTable(distCore);
        app.SensorNoiseTable.Data = localStructTable(scenario.disturbance.sensor_noise_std);
        app.GustTable.Data = fc_app_gust_matrix(scenario.disturbance.gust_schedule);
        app.FaultTable.Data = localFaultCell(scenario.faults.events);
        if isfield(app, 'RecentTrailDurationField') && isvalid(app.RecentTrailDurationField)
            app.RecentTrailDurationField.Value = localScenarioRecentTrailDuration(scenario);
        end
        app.MetricsPreview.Value = {'尚未运行仿真。'};
        app.MetricsTable.Data = table();
        localDeleteGraphics(app.State.graphics);
        if localAxesReady(app.AnalysisAxes), cla(app.AnalysisAxes); end
        if localAxesReady(app.TrajectoryAxes), cla(app.TrajectoryAxes); end
        if localAxesReady(app.TopViewAxes), cla(app.TopViewAxes); end
        if localAxesReady(app.SwingAxes), cla(app.SwingAxes); end
        if localAxesReady(app.ThrustAxes), cla(app.ThrustAxes); end
        app.State.graphics = struct();
        app.FrameSlider.Limits = [1 2];
        app.FrameSlider.Value = 1;
        app.FrameLabel.Text = '帧 0 / 0';
        app.TimeLabel.Text = 't = 0.00 s';
        app.SpacingLabel.Text = '编队间距 = -';
    end

    function renderResult(varargin)
        if nargin >= 1
            app.State.result = varargin{1};
        end
        if nargin >= 2
            app.State.scenario = varargin{2};
        end
        if ~localAppReady(app) || ~localAxesReady(app.TrajectoryAxes) || ~localAxesReady(app.TopViewAxes) || ...
                ~localAxesReady(app.SwingAxes) || ~localAxesReady(app.ThrustAxes)
            stopTimerIfNeeded();
            return;
        end
        result = app.State.result;
        if ~isstruct(result) || isempty(result)
            return;
        end

        localDeleteGraphics(app.State.graphics);
        app.State.graphics = struct();
        cla(app.TrajectoryAxes);
        hold(app.TrajectoryAxes, 'on');
        desiredPosition = localDesiredPosition(result);
        app.State.graphics.referenceLine = plot3(app.TrajectoryAxes, desiredPosition(:, 1), desiredPosition(:, 2), desiredPosition(:, 3), '--', ...
            'Color', [0.35, 0.45, 0.85], 'LineWidth', 1.2, 'DisplayName', '期望轨迹');
        app.State.graphics.payloadTrail = plot3(app.TrajectoryAxes, nan, nan, nan, ...
            'Color', [0.1, 0.55, 0.2], 'LineWidth', 2.0);
        app.State.graphics.payloadRecentTrail = plot3(app.TrajectoryAxes, nan, nan, nan, ...
            'Color', [0.1, 0.75, 0.95], 'LineWidth', 2.4, 'DisplayName', '载荷质心延时轨迹');
        app.State.graphics.payloadPoint = scatter3(app.TrajectoryAxes, nan, nan, nan, 90, ...
            'filled', 'MarkerFaceColor', [0.85, 0.2, 0.15], 'DisplayName', '载荷质心');
        app.State.graphics.payloadBoxHandles = gobjects(0);
        app.State.graphics.payloadBoxPatch = gobjects(0);
        app.State.graphics.payloadBoxMarkers = gobjects(0);
        app.State.graphics.payloadBoxCenter = gobjects(0);
        scenario = app.State.scenario;
        if localPayloadIsBox(scenario)
            faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
            app.State.graphics.payloadBoxPatch = patch(app.TrajectoryAxes, ...
                'Vertices', nan(8, 3), 'Faces', faces, ...
                'FaceColor', [0.86 0.48 0.18], 'FaceAlpha', 0.28, ...
                'EdgeColor', [0.35 0.18 0.08], 'LineWidth', 1.0, 'Visible', 'off');
            app.State.graphics.payloadBoxMarkers = scatter3(app.TrajectoryAxes, nan(1,4), nan(1,4), nan(1,4), 36, 'filled', ...
                'MarkerFaceColor', [0.95 0.78 0.22], 'MarkerEdgeColor', [0.2 0.12 0.02], ...
                'SizeData', 36 * ones(1,4), 'Visible', 'off');
            app.State.graphics.payloadBoxCenter = scatter3(app.TrajectoryAxes, nan, nan, nan, 46, 'filled', ...
                'Marker', 'o', 'MarkerFaceColor', [0.05 0.12 0.22], 'MarkerEdgeColor', [1 1 1], ...
                'LineWidth', 0.8, 'Visible', 'off');
        end
        uavCount = size(localUavPositions(result, app.State.scenario), 2);
        app.State.graphics.uavTrails = gobjects(uavCount, 1);
        app.State.graphics.uavRecentTrails = gobjects(uavCount, 1);
        app.State.graphics.uavPoints3d = gobjects(uavCount, 1);
        app.State.graphics.cableLines = gobjects(uavCount, 1);
        for uavIndex = 1:uavCount
            app.State.graphics.uavTrails(uavIndex) = plot3(app.TrajectoryAxes, nan, nan, nan, '-', ...
                'Color', localUavTrailColor(uavIndex), 'LineWidth', 1.1, 'DisplayName', sprintf('无人机%d历史轨迹', uavIndex));
            app.State.graphics.uavRecentTrails(uavIndex) = plot3(app.TrajectoryAxes, nan, nan, nan, '-', ...
                'Color', localUavTrailColor(uavIndex), 'LineWidth', 2.0, 'HandleVisibility', 'off');
            app.State.graphics.uavPoints3d(uavIndex) = scatter3(app.TrajectoryAxes, nan, nan, nan, 36, ...
                'filled', 'MarkerFaceColor', localUavTrailColor(uavIndex), 'HandleVisibility', 'off');
            app.State.graphics.cableLines(uavIndex) = plot3(app.TrajectoryAxes, nan(1, 2), nan(1, 2), nan(1, 2), '-', ...
                'Color', [0.45, 0.45, 0.45], 'LineWidth', 1.2, 'HandleVisibility', 'off');
        end
        app.State.graphics.uavModelHandles = cell(uavCount, 1);
        app.State.graphics.obstacleHandles = gobjects(0);
        app.State.graphics.cableCurveHandles = gobjects(0);
        if isfield(result, 'sceneObstacles') && ~isempty(result.sceneObstacles)
            app.State.graphics.obstacleHandles = fc_render_scene_obstacles(app.TrajectoryAxes, result.sceneObstacles);
        end
        legend(app.TrajectoryAxes, 'Location', 'best', 'AutoUpdate', 'off');
        grid(app.TrajectoryAxes, 'on');
        title(app.TrajectoryAxes, '3D 载荷刚体与四旋翼协同吊运');
        xlabel(app.TrajectoryAxes, 'X (m)');
        ylabel(app.TrajectoryAxes, 'Y (m)');
        zlabel(app.TrajectoryAxes, 'Z (m)');
        localApplyTrajectoryLimits(app);
        view(app.TrajectoryAxes, 35, 24);

        cla(app.TopViewAxes);
        hold(app.TopViewAxes, 'on');
        app.State.graphics.topReferenceLine = plot(app.TopViewAxes, desiredPosition(:, 1), desiredPosition(:, 2), '--', ...
            'Color', [0.35, 0.45, 0.85], 'LineWidth', 1.1, 'DisplayName', '期望轨迹');
        app.State.graphics.topPayloadTrail = plot(app.TopViewAxes, nan, nan, '-', 'Color', [0.1, 0.55, 0.2], 'LineWidth', 1.8, 'DisplayName', '载荷质心历史轨迹');
        app.State.graphics.topPayloadRecentTrail = plot(app.TopViewAxes, nan, nan, '-', 'Color', [0.1, 0.75, 0.95], 'LineWidth', 2.0, 'DisplayName', '载荷质心延时轨迹');
        app.State.graphics.topPayloadPoint = scatter(app.TopViewAxes, nan, nan, 50, 'filled', 'MarkerFaceColor', [0.85, 0.2, 0.15], 'DisplayName', '载荷质心');
        app.State.graphics.topPayloadBoxLine = plot(app.TopViewAxes, nan, nan, '-', ...
            'Color', [0.86 0.48 0.18], 'LineWidth', 1.4, 'DisplayName', '箱体投影');
        app.State.graphics.topUavTrails = gobjects(uavCount, 1);
        app.State.graphics.topUavRecentTrails = gobjects(uavCount, 1);
        app.State.graphics.topUavPoints = gobjects(uavCount, 1);
        app.State.graphics.topCableLines = gobjects(uavCount, 1);
        for uavIndex = 1:uavCount
            app.State.graphics.topUavTrails(uavIndex) = plot(app.TopViewAxes, nan, nan, '-', ...
                'Color', localUavTrailColor(uavIndex), 'LineWidth', 1.0, 'DisplayName', sprintf('无人机%d历史轨迹', uavIndex));
            app.State.graphics.topUavRecentTrails(uavIndex) = plot(app.TopViewAxes, nan, nan, '-', ...
                'Color', localUavTrailColor(uavIndex), 'LineWidth', 1.8, 'HandleVisibility', 'off');
            app.State.graphics.topUavPoints(uavIndex) = scatter(app.TopViewAxes, nan, nan, 32, 'filled', ...
                'MarkerFaceColor', localUavTrailColor(uavIndex), 'HandleVisibility', 'off');
            app.State.graphics.topCableLines(uavIndex) = plot(app.TopViewAxes, nan(1, 2), nan(1, 2), '-', ...
                'Color', [0.45, 0.45, 0.45], 'LineWidth', 0.9, 'HandleVisibility', 'off');
        end
        app.State.graphics.topObstacleHandles = localRenderTopObstacles(app.TopViewAxes, result);
        title(app.TopViewAxes, '俯视图');
        xlabel(app.TopViewAxes, 'X (m)');
        ylabel(app.TopViewAxes, 'Y (m)');
        grid(app.TopViewAxes, 'on');
        axis(app.TopViewAxes, 'equal');
        localApplyTopViewLimits(app);
        legend(app.TopViewAxes, 'Location', 'best', 'AutoUpdate', 'off');

        cla(app.SwingAxes);
        plot(app.SwingAxes, result.time, result.swingAngleRad * 180 / pi, 'LineWidth', 1.6, 'Color', [0.85, 0.35, 0.18]);
        grid(app.SwingAxes, 'on');

        cla(app.ThrustAxes);
        plot(app.ThrustAxes, result.time, result.vehicleThrustRatio, 'LineWidth', 1.1);
        grid(app.ThrustAxes, 'on');
        legend(app.ThrustAxes, localSeriesLabels('UAV', size(result.vehicleThrustRatio, 2)), ...
            'Location', 'best', 'AutoUpdate', 'off');

        metricNames = fieldnames(result.metrics);
        metricValues = struct2cell(result.metrics);
        app.MetricsTable.Data = table(metricNames, metricValues, 'VariableNames', {'指标', '数值'});
        app.MetricsPreview.Value = localStructLines(result.metrics, '指标');

        cla(app.AnalysisAxes);
        if ~isempty(result.tensions)
            values = double(result.tensions(1, :));
            app.State.graphics.tensionBar = bar(app.AnalysisAxes, values, 'FaceColor', [0.2, 0.55, 0.8]);
            ymax = max([double(result.tensions(:)); 1]);
            ylim(app.AnalysisAxes, [0, ymax * 1.1]);
            title(app.AnalysisAxes, '当前张力分布 | 帧 1');
            xlabel(app.AnalysisAxes, '无人机');
            ylabel(app.AnalysisAxes, '张力 (N)');
            grid(app.AnalysisAxes, 'on');
        end

        frameCount = numel(result.time);
        app.FrameSlider.Limits = [1 max(frameCount, 2)];
        app.FrameSlider.Value = 1;
        app.FrameLabel.Text = sprintf('帧 1 / %d', frameCount);
        app.TimeLabel.Text = sprintf('t = %.2f s', result.time(1));
    end

    function previewFrame(index, lightweight)
        if nargin < 2
            lightweight = false;
        end
        if isempty(app.State.result) || ~localAppReady(app) || app.State.isPreviewing
            return;
        end
        app.State.isPreviewing = true;
        previewCleanup = onCleanup(@() localSetPreviewingFalse());
        result = app.State.result;
        scenario = app.State.scenario;
        index = max(1, min(index, numel(result.time)));
        if lightweight
            stride = fc_app_preview_stride(numel(result.time));
            index = max(1, min(numel(result.time), 1 + stride * round((index - 1) / stride)));
            if app.State.lastLightPreviewIndex == index
                return;
            end
            app.State.lastLightPreviewIndex = index;
        else
            app.State.lastLightPreviewIndex = 0;
        end
        app.State.playIndex = index;
        if isvalid(app.FrameSlider)
            app.FrameSlider.Value = index;
        end

        renderTrajectoryFrame(result, scenario, index, lightweight);
        if ~lightweight
            renderTensionFrame(result, index);
        end

        if ~localAppReady(app)
            return;
        end
        app.FrameLabel.Text = sprintf('帧 %d / %d', index, numel(result.time));
        app.TimeLabel.Text = sprintf('t = %.2f s', result.time(index));
        if isfield(result, 'formationSpacingM') && ~isempty(result.formationSpacingM)
            app.SpacingLabel.Text = sprintf('编队间距 = %.3f m', result.formationSpacingM(index));
        end
    end

    function renderTrajectoryFrame(result, scenario, index, lightweight)
        if nargin < 4
            lightweight = false;
        end
        if ~localAxesReady(app.TrajectoryAxes)
            stopTimerIfNeeded();
            return;
        end
        if ~isfield(app.State, 'graphics') || ~isfield(app.State.graphics, 'payloadTrail') || ...
                ~localGraphicsReady(app.State.graphics.payloadTrail)
            renderResult();
        end
        if ~localAxesReady(app.TrajectoryAxes)
            return;
        end

        payloadPoint = result.payloadPosition(index, :);
        payloadEulerAll = localPayloadEuler(result);
        payloadEuler = payloadEulerAll(index, :);
        payloadAttachmentPoints = localPayloadAttachmentPoints(scenario, payloadPoint, payloadEuler);
        uavPositions = localUavPositions(result, scenario);
        uavEulerAll = localUavEuler(result, size(uavPositions, 2));
        vehiclePoints = squeeze(uavPositions(index, :, :));
        vehicleEuler = squeeze(uavEulerAll(index, :, :));
        if size(vehiclePoints, 1) == 1
            vehiclePoints = reshape(vehiclePoints, 1, 3);
            vehicleEuler = reshape(vehicleEuler, 1, 3);
        end

        localSetVisible(app.State.graphics.referenceLine, app.ShowReferenceCheckBox.Value);
        localSetVisible(app.State.graphics.topReferenceLine, app.ShowReferenceCheckBox.Value);
        localSetVisible(app.State.graphics.payloadTrail, app.ShowPayloadTrailCheckBox.Value);
        localSetVisible(app.State.graphics.topPayloadTrail, app.ShowPayloadTrailCheckBox.Value);
        localSetVisible(app.State.graphics.payloadRecentTrail, app.ShowRecentTrailCheckBox.Value);
        localSetVisible(app.State.graphics.topPayloadRecentTrail, app.ShowRecentTrailCheckBox.Value);
        localSetVisible(app.State.graphics.obstacleHandles, app.ShowObstaclesCheckBox.Value);
        localSetVisible(app.State.graphics.topObstacleHandles, app.ShowObstaclesCheckBox.Value);
        set(app.State.graphics.payloadTrail, 'XData', result.payloadPosition(1:index, 1), ...
            'YData', result.payloadPosition(1:index, 2), ...
            'ZData', result.payloadPosition(1:index, 3));
        recentIndices = fc_recent_trail_indices(result.time, index, localRecentTrailDuration(app, result));
        set(app.State.graphics.payloadRecentTrail, 'XData', result.payloadPosition(recentIndices, 1), ...
            'YData', result.payloadPosition(recentIndices, 2), ...
            'ZData', result.payloadPosition(recentIndices, 3));
        set(app.State.graphics.payloadPoint, 'XData', payloadPoint(1), 'YData', payloadPoint(2), 'ZData', payloadPoint(3));
        if localPayloadIsBox(scenario)
            localSetVisible(app.State.graphics.payloadPoint, false);
            localUpdatePayloadBox(app.State.graphics, scenario, payloadPoint, payloadEuler);
            localSetVisible(app.State.graphics.payloadBoxPatch, true);
            localSetVisible(app.State.graphics.payloadBoxMarkers, true);
            localSetVisible(app.State.graphics.payloadBoxCenter, true);
        else
            localSetVisible(app.State.graphics.payloadPoint, true);
            localSetVisible(app.State.graphics.payloadBoxPatch, false);
            localSetVisible(app.State.graphics.payloadBoxMarkers, false);
            localSetVisible(app.State.graphics.payloadBoxCenter, false);
        end
        set(app.State.graphics.topPayloadTrail, 'XData', result.payloadPosition(1:index, 1), ...
            'YData', result.payloadPosition(1:index, 2));
        set(app.State.graphics.topPayloadRecentTrail, 'XData', result.payloadPosition(recentIndices, 1), ...
            'YData', result.payloadPosition(recentIndices, 2));
        set(app.State.graphics.topPayloadPoint, 'XData', payloadPoint(1), 'YData', payloadPoint(2));
        if localPayloadIsBox(scenario) && localGraphicsReady(app.State.graphics.topPayloadBoxLine)
            [boxX, boxY] = localPayloadBoxTopProjection(scenario, payloadPoint, payloadEuler);
            set(app.State.graphics.topPayloadBoxLine, 'XData', boxX, 'YData', boxY);
            localSetVisible(app.State.graphics.topPayloadBoxLine, app.ShowPayloadTrailCheckBox.Value);
        elseif localGraphicsReady(app.State.graphics.topPayloadBoxLine)
            set(app.State.graphics.topPayloadBoxLine, 'XData', nan, 'YData', nan);
        end

        for k = 1:size(vehiclePoints, 1)
            trail = app.State.graphics.uavTrails(k);
            if localGraphicsReady(trail)
                set(trail, 'XData', squeeze(uavPositions(1:index, k, 1)), ...
                    'YData', squeeze(uavPositions(1:index, k, 2)), ...
                    'ZData', squeeze(uavPositions(1:index, k, 3)));
                localSetVisible(trail, app.ShowUavTrailCheckBox.Value);
            end
            recentTrail = app.State.graphics.uavRecentTrails(k);
            if localGraphicsReady(recentTrail)
                set(recentTrail, 'XData', squeeze(uavPositions(recentIndices, k, 1)), ...
                    'YData', squeeze(uavPositions(recentIndices, k, 2)), ...
                    'ZData', squeeze(uavPositions(recentIndices, k, 3)));
                localSetVisible(recentTrail, app.ShowRecentTrailCheckBox.Value);
            end
            topTrail = app.State.graphics.topUavTrails(k);
            if localGraphicsReady(topTrail)
                set(topTrail, 'XData', squeeze(uavPositions(1:index, k, 1)), ...
                    'YData', squeeze(uavPositions(1:index, k, 2)));
                localSetVisible(topTrail, app.ShowUavTrailCheckBox.Value);
            end
            topRecentTrail = app.State.graphics.topUavRecentTrails(k);
            if localGraphicsReady(topRecentTrail)
                set(topRecentTrail, 'XData', squeeze(uavPositions(recentIndices, k, 1)), ...
                    'YData', squeeze(uavPositions(recentIndices, k, 2)));
                localSetVisible(topRecentTrail, app.ShowRecentTrailCheckBox.Value);
            end
            topPoint = app.State.graphics.topUavPoints(k);
            if localGraphicsReady(topPoint)
                set(topPoint, 'XData', vehiclePoints(k, 1), 'YData', vehiclePoints(k, 2));
            end
            if isfield(app.State.graphics, 'uavPoints3d')
                point3d = app.State.graphics.uavPoints3d(k);
                if localGraphicsReady(point3d)
                    set(point3d, 'XData', vehiclePoints(k, 1), 'YData', vehiclePoints(k, 2), 'ZData', vehiclePoints(k, 3));
                    localSetVisible(point3d, lightweight);
                end
            end
        end

        visualScale = localUavVisualScale(scenario);
        if lightweight
            if iscell(app.State.graphics.uavModelHandles)
                for k = 1:numel(app.State.graphics.uavModelHandles)
                    localSetVisible(app.State.graphics.uavModelHandles{k}, false);
                end
            else
                localSetVisible(app.State.graphics.uavModelHandles, false);
            end
        else
            nUav = size(vehiclePoints, 1);
            if ~iscell(app.State.graphics.uavModelHandles)
                app.State.graphics.uavModelHandles = cell(nUav, 1);
            end
            for k = 1:nUav
                thrustRatio = 0.0;
                if isfield(result, 'vehicleThrustRatio') && ~isempty(result.vehicleThrustRatio)
                    thrustRatio = result.vehicleThrustRatio(index, k);
                end
                if numel(app.State.graphics.uavModelHandles) >= k
                    existingHandles = app.State.graphics.uavModelHandles{k};
                else
                    existingHandles = [];
                end
                app.State.graphics.uavModelHandles{k} = fc_update_vehicle_model( ...
                    app.TrajectoryAxes, existingHandles, vehiclePoints(k, :), ...
                    vehicleEuler(k, :), visualScale, thrustRatio);
                localSetVisible(app.State.graphics.uavModelHandles{k}, true);
            end
        end

        if lightweight
            localSetVisible(app.State.graphics.cableCurveHandles, false);
        else
            localDeleteGraphics(app.State.graphics.cableCurveHandles);
            app.State.graphics.cableCurveHandles = gobjects(0);
        end
        for k = 1:size(vehiclePoints, 1)
            cableLine = app.State.graphics.cableLines(k);
            if localGraphicsReady(cableLine)
                localSetVisible(cableLine, lightweight && app.ShowCablesCheckBox.Value);
            end
            tensionRatio = localTensionRatio(result, scenario, index, k);
            cableStartPoint = payloadAttachmentPoints(k, :);
            if localGraphicsReady(cableLine)
                set(cableLine, ...
                    'XData', [cableStartPoint(1), vehiclePoints(k, 1)], ...
                    'YData', [cableStartPoint(2), vehiclePoints(k, 2)], ...
                    'ZData', [cableStartPoint(3), vehiclePoints(k, 3)]);
            end
            curveOptions = struct( ...
                'samples', 24, ...
                'Color', [0.36 0.36 0.36], ...
                'LineWidth', 1.25, ...
                'CableLengthM', scenario.cables.length_m);
            if ~lightweight
                curveHandle = fc_render_cable_curve( ...
                    app.TrajectoryAxes, ...
                    cableStartPoint, ...
                    vehiclePoints(k, :), ...
                    tensionRatio, ...
                    curveOptions);
                app.State.graphics.cableCurveHandles = [app.State.graphics.cableCurveHandles; curveHandle]; %#ok<AGROW>
                localSetVisible(curveHandle, app.ShowCablesCheckBox.Value);
            end

            topCableLine = app.State.graphics.topCableLines(k);
            if localGraphicsReady(topCableLine)
                set(topCableLine, ...
                    'XData', [cableStartPoint(1), vehiclePoints(k, 1)], ...
                    'YData', [cableStartPoint(2), vehiclePoints(k, 2)]);
                localSetVisible(topCableLine, app.ShowCablesCheckBox.Value);
            end
        end

        localApplyTrajectoryLimits(app);
        localApplyTopViewLimits(app);
    end

    function renderTensionFrame(result, index)
        if ~localAxesReady(app.AnalysisAxes)
            stopTimerIfNeeded();
            return;
        end
        if isempty(result.tensions)
            return;
        end
        values = double(result.tensions(index, :));
        values = values(:)';
        if ~isfield(app.State.graphics, 'tensionBar') || ~localGraphicsReady(app.State.graphics.tensionBar)
            cla(app.AnalysisAxes);
            app.State.graphics.tensionBar = bar(app.AnalysisAxes, values, 'FaceColor', [0.2, 0.55, 0.8]);
        else
            set(app.State.graphics.tensionBar, 'YData', values);
        end
        ymax = max([values(:); double(result.tensions(:)); 1]);
        ylim(app.AnalysisAxes, [0, ymax * 1.1]);
        title(app.AnalysisAxes, sprintf('当前张力分布 | 帧 %d', index));
        xlabel(app.AnalysisAxes, '无人机');
        ylabel(app.AnalysisAxes, '张力 (N)');
        grid(app.AnalysisAxes, 'on');
    end

    function playAnimation()
        if isempty(app.State.result) || ~localAppReady(app)
            return;
        end
        stopTimerIfNeeded();
        app.State.lastPlaybackTick = tic;
        app.State.playbackRemainderS = 0.0;
        app.State.playTimer = timer( ...
            'ExecutionMode', 'fixedSpacing', ...
            'BusyMode', 'drop', ...
            'Period', 0.10, ...
            'TimerFcn', @(~, ~) onTimerTick() ...
        );
        app.State.isPlaying = true;
        start(app.State.playTimer);
    end

    function pauseAnimation()
        stopTimerIfNeeded();
        app.State.isPlaying = false;
        app.State.playbackRemainderS = 0.0;
        if ~isempty(app.State.result) && localAppReady(app) && ~app.State.isPreviewing
            previewFrame(app.State.playIndex, false);
        end
    end

    function resetAnimation()
        stopTimerIfNeeded();
        app.State.isPlaying = false;
        app.State.playbackRemainderS = 0.0;
        previewFrame(1, false);
    end

    function localSliderChanging(app, index)
        stopTimerIfNeeded();
        app.State.isDraggingSlider = true;
        app.State.playbackRemainderS = 0.0;
        previewFrame(index, true);
    end

    function localSliderChanged(app, index)
        app.State.isDraggingSlider = false;
        app.State.playbackRemainderS = 0.0;
        previewFrame(index, false);
    end

    function onTimerTick()
        if ~localAppReady(app) || app.State.isDraggingSlider
            return;
        end
        if isempty(app.State.result)
            pauseAnimation();
            return;
        end
        result = app.State.result;
        frameCount = numel(result.time);
        if app.State.playIndex >= frameCount
            pauseAnimation();
            return;
        end
        if isempty(app.State.lastPlaybackTick)
            app.State.lastPlaybackTick = tic;
        end
        elapsedSeconds = toc(app.State.lastPlaybackTick);
        app.State.lastPlaybackTick = tic;
        speedFactor = localSpeedFactor(app.SpeedDropDown.Value);
        sampleDt = localResultSampleTime(result);
        maxFrameAdvance = localMaxPlaybackFrameAdvance(speedFactor);
        [nextIndex, app.State.playbackRemainderS, shouldStop] = fc_app_playback_step( ...
            app.State.playIndex, frameCount, sampleDt, elapsedSeconds, speedFactor, app.State.playbackRemainderS, maxFrameAdvance);
        if nextIndex == app.State.playIndex
            drawnow limitrate;
            return;
        end
        previewFrame(nextIndex, true);
        drawnow limitrate;
        if shouldStop
            pauseAnimation();
        end
    end

    function onKeyValueEdited(src, event)
        if isempty(src.Data)
            return;
        end
        src.Data{event.Indices(1), event.Indices(2)} = event.NewData;
    end

    function gusts = readGustTable()
        gusts = struct([]);
        data = app.GustTable.Data;
        if isempty(data)
            return;
        end
        if istable(data)
            data = table2array(data);
        end
        for i = 1:size(data, 1)
            row = data(i, :);
            if all(cellfun(@(v) isempty(v) || (isnumeric(v) && isnan(v)), num2cell(row)))
                continue;
            end
            gusts(end + 1).t_start_s = double(row(1)); %#ok<AGROW>
            gusts(end).t_end_s = double(row(2));
            gusts(end).vector_mps = [double(row(3)), double(row(4)), double(row(5))];
        end
    end

    function faults = readFaultTable()
        faults = struct([]);
        data = app.FaultTable.Data;
        if isempty(data)
            return;
        end
        if istable(data)
            data = table2cell(data);
        end
        for i = 1:size(data, 1)
            row = data(i, :);
            if isempty(row{1})
                continue;
            end
            faults(end + 1).type = char(string(row{1})); %#ok<AGROW>
            faults(end).vehicle_index = double(localValueToNumeric(row{2}));
            faults(end).t_start_s = double(localValueToNumeric(row{3}));
            faults(end).t_end_s = double(localValueToNumeric(row{4}));
            faults(end).scale = double(localValueToNumeric(row{5}));
        end
    end

    function stopTimerIfNeeded()
        if isfield(app.State, 'playTimer') && ~isempty(app.State.playTimer) && isvalid(app.State.playTimer)
            stop(app.State.playTimer);
            delete(app.State.playTimer);
        end
        app.State.playTimer = [];
    end

    function localSetPreviewingFalse()
        if isfield(app, 'State')
            app.State.isPreviewing = false;
        end
    end

    function onClose(fig)
        stopTimerIfNeeded();
        localDeleteGraphics(app.State.graphics);
        if isvalid(fig)
            delete(fig);
        end
    end
end

function items = localScenarioItems(configsDir)
catalog = fc_scenario_catalog(configsDir);
coreItems = {
    'dual_screen_rigid_transport.json'
    'hover_lift_fc30.json'
    'straight_transport_fc30.json'
    'turn_transport_fc100.json'
    'slit_passage_fc30.json'
    'horizontal_gap_fc30.json'
    'fc200_box_lift_100kg.json'
};
availableItems = string({catalog.file_name});
items = reshape(coreItems(ismember(string(coreItems), availableItems)), 1, []);
if isempty(items)
    items = {'dual_screen_rigid_transport.json'};
end
end

function data = localStructTable(inputStruct)
data = localStructRows(inputStruct, '');
end

function outputStruct = applyKeyValueTable(outputStruct, tableData)
if isempty(tableData)
    return;
end
if istable(tableData)
    tableData = table2cell(tableData);
end
for idx = 1:size(tableData, 1)
    fieldName = tableData{idx, 1};
    if isempty(fieldName)
        continue;
    end
    outputStruct = localSetNestedField(outputStruct, char(string(fieldName)), localParseValue(tableData{idx, 2}));
end
end

function rows = localStructRows(inputStruct, prefix)
fields = fieldnames(inputStruct);
rows = cell(0, 2);
for idx = 1:numel(fields)
    fieldName = fields{idx};
    fullName = fieldName;
    if ~isempty(prefix)
        fullName = [prefix, '.', fieldName];
    end
    value = inputStruct.(fieldName);
    if isstruct(value) && isscalar(value)
        rows = [rows; localStructRows(value, fullName)]; %#ok<AGROW>
    else
        rows(end + 1, :) = {fullName, localValueToString(value)}; %#ok<AGROW>
    end
end
end

function outputStruct = localSetNestedField(outputStruct, fieldPath, value)
parts = strsplit(fieldPath, '.');
if numel(parts) == 1
    outputStruct.(parts{1}) = value;
    return;
end
head = parts{1};
tail = strjoin(parts(2:end), '.');
if ~isfield(outputStruct, head) || ~isstruct(outputStruct.(head))
    outputStruct.(head) = struct();
end
outputStruct.(head) = localSetNestedField(outputStruct.(head), tail, value);
end

function faultCell = localFaultCell(events)
if isempty(events)
    faultCell = cell(0, 5);
    return;
end
if ~iscell(events)
    events = num2cell(events);
end
faultCell = cell(numel(events), 5);
for idx = 1:numel(events)
    event = events{idx};
    faultCell(idx, :) = {event.type, event.vehicle_index, event.t_start_s, event.t_end_s, event.scale};
end
end

function lines = localStructLines(inputStruct, titleText)
fields = fieldnames(inputStruct);
lines = {titleText};
for idx = 1:numel(fields)
    fieldName = fields{idx};
    lines{end + 1} = sprintf('%s: %s', fieldName, localValueToString(inputStruct.(fieldName))); %#ok<AGROW>
end
end

function value = localParseValue(raw)
if isnumeric(raw) || islogical(raw)
    value = raw;
    return;
end

text = strtrim(char(string(raw)));
if isempty(text)
    value = '';
    return;
end

if any(text == '[') || any(text == ';')
    try
        value = str2num(text); %#ok<ST2NM>
        if ~isempty(value)
            return;
        end
    catch
    end
end

numericValue = str2double(text);
if ~isnan(numericValue)
    value = numericValue;
    return;
end

if strcmpi(text, 'true')
    value = true;
    return;
end
if strcmpi(text, 'false')
    value = false;
    return;
end

value = text;
end

function text = localValueToString(value)
if isnumeric(value)
    text = mat2str(value);
elseif islogical(value)
    text = mat2str(value);
elseif ischar(value) || isstring(value)
    text = char(string(value));
elseif isstruct(value)
    text = '<struct>';
elseif iscell(value)
    text = '<cell>';
else
    text = '<complex>';
end
end

function numericValue = localValueToNumeric(value)
if isnumeric(value)
    numericValue = value;
else
    numericValue = str2double(char(string(value)));
end
end

function flat = localFlattenScenario(scenario)
flat = struct();
flat.name = string(scenario.meta.name);
flat.description = string(scenario.meta.description);
flat.preset = string(scenario.vehicle.preset);
flat.payload_mass_kg = scenario.payload.mass_kg;
flat.cable_length_m = scenario.cables.length_m;
flat.anti_swing_mode = string(localStructField(scenario.controller, 'anti_swing_mode', 'none'));
flat.wind_mode = string(scenario.disturbance.wind_mode);
flat.t_end_s = scenario.solver.t_end_s;
flat.reference_profile = string(scenario.reference.profile);
flat.output_style = string(scenario.outputs.figure_style);
end

function factor = localSpeedFactor(text)
switch char(string(text))
    case '0.5x'
        factor = 0.5;
    case '2x'
        factor = 2.0;
    case '4x'
        factor = 4.0;
    otherwise
        factor = 1.0;
end
end

function maxFrameAdvance = localMaxPlaybackFrameAdvance(speedFactor)
if speedFactor <= 1.0
    maxFrameAdvance = 1;
elseif speedFactor <= 2.0
    maxFrameAdvance = 2;
else
    maxFrameAdvance = 4;
end
end

function sampleDt = localResultSampleTime(result)
sampleDt = 0.05;
if isfield(result, 'time') && numel(result.time) >= 2
    diffs = diff(double(result.time(:)));
    diffs = diffs(isfinite(diffs) & diffs > 0);
    if ~isempty(diffs)
        sampleDt = median(diffs);
    end
end
sampleDt = max(sampleDt, eps);
end

function serializable = localScenarioToSerializable(scenario)
serializable = scenario;
serializable.payload.attach_points_body_m = double(serializable.payload.attach_points_body_m);
serializable.formation.anchors_body_m = double(serializable.formation.anchors_body_m);
end

function limits = localComputeTrajectoryLimits(result, scenario)
payload = double(result.payloadPosition);
reference = double(localDesiredPosition(result));
uavPositions = localUavPositions(result, scenario);
allUavPoints = reshape(uavPositions, [], 3);

allPoints = [payload; reference; allUavPoints; 0 0 0];
if isfield(result, 'sceneObstacles') && ~isempty(result.sceneObstacles)
    obstaclePoints = localObstaclePoints(result.sceneObstacles);
    allPoints = [allPoints; obstaclePoints];
end
mins = min(allPoints, [], 1);
maxs = max(allPoints, [], 1);
ranges = maxs - mins;
baseMargin = max(ranges * 0.08, [1 1 1]);

limits = struct();
limits.x = [mins(1) - baseMargin(1), maxs(1) + baseMargin(1)];
limits.y = [mins(2) - baseMargin(2), maxs(2) + baseMargin(2)];
limits.z = [min(0, mins(3) - baseMargin(3) * 0.2), maxs(3) + baseMargin(3)];
end

function localApplyTrajectoryLimits(app)
if ~isfield(app.State, 'trajectoryLimits') || isempty(app.State.trajectoryLimits)
    return;
end
if ~localAxesReady(app.TrajectoryAxes)
    return;
end

limits = app.State.trajectoryLimits;
app.TrajectoryAxes.XLim = limits.x;
app.TrajectoryAxes.YLim = limits.y;
app.TrajectoryAxes.ZLim = limits.z;
app.TrajectoryAxes.XLimMode = 'manual';
app.TrajectoryAxes.YLimMode = 'manual';
app.TrajectoryAxes.ZLimMode = 'manual';
end

function localApplyTopViewLimits(app)
if ~isfield(app.State, 'trajectoryLimits') || isempty(app.State.trajectoryLimits)
    return;
end
if ~isfield(app, 'TopViewAxes') || ~localAxesReady(app.TopViewAxes)
    return;
end
limits = app.State.trajectoryLimits;
app.TopViewAxes.XLim = limits.x;
app.TopViewAxes.YLim = limits.y;
app.TopViewAxes.XLimMode = 'manual';
app.TopViewAxes.YLimMode = 'manual';
end

function handles = localRenderTopObstacles(ax, result)
handles = gobjects(0);
if ~isfield(result, 'sceneObstacles') || isempty(result.sceneObstacles) || ~localAxesReady(ax)
    return;
end
obstacles = result.sceneObstacles;
if iscell(obstacles)
    obstacles = [obstacles{:}];
end
for idx = 1:numel(obstacles)
    obstacle = obstacles(idx);
    center = localStructField(obstacle, 'center_m', [0 0 0]);
    if strcmp(char(string(obstacle.type)), 'slit_gate')
        normalAxis = char(string(localStructField(obstacle, 'normal_axis', 'x')));
        halfWidth = localStructField(obstacle, 'half_width_m', 1.0);
        tolerance = localStructField(obstacle, 'plane_tolerance_m', 0.5);
        if strcmp(normalAxis, 'x')
            x = center(1) + tolerance .* [-1 1 1 -1 -1];
            y = center(2) + halfWidth .* [-1 -1 1 1 -1];
        else
            x = center(1) + halfWidth .* [-1 1 1 -1 -1];
            y = center(2) + tolerance .* [-1 -1 1 1 -1];
        end
        handles(end + 1) = plot(ax, x, y, '-', 'Color', [0.25 0.25 0.25], 'LineWidth', 1.4, 'HandleVisibility', 'off'); %#ok<AGROW>
    elseif strcmp(char(string(obstacle.type)), 'box')
        sizeValue = localStructField(obstacle, 'size_m', [1 1 1]);
        x = center(1) + 0.5 * sizeValue(1) .* [-1 1 1 -1 -1];
        y = center(2) + 0.5 * sizeValue(2) .* [-1 -1 1 1 -1];
        handles(end + 1) = plot(ax, x, y, '-', 'Color', [0.45 0.18 0.12], 'LineWidth', 1.2, 'HandleVisibility', 'off'); %#ok<AGROW>
    end
end
end

function ratio = localTensionRatio(result, scenario, index, uavIndex)
ratio = 0.7;
if isfield(result, 'tensions') && ~isempty(result.tensions)
    minTension = scenario.cables.min_tension_n;
    maxTension = scenario.cables.max_tension_n;
    ratio = (result.tensions(index, uavIndex) - minTension) / max(maxTension - minTension, eps);
end
ratio = max(0, min(1, ratio));
end

function tf = localPayloadIsBox(scenario)
tf = isfield(scenario, 'payload') && isfield(scenario.payload, 'attach_points_body_m');
if tf && isfield(scenario.payload, 'shape')
    tf = ~strcmp(char(string(scenario.payload.shape)), 'point');
end
end

function localUpdatePayloadBox(graphics, scenario, payloadPoint, payloadEuler)
rotation = localRotationMatrix(payloadEuler);
half = scenario.payload.size_m / 2;
x = half(1); y = half(2); z = half(3);
verticesLocal = [-x -y -z; -x  y -z;  x  y -z;  x -y -z;
                  -x -y  z; -x  y  z;  x  y  z;  x -y  z];
com = reshape(scenario.payload.center_of_mass_body_m, 1, []);
verticesWorld = (rotation * (verticesLocal - com)')' + payloadPoint;
attach = scenario.payload.attach_points_body_m;
attachWorld = (rotation * (attach - com)')' + payloadPoint;
if localGraphicsReady(graphics.payloadBoxPatch)
    set(graphics.payloadBoxPatch, 'Vertices', verticesWorld);
end
if localGraphicsReady(graphics.payloadBoxMarkers)
    set(graphics.payloadBoxMarkers, 'XData', attachWorld(:, 1), ...
        'YData', attachWorld(:, 2), 'ZData', attachWorld(:, 3), ...
        'SizeData', 36 * ones(size(attachWorld, 1), 1));
end
if localGraphicsReady(graphics.payloadBoxCenter)
    set(graphics.payloadBoxCenter, 'XData', payloadPoint(1), ...
        'YData', payloadPoint(2), 'ZData', payloadPoint(3));
end
end

function points = localPayloadAttachmentPoints(scenario, payloadPoint, payloadEuler)
if nargin < 3 || isempty(payloadEuler)
    payloadEuler = [0 0 0];
end
attachPoints = scenario.payload.attach_points_body_m;
if iscell(attachPoints)
    attachPoints = cell2mat(attachPoints);
end
centerOfMassBody = [0 0 0];
if isfield(scenario.payload, 'center_of_mass_body_m')
    centerOfMassBody = reshape(scenario.payload.center_of_mass_body_m, 1, []);
end
rotation = localRotationMatrix(payloadEuler);
points = zeros(size(attachPoints));
for index = 1:size(attachPoints, 1)
    points(index, :) = reshape(payloadPoint, 1, []) + (rotation * (attachPoints(index, :) - centerOfMassBody)')';
end
end

function [xData, yData] = localPayloadBoxTopProjection(scenario, payloadPoint, payloadEuler)
payloadPoint = reshape(payloadPoint, 1, []);
if nargin < 3 || isempty(payloadEuler)
    payloadEuler = [0 0 0];
end
attachPoints = scenario.payload.attach_points_body_m;
if iscell(attachPoints)
    attachPoints = cell2mat(attachPoints);
end
if isfield(scenario.payload, 'size_m')
    sizeValue = reshape(scenario.payload.size_m, 1, []);
    halfX = sizeValue(1) / 2;
    halfY = sizeValue(2) / 2;
    halfZ = sizeValue(3) / 2;
    localCorners = [
        -halfX -halfY halfZ
        halfX -halfY halfZ
        halfX halfY halfZ
        -halfX halfY halfZ
        -halfX -halfY halfZ
    ];
else
    minX = min(attachPoints(:, 1)) - 0.125;
    maxX = max(attachPoints(:, 1)) + 0.125;
    minY = min(attachPoints(:, 2)) - 0.125;
    maxY = max(attachPoints(:, 2)) + 0.125;
    localCorners = [
        minX minY 0
        maxX minY 0
        maxX maxY 0
        minX maxY 0
        minX minY 0
    ];
end
rotation = localRotationMatrix(payloadEuler);
worldCorners = (rotation * localCorners')' + payloadPoint;
xData = worldCorners(:, 1)';
yData = worldCorners(:, 2)';
end

function ready = localAppReady(app)
ready = isfield(app, 'UIFigure') && isvalid(app.UIFigure);
end

function ready = localAxesReady(axisHandle)
ready = ~isempty(axisHandle) && isvalid(axisHandle) && isa(axisHandle, 'matlab.ui.control.UIAxes');
end

function ready = localGraphicsReady(graphicsHandle)
if iscell(graphicsHandle)
    ready = all(cellfun(@(item) ~isempty(item) && all(isgraphics(item)), graphicsHandle));
    return;
end
ready = ~isempty(graphicsHandle) && all(isgraphics(graphicsHandle));
end

function localDeleteGraphics(graphicsValue)
if iscell(graphicsValue)
    for index = 1:numel(graphicsValue)
        localDeleteGraphics(graphicsValue{index});
    end
    return;
end
if isempty(graphicsValue)
    return;
end
try
    if isstruct(graphicsValue)
        names = fieldnames(graphicsValue);
        for idx = 1:numel(names)
            localDeleteGraphics(graphicsValue.(names{idx}));
        end
    else
        delete(graphicsValue(isgraphics(graphicsValue)));
    end
catch
end
end

function localSetVisible(graphicsHandle, isVisible)
if iscell(graphicsHandle)
    for index = 1:numel(graphicsHandle)
        localSetVisible(graphicsHandle{index}, isVisible);
    end
    return;
end
if isempty(graphicsHandle)
    return;
end
try
    graphicsHandle = graphicsHandle(isgraphics(graphicsHandle));
    if isempty(graphicsHandle)
        return;
    end
    if isVisible
        set(graphicsHandle, 'Visible', 'on');
    else
        set(graphicsHandle, 'Visible', 'off');
    end
catch
end
end

function uavPositions = localUavPositions(result, scenario)
if isfield(result, 'uavPosition') && ~isempty(result.uavPosition)
    uavPositions = result.uavPosition;
elseif isfield(result, 'vehiclePosition') && ~isempty(result.vehiclePosition)
    uavPositions = result.vehiclePosition;
else
    anchors = scenario.formation.anchors_body_m;
    if iscell(anchors)
        anchors = cell2mat(anchors);
    end
    uavPositions = zeros(size(result.payloadPosition, 1), size(anchors, 1), 3);
    for idx = 1:size(result.payloadPosition, 1)
        uavPositions(idx, :, :) = anchors + result.payloadPosition(idx, :);
    end
end
end

function uavEuler = localUavEuler(result, uavCount)
if isfield(result, 'uavEulerRad') && ~isempty(result.uavEulerRad)
    uavEuler = result.uavEulerRad;
elseif isfield(result, 'vehicleEulerRad') && ~isempty(result.vehicleEulerRad)
    uavEuler = result.vehicleEulerRad;
else
    uavEuler = zeros(numel(result.time), uavCount, 3);
end
end

function payloadEuler = localPayloadEuler(result)
if isfield(result, 'payloadEulerRad') && ~isempty(result.payloadEulerRad)
    payloadEuler = result.payloadEulerRad;
else
    payloadEuler = zeros(numel(result.time), 3);
end
end

function desiredPosition = localDesiredPosition(result)
if isfield(result, 'desiredPosition') && ~isempty(result.desiredPosition)
    desiredPosition = result.desiredPosition;
else
    desiredPosition = result.referencePosition;
end
end

function duration = localRecentTrailDuration(app, result)
duration = 2.0;
if nargin >= 2 && isfield(result, 'recentTrailDurationS') && ~isempty(result.recentTrailDurationS)
    duration = result.recentTrailDurationS;
end
if isfield(app, 'RecentTrailDurationField') && isvalid(app.RecentTrailDurationField)
    duration = app.RecentTrailDurationField.Value;
end
duration = max(0, duration);
end

function duration = localScenarioRecentTrailDuration(scenario)
duration = 2.0;
if isfield(scenario, 'outputs') && isfield(scenario.outputs, 'recent_trail_duration_s')
    duration = scenario.outputs.recent_trail_duration_s;
end
duration = max(0, duration);
end

function color = localUavTrailColor(index)
palette = [
    0.10 0.34 0.82
    0.85 0.32 0.12
    0.20 0.58 0.25
    0.55 0.25 0.72
];
color = palette(mod(index - 1, size(palette, 1)) + 1, :);
end

function scale = localUavVisualScale(scenario)
scale = fc_uav_visual_scale(scenario);
end

function rotation = localRotationMatrix(euler)
roll = euler(1);
pitch = euler(2);
yaw = euler(3);
cr = cos(roll); sr = sin(roll);
cp = cos(pitch); sp = sin(pitch);
cy = cos(yaw); sy = sin(yaw);
rotation = [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr
    -sp, cp * sr, cp * cr
];
end

function points = localObstaclePoints(obstacles)
points = zeros(0, 3);
if iscell(obstacles)
    obstacles = [obstacles{:}];
end
for idx = 1:numel(obstacles)
    obstacle = obstacles(idx);
    center = localStructField(obstacle, 'center_m', [0 0 0]);
    if isfield(obstacle, 'size_m')
        halfSize = reshape(obstacle.size_m, 1, []) ./ 2;
    else
        halfSize = [
            localStructField(obstacle, 'plane_tolerance_m', 0.5), ...
            localStructField(obstacle, 'half_width_m', 1.0), ...
            localStructField(obstacle, 'half_height_m', 1.0)
        ];
    end
    points = [points; center - halfSize; center + halfSize]; %#ok<AGROW>
end
end

function value = localStructField(inputStruct, fieldName, defaultValue)
if isfield(inputStruct, fieldName)
    value = inputStruct.(fieldName);
else
    value = defaultValue;
end
value = reshape(value, 1, []);
end

function localSetButtonEnabled(buttonHandle, state)
try
    if ~isempty(buttonHandle) && isvalid(buttonHandle)
        buttonHandle.Enable = state;
    end
catch
end
end

function relative = localRelativePath(pathValue, rootDir)
pathValue = char(string(pathValue));
rootDir = char(string(rootDir));
if startsWith(lower(pathValue), lower(rootDir))
    relative = strrep(pathValue, [rootDir filesep], '');
else
    relative = pathValue;
end
end

function lines = localErrorSummary(headerText, err)
lines = {
    headerText
    sprintf('identifier: %s', err.identifier)
    sprintf('message: %s', err.message)
};
if ~isempty(err.cause)
    for idx = 1:numel(err.cause)
        lines{end + 1} = sprintf('cause %d: %s', idx, err.cause{idx}.message); %#ok<AGROW>
    end
end
end

function lines = localRunLogLines(result, scenario, outputDir, solverMode)
lines = fc_format_run_log_lines(result, scenario, outputDir, solverMode);
end

function labels = localSeriesLabels(prefix, count)
labels = cell(1, count);
for index = 1:count
    labels{index} = sprintf('%s%d', prefix, index);
end
end

function vec = localColumnVector(data, targetLength)
if isempty(data)
    vec = nan(targetLength, 1);
    return;
end
vec = reshape(data, [], 1);
if nargin >= 2 && numel(vec) ~= targetLength
    trimmed = nan(targetLength, 1);
    nCopy = min(numel(vec), targetLength);
    trimmed(1:nCopy) = vec(1:nCopy);
    vec = trimmed;
end
end

function localSetLineData3(handle, x, y, z)
if isempty(handle) || ~isgraphics(handle)
    return;
end
n = max([numel(x), numel(y), numel(z)]);
set(handle, ...
    'XData', localColumnVector(x, n), ...
    'YData', localColumnVector(y, n), ...
    'ZData', localColumnVector(z, n));
end

function localSetPointData3(handle, x, y, z)
if isempty(handle) || ~isgraphics(handle)
    return;
end
xv = localColumnVector(x);
n = numel(xv);
yv = localColumnVector(y, n);
zv = localColumnVector(z, n);
set(handle, 'XData', xv, 'YData', yv, 'ZData', zv);
end
