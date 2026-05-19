# 运行说明

## App 验收路线

完整界面教程见 [app-guide.md](app-guide.md)。推荐启动命令：

```matlab
cd('E:\阮景\科研\大创\多机协同吊运理论与应用\大疆FC200四机编队协同');
addpath(genpath(fullfile(pwd, 'matlab')));
clear functions;
rehash toolboxcache;
app = fc_launch_app();
```

推荐验收流程：

1. 选择 `fc200_box_lift_100kg.json`。
2. 模式选择 `matlab_local`。
3. 点击“刷新预览”，确认场景参数加载正常。
4. 点击“运行仿真”，等待 `运行完成`。
5. 在“运行与动画”页确认 3D 主视图和俯视图同步刷新。
6. 检查箱体载荷、质心标记、四个上角挂点、四根固定长度柔性吊索和四架无人机。
7. 点击“播放”，确认箱体姿态、吊索端点和无人机姿态随时间变化。
8. 拖动底部滑条，确认预览流畅，不出现 `DestroyedObject`、`scatter3` 或 `Bar/addlistener` 错误。
9. 打开/关闭“期望轨迹、载荷质心历史轨迹、无人机历史轨迹、2s 延时轨迹、吊索、障碍物”，当前帧不应重置。
10. 修改延时轨迹数值，例如 `1.0` 或 `3.0`，短尾迹窗口应立即变化。
11. 点击“导出结果”，检查 `outputs\matlab_run` 下的 CSV、MAT、JSON、PNG 和 GIF。

## 命令行验收

```matlab
results = runtests('matlab/tests');
assert(all([results.Passed]));

result = fc_run_simulation( ...
    fullfile('configs','scenarios','fc200_box_lift_100kg.json'), ...
    fullfile('outputs','fc200_box_smoke') ...
);
result.metrics

suite = fc_run_research_suite(fullfile('outputs','research_suite_acceptance'));
numel(suite.runs)
```

Python 回归：

```powershell
$env:PYTHONPATH='python'
& "C:\Users\26410\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe" `
  -m unittest discover -s python\tests -v
```

## 固定测试场景

- `hover_lift_fc30.json`：四机对称起吊与悬停。
- `straight_transport_fc30.json`：直线运输。
- `turn_transport_fc100.json`：转弯运输和阵风响应。
- `yaw_spin_transport_fc30.json`：载荷自旋/航向变化。
- `slit_passage_fc30.json`：穿过狭缝，检查障碍物和安全间距。
- `complex_course_fc100.json`：复杂路径综合演示。
- `fc200_box_lift_100kg.json`：FC200 假设参数下的 100kg 箱体协同吊运，默认进入研究套件。
- `fault_derate_fc200_hypothesis.json`：FC200 假设参数下的推力降额对照。

## 当前实现说明

- `matlab_local` 是主推荐模式；`python_mirror` 保留为历史回归对照。
- 本地求解器包含载荷箱体刚体、四根固定长度吊索和四架四旋翼的耦合状态。
- `payloadPosition` 表示载荷质心真实位置；`desiredPosition` 表示期望轨迹；`referencePosition` 仅作为兼容别名保留。
- 载荷状态包含质心位置/速度、Euler 姿态和机体系角速度；四根吊索端点随箱体姿态旋转。
- 箱体质心在 App 和 GIF 中以“质心”标记显示，质心历史轨迹用于判断真实响应是否贴近期望轨迹。
- 吊索物理上不可拉长；视觉上用柔性曲线表现低张力下垂。
- 无人机平动由姿态旋转后的机体系推力、重力、阻尼和吊索反作用力共同决定，不由期望加速度直接驱动。
- FC200 100kg 箱体场景默认最大倾角为 `20°`，字段为 `vehicle.dynamics.max_tilt_rad`，后续可调。
- FC200 100kg 箱体场景默认使用 `reference.planning_mode = "mass_inertia_conservative"`，期望轨迹会按载荷质量、惯量、推力裕度、倾角和吊索张力能力自动降速。
- 转向段会降低期望速度并限制加速度/加加速度，优先减少“拉过头再猛掉头”的现象。
- `solver.stop_condition = "payload_settled_at_final"` 时，参考轨迹结束后会继续计算，直到载荷质心在终点附近稳定或达到 `solver.max_t_end_s`。
- App 运行日志会显示 `reference_complete_time_s`、`terminal_settled`、`terminal_settle_time_s` 和 `terminal_reason`。
- 无人机视觉尺度由 `vehicle.visual.radius_m` 控制，并被限制在安全间距内；App 和 GIF 使用同一套尺度。
- 渲染层严格使用 `uavEulerRad` / `vehicleEulerRad`，不会强行把无人机画水平。
- “延时轨迹”默认显示当前帧往前 `2.0 s` 的短尾迹，只影响显示，不改变仿真结果。

## 常见问题

如果 App 行为像旧版本，执行：

```matlab
delete(timerfindall);
clear functions;
rehash toolboxcache;
app = fc_launch_app();
```

如果命令行看到 `failed to load settings errors_warnings plugin` 或 `Unable to load ApplicationService`，这是当前 MATLAB 环境启动问题。可优先在 MATLAB GUI 中运行同样命令，并记录该环境问题作为验收前置健康检查。

如果输出目录没有 GIF，确认是点击“导出结果”生成；“运行仿真”只负责求解和界面刷新。

## 真实性边界

当前项目是“基于公开参数与合理假设的 MATLAB 多四旋翼协同吊运工程仿真平台”，适合科研演示、控制策略对比、论文图表和后续高保真平台迁移。它不是完整的大疆 FC200 工业级数字孪生，因为官方飞控、ESC、电机/桨叶气动、传感器融合、真实风场、吊挂检测和闭源控制律参数不可得。
