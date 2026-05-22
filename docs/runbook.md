# 运行说明

## 主线脚本验收

当前主交付路线是 MATLAB 脚本 + JSON 配置 + 可视化导出。推荐先运行：

```matlab
cd('E:\阮景\科研\大创\多机协同吊运理论与应用\大疆FC200四机编队协同');
run('matlab/run_dual_screen_demo.m');
```

该脚本会运行 `dual_screen_rigid_transport.json`，并导出 `outputs\dual_screen_rigid_transport` 下的 `timeseries.csv`、`metrics.json`、`figures\summary.png` 和 `animation.gif`。

## App 可选验收路线

完整界面教程见 [app-guide.md](app-guide.md)。推荐启动命令：

```matlab
cd('E:\阮景\科研\大创\多机协同吊运理论与应用\大疆FC200四机编队协同');
addpath(genpath(fullfile(pwd, 'matlab')));
clear functions;
rehash toolboxcache;
app = fc_launch_app();
```

推荐验收流程：

1. 选择 `dual_screen_rigid_transport.json`。
2. 模式选择 `matlab_local`。
3. 点击“刷新预览”，确认场景参数加载正常。
4. 点击“运行仿真”，等待 `运行完成`。
5. 在“运行与动画”页确认 3D 主视图和俯视图同步刷新。
6. 检查刚性显示屏薄板、质心标记、两个上边缘挂点、两根固定长度柔性吊索和两架无人机。
7. 点击“播放”，确认显示屏姿态、吊索端点和无人机姿态随时间变化。
8. 拖动底部滑条，确认预览流畅，不出现 `DestroyedObject`、`scatter3` 或 `Bar/addlistener` 错误。
9. 打开/关闭“期望轨迹、载荷质心历史轨迹、无人机历史轨迹、2s 延时轨迹、吊索、障碍物”，当前帧不应重置。
10. 修改延时轨迹数值，例如 `1.0` 或 `3.0`，短尾迹窗口应立即变化。
11. 点击“导出结果”，检查 `outputs\matlab_run` 下的 CSV、MAT、JSON、PNG 和 GIF。

## 命令行验收

```matlab
results = runtests('matlab/tests');
assert(all([results.Passed]));

result = fc_run_simulation( ...
    fullfile('configs','scenarios','dual_screen_rigid_transport.json'), ...
    fullfile('outputs','dual_screen_smoke') ...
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

- `dual_screen_rigid_transport.json`：双四旋翼吊挂刚性显示屏主线演示，覆盖起吊、长时间平飞、整体协同转向、转向后继续平飞、终点悬停和平稳降落。`terminal_settled = false` 时不得包装成终端精确收敛演示。
- `hover_lift_fc30.json`：四机对称起吊与悬停。
- `straight_transport_fc30.json`：直线运输。
- `turn_transport_fc100.json`：转弯运输和阵风响应。
- `yaw_spin_transport_fc30.json`：载荷自旋/航向变化。
- `slit_passage_fc30.json`：穿过狭缝，检查障碍物和安全间距。
- `complex_course_fc100.json`：复杂路径综合演示。
- `fc200_box_lift_100kg.json`：FC200 假设参数下的 100kg 箱体协同吊运，当前为待校准四机扩展研究场景，不作为默认成功演示。
- `fault_derate_fc200_hypothesis.json`：FC200 假设参数下的推力降额对照。

## 当前实现说明

- `matlab_local` 是主推荐模式；`python_mirror` 保留为历史回归对照。
- 本地求解器支持双机或四机，主线包含刚性显示屏薄板、两根固定长度吊索和两架四旋翼的耦合状态。
- `payloadPosition` 表示载荷质心真实位置；`desiredPosition` 表示期望轨迹；`referencePosition` 仅作为兼容别名保留。
- 载荷状态包含质心位置/速度、Euler 姿态和机体系角速度；吊索端点随载荷姿态旋转。
- 显示屏或箱体质心在 App 和 GIF 中以“质心”标记显示，质心历史轨迹用于判断真实响应是否贴近期望轨迹。
- 吊索物理上不可拉长；双机显示屏场景使用非 Y 型双独立吊索和 `constraint_mode = "taut"`，每架无人机只连接屏幕上边缘对应挂点，不引入中心汇聚点。视觉上用柔性曲线表现低张力下垂。
- 无人机平动由姿态旋转后的机体系推力、重力、阻尼和吊索反作用力共同决定，不由期望加速度直接驱动。
- 双机显示屏场景使用 `payload.shape = "screen_panel"`，`payload.flexible.enabled = false` 表示第一版仅做刚性屏；柔性屏动力学接口预留。
- 编队锚点会随平滑后的 `reference.yaw` 旋转，用于整体协同转向展示；`reference.yaw_blend_fraction` 用于避免拐点处航向瞬跳。
- 转向段会降低期望速度并限制加速度/加加速度，优先减少“拉过头再猛掉头”的现象。
- `solver.stop_condition = "payload_settled_at_final"` 时，参考轨迹结束后会继续计算，直到载荷质心在终点附近稳定或达到 `solver.max_t_end_s`。若 `max_t_end_s` 覆盖不了参考轨迹完成时间和终端保持时间，求解器会直接报错。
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
