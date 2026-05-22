# MATLAB App 界面交互教程

本教程面向 `fc_launch_app()` 打开的“多机协同吊运科研仿真平台”。App 是可选入口，主线验收优先使用 `matlab/run_dual_screen_demo.m`。

## 启动

在 MATLAB 命令行执行：

```matlab
cd('E:\阮景\科研\大创\多机协同吊运理论与应用\大疆FC200四机编队协同');
addpath(genpath(fullfile(pwd, 'matlab')));
clear functions;
rehash toolboxcache;
app = fc_launch_app();
```

如果刚修改过 `.m` 文件，保留 `clear functions` 和 `rehash toolboxcache`，避免 MATLAB 使用旧函数缓存。

## 推荐流程

1. 场景先选 `dual_screen_rigid_transport.json`。
2. 模式选择 `matlab_local`。
3. 点击“刷新预览”，只加载场景和界面参数。
4. 在“机型与载荷参数”“控制器参数”“扰动/故障”页按需编辑。
5. 点击“运行仿真”，等待状态栏显示 `运行完成`。
6. 在“运行与动画”页查看 3D 主视图和俯视图。
7. 使用“播放 / 暂停 / 复位”和底部滑条查看动画帧。
8. 用“期望轨迹、载荷质心历史轨迹、无人机历史轨迹、2s 延时轨迹、吊索、障碍物”复选框控制显示内容。
9. 修改“延时轨迹”数值框即可改变过去 N 秒轨迹窗口，当前帧不会被重置。
10. 到“结果分析导出”页查看指标、摆角、推力和张力。
11. 点击“导出结果”生成 CSV、MAT、JSON、PNG 和 GIF。

## 可视化说明

- 期望轨迹是系统理想目标点集合，不代表真实载荷位置。
- 双机显示屏场景的期望轨迹包含起吊、长时间平飞、整体协同转向、转向后继续平飞、终点悬停和平稳降落，编队锚点会随参考航向旋转。
- `payloadPosition` 表示载荷质心真实位置；App 会标注“质心”，并显示质心历史轨迹。
- 显示屏或箱体载荷按刚体姿态渲染；吊索连接到随载荷姿态旋转的挂点。
- “完整历史轨迹”显示从仿真开始到当前帧的路径；“延时轨迹”只显示当前帧往前 N 秒的短尾迹，默认 2 秒。
- 切换历史轨迹或延时轨迹开关只改变图元可见性并刷新当前帧，不会让动画从头播放。
- 俯视图显示 XY 平面下的期望轨迹、载荷质心轨迹、无人机轨迹、障碍物、狭缝和吊索投影，适合检查转弯、穿缝和安全间距。
- 吊索在物理求解中保持固定长度约束；视觉上用柔性曲线表现低张力下垂，不代表吊索被拉长。
- 四旋翼视觉模型严格跟随 `uavEulerRad` / `vehicleEulerRad`。自稳时看起来接近水平，是因为仿真姿态本身接近水平，不是渲染层强行拉平。

## 固定测试场景

- `dual_screen_rigid_transport.json`：双四旋翼刚性显示屏吊运主线演示。
- `hover_lift_fc30.json`：四机对称起吊与悬停。
- `straight_transport_fc30.json`：直线运输。
- `turn_transport_fc100.json`：转弯运输和阵风响应。
- `yaw_spin_transport_fc30.json`：载荷自旋/航向变化。
- `slit_passage_fc30.json`：穿过狭缝，检查障碍物和最小间距指标。
- `complex_course_fc100.json`：复杂路径综合演示。
- `fc200_box_lift_100kg.json`：FC200 假设参数下的 100kg 箱体协同吊运，当前保留为待校准四机扩展研究场景。
- `fault_derate_fc200_hypothesis.json`：FC200 假设参数下的推力降额对照。

## 手动验收

1. 启动 App 后选择 `dual_screen_rigid_transport.json + matlab_local`。
2. 点击“运行仿真”，3D 主视图应显示刚性显示屏薄板、质心、两个上边缘挂点、两根吊索和两架无人机。
3. 拖动滑条，显示屏姿态、吊索端点、质心轨迹、无人机姿态和俯视图应同步变化。
4. 打开/关闭“载荷质心历史轨迹”“无人机历史轨迹”“2s 延时轨迹”，动画应保持当前帧，不应从头播放。
5. 修改延时轨迹数值，例如 `1.0` 或 `3.0`，短尾迹长度应立即变化。
6. 查看运行日志中的 `terminal_settled` 和 `terminal_reason`；若显示 `payload_settled`，说明载荷已在终点附近稳定。
7. 点击“导出结果”，检查 `outputs\matlab_run\animation.gif` 和 `timeseries.csv`。

## 当前边界

本项目当前是“基于公开参数与合理假设的 MATLAB 多四旋翼协同吊运工程仿真平台”。主线交付为双四旋翼吊挂刚性显示屏仿真；FC200 场景仅作为四机扩展和参数假设研究保留，不能宣称完整复现大疆 FC200 工业级数字孪生。
