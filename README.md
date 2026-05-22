# 双机/多机协同吊运科研仿真平台

本项目当前主线是 **MATLAB 双四旋翼无人机协同吊挂刚性显示屏仿真**：通过 JSON 场景配置运行起吊、长距离平飞、整体协同转向、继续平飞、悬停、平稳降落、动画可视化和指标导出。四机 FC200 场景保留为后续扩展研究，不再作为默认成功演示。

## 目录结构

- `configs/`：场景预设与共享参数协议
- `matlab/`：MATLAB 主求解器、可视化、导出与可选 App 入口
- `python/`：历史镜像求解器与回归对照
- `outputs/`：仿真输出目录
- `docs/`：配置协议、运行说明和 App 教程

## 快速开始

主线脚本：

```matlab
cd('E:\阮景\科研\大创\多机协同吊运理论与应用\大疆FC200四机编队协同');
run('matlab/run_dual_screen_demo.m');
```

单次仿真：

```matlab
addpath(genpath(fullfile(pwd, 'matlab')));
result = fc_run_simulation( ...
    fullfile('configs','scenarios','dual_screen_rigid_transport.json'), ...
    fullfile('outputs','dual_screen_rigid_transport') ...
);
result.metrics
```

MATLAB 测试：

```matlab
results = runtests('matlab/tests');
assert(all([results.Passed]));
```

Python 回归：

```powershell
$env:PYTHONPATH = 'python'
& "C:\Users\26410\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe" `
  -m unittest discover -s python\tests -v
```

## 当前能力

- 支持 `vehicle.count = 2` 或 `4`
- 支持 `payload.shape = "screen_panel"` 刚性显示屏薄板
- 双机主场景 `dual_screen_rigid_transport.json` 覆盖起吊、长时间平飞、整体协同转向、转向后继续平飞、终点悬停和平稳降落
- 双机显示屏使用非 Y 型双独立吊索，默认 `constraint_mode = "taut"`，载荷由绳索力驱动，不再把屏幕位置直接贴到期望轨迹
- 编队锚点随平滑后的 `reference.yaw` 旋转；当前版本是保守物理原型，`terminal_settled` 仍是后续控制优化目标
- 导出 CSV、MAT、JSON、PNG 和 GIF
- App Designer 入口 `fc_launch_app()` 保留为可选交互界面

## 真实性边界

本项目适合科研演示、控制策略对比、论文图表和后续高保真平台迁移。FC200 官方飞控、ESC、电机/桨叶气动、吊挂传感器和真实风场参数不可得，因此 `fc200_hypothesis` 是科研假设参数组，不能宣称为 DJI 官方数字孪生。
