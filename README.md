# 四机协同吊运科研仿真平台

本项目实现一个面向科研的四机协同吊运仿真平台，采用双栈结构：

- `MATLAB/Simulink + App Designer` 作为主交互、主验证与论文图输出平台
- `Python` 作为镜像求解、批量扫参与结果复核平台

## 目录结构

- `configs/`：场景预设与共享参数协议
- `python/`：Python 镜像求解器、批量实验和测试
- `matlab/`：MATLAB 主求解器、可视化和 App 入口
- `outputs/`：运行产物默认输出目录
- `docs/`：设计说明和使用说明

## 已实现范围

- 统一的场景配置格式
- 三套机型预设：`fc30_public`、`fc100_public`、`fc200_hypothesis`
- 四机刚体载荷协同吊运的简化高保真动力学
- 集中式载荷层控制、张力分配、单机跟踪与消摆接口
- MATLAB 与 Python 共用的指标定义和输出协议
- MATLAB App Designer 兼容的主入口

## 快速开始

### Python

使用内置 Python 运行单次实验：

```powershell
& "C:\Users\26410\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe" `
  python\run_simulation.py `
  --config configs\scenarios\hover_lift_fc30.json `
  --output outputs\hover_lift_fc30
```

运行 Python 测试：

```powershell
& "C:\Users\26410\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe" `
  -m unittest discover -s python\tests -v
```

### MATLAB

在 MATLAB 中执行：

```matlab
addpath(genpath(fullfile(pwd, 'matlab')));
fc = fc_sim_startup();
app = fc_launch_app();
```

或直接运行单次仿真：

```matlab
result = fc_run_simulation(fullfile('configs','scenarios','hover_lift_fc30.json'));
```

## 说明

- `fc200_hypothesis` 为科研假设参数组，不代表 DJI 官方公开机型参数。
- 当前首版不接入 ROS/Gazebo，也不包含真实飞控硬件在环。
