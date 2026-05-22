# 双 UAV 刚性显示屏协同吊运仿真平台

本仓库用于大创项目“多无人机协同吊运理论与应用研究”的 MATLAB/Python 仿真归档。当前主线聚焦 **双四旋翼 UAV 协同吊挂刚性显示屏**：系统从 JSON 场景配置出发，完成起吊、长距离平移、定点自旋、圆弧转弯、回收放置、UAV 降落、动画可视化、指标导出和论文图表生成。

## 项目定位

本项目不是 DJI 官方 FC200 数字孪生，也不是实机飞控复现。它是一个基于公开参数和合理工程假设的科研仿真平台，适合用于：

- 多 UAV 缆索悬挂载荷动力学建模；
- 双 UAV 刚性大尺寸载荷运输任务验证；
- 协同控制、单机自稳控制和张力前馈滤波策略对比；
- 论文图表、GIF 动画和指标报告生成；
- 后续向高保真 SITL 或缩比实机平台迁移。

## 当前主线成果

主线场景位于：

```text
configs/scenarios/dual_screen_rigid_transport.json
```

主线输出归档位于：

```text
outputs/dual_screen_rigid_transport_optimized/
```

已归档的关键输出包括：

- `animation.gif`：英文标注的科研展示动画，包含阶段、时间、播放倍速、比例尺、俯视 inset、UAV 与载荷标签。
- `figures/summary_cn.png`：中文结果总览图。
- `figures/summary_en.png`：英文结果总览图。
- `metrics.json`：任务完成性、跟踪误差、载荷倾角、张力、推力、安全距离等指标。
- `paper_sections_method_results.docx`：论文第 II/III 部分中文初稿。
- `paper_sections_method_results_polished.docx`：按论文论证链优化后的中文 polished 版。

当前主线指标摘要：

| 指标 | 数值 |
|---|---:|
| 最大载荷跟踪误差 | 0.1995 m |
| RMS 载荷跟踪误差 | 0.0921 m |
| 最终载荷误差 | 0.0991 m |
| 最大载荷倾角 | 5.7744 deg |
| 最大吊索张力 | 122.78 N |
| 最大张力变化率 | 415.28 N/s |
| 重绷事件数 | 0 |
| UAV 推力峰值占比 | 0.3460 |
| 任务完成 | 是 |

## 控制架构简述

系统采用“两层控制”：

1. **集中式虚拟结构协同层**
   - 以载荷参考轨迹作为虚拟领导者；
   - 根据载荷质心误差、速度误差、航向误差和航向角速度生成编队中心修正；
   - 为每架 UAV 分配位置、速度和航向设定值。

2. **单机自稳控制层**
   - 每架 UAV 独立执行位置-速度-姿态-角速度串级控制；
   - 根据吊索反力进行前馈补偿；
   - 对张力前馈进行一阶滤波和变化率限制；
   - 对速度、加速度、倾角、推力和力矩进行安全限幅。

因此，当前实现更准确地说是 **集中式协同规划 + 单机局部自稳控制**，不是严格分布式一致性控制，也不是主从机控制。

## 目录结构

```text
configs/    场景配置和参数协议
matlab/     MATLAB 主求解器、控制器、可视化、导出和 App 入口
python/     Python 镜像求解器与回归测试
docs/       配置协议、运行说明和 App 使用说明
outputs/    仿真输出、论文图表和 Word 草稿
```

## 快速开始

在 MATLAB 中运行主线演示：

```matlab
cd('E:\阮景\科研\大创\多机协同吊运理论与应用\大疆FC200四机编队协同');
addpath(genpath(fullfile(pwd, 'matlab')));
run('matlab/run_dual_screen_demo.m');
```

运行单次仿真：

```matlab
addpath(genpath(fullfile(pwd, 'matlab')));
result = fc_run_simulation( ...
    fullfile('configs','scenarios','dual_screen_rigid_transport.json'), ...
    fullfile('outputs','dual_screen_rigid_transport_optimized') ...
);
result.metrics
```

运行 MATLAB 测试：

```matlab
results = runtests('matlab/tests');
assert(all([results.Passed]));
```

运行 Python 回归测试：

```powershell
$env:PYTHONPATH = 'python'
& "C:\Users\26410\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe" `
  -m unittest discover -s python\tests -v
```

## 论文与展示材料

当前仓库已包含面向论文写作的初步材料：

- 方法部分：系统构型、吊索-载荷耦合模型、动态可行轨迹、有限带宽协同控制、张力尖峰与软姿态约束处理。
- 实验部分：仿真参数、任务完成性、跟踪误差、姿态响应、张力与推力指标、阶段性现象分析和局限性。
- 图表导出：中文/英文 summary 图和英文 GIF 动画。

这些材料适合作为 IEEE/SCI 论文初稿的基础，但仍需要后续补充完整引言、相关工作、对比实验、消融实验、结论和参考文献。

## 真实性边界

FC200 官方飞控、ESC、电机/桨叶气动、吊挂传感器、真实风场和闭源控制律参数不可得。因此，`fc200_hypothesis` 仅为科研假设参数组，不能宣称为 DJI 官方模型或实机等效结果。

所有已归档曲线和指标均来自仿真状态或控制器内部诊断；可视化优化只改变展示方式，不改变实验数据、不加入隐藏外力、不注入用于美化曲线的随机扰动。
