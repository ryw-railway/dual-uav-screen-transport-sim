# AGENTS.md

This file provides guidance to Codex (Codex.ai/code) when working with code in this repository.

## 项目背景

**大创项目**（省级大学生创新训练计划）：多无人机协同吊运理论与应用研究。
本子目录当前主线聚焦 **双四旋翼无人机协同吊挂刚性显示屏** 的 MATLAB 仿真交付；大疆 FC200 四机编队场景保留为后续扩展研究与参数假设对照。

## 架构概览

双栈结构，共用同一套 JSON 场景配置协议：

- **MATLAB** (`matlab/`)：主求解器 + App Designer 交互界面 + 3D 可视化 + GIF/图表导出
- **Python** (`python/fc_sim/`)：镜像求解器，用于批量扫参、回归对照和跨平台验证

```text
configs/scenarios/*.json  ──→  fc_load_scenario / config.load_scenario
                                      │
        ┌─────────────────────────────┼─────────────────────────────┐
        ▼                             ▼                             ▼
   fc_simulate_scenario         fc_run_simulation            python/run_simulation.py
   (MATLAB 本地)                (调度器: 可选 Python 镜像)      (Python 独立)
        │                             │                             │
        ▼                             ▼                             ▼
   fc_export_results             fc_evaluate_metrics           io_utils.write_*
   fc_export_animation           fc_complete_metrics
   fc_plot_results
```

核心数据流：场景 JSON → 期望轨迹生成 → 控制器（载荷层 + 自稳层）→ 张力分配 → 飞行器动力学 → 载荷刚体动力学 → 指标评估 → 导出

## 常用命令

### MATLAB（主平台）

```matlab
% 启动（在项目根目录执行）
addpath(genpath(fullfile(pwd, 'matlab')));
fc = fc_sim_startup();

% 启动 App Designer 交互界面
app = fc_launch_app();

% 运行主线双机显示屏演示
run('matlab/run_dual_screen_demo.m');

% 运行单次仿真
result = fc_run_simulation('configs/scenarios/dual_screen_rigid_transport.json', 'outputs/my_run');

% 运行研究套件（批量场景）
suite = fc_run_research_suite('outputs/research_suite');

% 运行全部测试
results = runtests('matlab/tests');
assert(all([results.Passed]));
```

代码修改后若 App 行为异常，清除缓存：

```matlab
delete(timerfindall);
clear functions;
rehash toolboxcache;
```

### Python（镜像验证 + 批量扫参）

```powershell
# 单次仿真
$env:PYTHONPATH = 'python'
python `
  python\run_simulation.py `
  --config configs\scenarios\hover_lift_fc30.json `
  --output outputs\hover_lift_fc30

# 批量实验
python `
  python\run_batch.py `
  --configs configs\scenarios\hover_lift_fc30.json configs\scenarios\straight_transport_fc30.json `
  --output outputs\batch_run

# 运行 Python 测试
python `
  -m unittest discover -s python\tests -v
```

## 代码约定

- **命名**：所有 MATLAB 函数以 `fc_` 为前缀（如 `fc_load_scenario`、`fc_vehicle_dynamics`）
- **配置驱动**：仿真完全由 `configs/scenarios/*.json` 描述，不硬编码参数；协议详见 [docs/config-schema.md](docs/config-schema.md)
- **不可变输出**：求解器不修改输入 scenario 结构体；结果写入新 struct
- **双字段兼容**：`uav*` 是新字段名（推荐），`vehicle*` 保留兼容旧脚本
- **向量约定**：位置/速度/姿态使用 `[x, y, z]` 行向量，挂点矩阵为 `4×3`
- **物理单位**：全部 SI（m, kg, s, N, rad），角度在 UI 展示时可转为 deg
- **Python fc_sim** 是简化镜像，不追求与 MATLAB 逐位一致，但共享场景格式和指标定义

## 固定测试场景

| 场景文件 | 用途 |
|----------|------|
| `dual_screen_rigid_transport.json` | 双四旋翼刚性显示屏吊运主线演示 |
| `hover_lift_fc30.json` | 四机对称起吊与悬停 |
| `straight_transport_fc30.json` | 直线运输 |
| `turn_transport_fc100.json` | 转弯运输 + 阵风响应 |
| `yaw_spin_transport_fc30.json` | 载荷自旋/航向变化 |
| `slit_passage_fc30.json` | 穿缝 + 障碍物安全间距 |
| `complex_course_fc100.json` | 复杂路径综合演示 |
| `fc200_box_lift_100kg.json` | FC200 假设参数 100kg 箱体吊运（待校准四机扩展研究） |
| `fault_derate_fc200_hypothesis.json` | FC200 推力降额对照 |
| `horizontal_gap_fc30.json` | FC30 水平狭缝穿越，验证上下障碍板形成的低矮通道垂向净距 |

场景通过 `meta.role` 分类（`primary_demo` > `baseline` > `scenario_test` > `fault_study` > `legacy`），`fc_scenario_catalog` 按推荐度+角色排序。研究套件 `fc_run_research_suite` 默认只纳入 `status = current` 且非 `fault_study` 的场景。

## 关键设计决策

- 吊索**不可拉长**（固定长度约束）；视觉柔性曲线仅表现低张力下垂
- 飞行器平动由**姿态旋转后的推力 + 重力 + 阻尼 + 吊索反力**决定，不由期望加速度直接驱动
- `payload_settled_at_final` 终止条件：参考轨迹结束后继续计算，直到载荷在终点稳定
- 期望轨迹对于重载场景使用 `mass_inertia_conservative` 规划模式，自动降速
- 自稳优先控制 (`self_stabilize_enabled`) 默认开启，任务层只发布 setpoint

## 项目配置

- `.claude/settings.json`：GateGuard 已关闭（`ECC_GATEGUARD=off`），未来实例无需额外权限配置

## FC200 关键技术参数速查

| 参数 | 数值 | 参数 | 数值 |
|------|------|------|------|
| 空机重量 | 98.8 kg | 最大载重(单机/四机) | 200/600 kg |
| 最大轴距 | 2699 mm | 满载航程(四电) | 10 km |
| 满载速度 | 20 m/s | 满载悬停(四电) | 7 min |
| 图传距离 | 40 km (O4增强版) | 防护等级 | IP55 |
| 电池 | DB2400, 46Ah, 52.22V | 电机 | 165×24mm, 29KV |
| 桨叶 | 68英寸碳纤维 | PSDK接口 | 双 E-Port 2.0, 3000W |
| 传感器 | 256线激光雷达+毫米波雷达+三目鱼眼 | GNSS | GPS+BDS+GLONASS+Galileo |

## 相关 GitHub 开源项目

| 项目 | 平台 | 用途 |
|------|------|------|
| [IMPACTOR](https://github.com/DuanDengyan11/IMPACTOR_slungLoad_Gaofei) | C++/ROS | 吊挂负载 Hybrid MPC，松紧缆切换，T-RO 2024 |
| [quadrotor-cable-load-mpc](https://github.com/sundharvs/quadrotor-cable-load-mpc) | Python/acados | 单机吊载 NMPC，22维状态 |
| [collaborative_load_lifting](https://github.com/massimilianop/collaborative_load_lifting) | ROS1/Gazebo | 双机协作吊运，URDF模型 |
| [Tether_Grace](https://github.com/Hadi-Hajieghrary/Tether_Grace) | Drake/C++ | 多机吊运容错控制，Lyapunov 证明 |
| [XTDrone](https://github.com/robin-shaun/XTDrone) | ROS1+Gazebo+PX4 | 国内最成熟的多机仿真平台 |
| [XTDrone2](https://gitee.com/mad_world/XTDrone2) | ROS2+GZ+PX4 1.15 | 新一代仿真平台，仍在开发 |
| [Crazyswarm2](https://github.com/IMRCLab/crazyswarm2) | ROS2 | Crazyflie 集群飞控框架 |
| [CrazyChoir](https://github.com/OPT4SMART/crazychoir) | ROS2+Webots | Crazyflie 分布式优化控制 |
| [Aerostack2](https://github.com/aerostack2/aerostack2) | ROS2 | 模块化多机框架，支持 PX4/DJI PSDK |

## 核心学术论文

- **[Y形吊运建模与控制](https://www.mdpi.com/2504-446X/8/3/103)** — 西南交大, Drones 2024. 本项目不采用其 Y 形吊索/中间结点吊具结构；仅借鉴其通用的摆动建模、引导律、局部参考生成和 UDE 鲁棒控制思想。本地 PDF：`drones-08-00103.pdf`
- **[Science Robotics 高速穿缝](https://sihaosun.github.io/ScienceRoboticsCAMLs/)** — TU Delft, Sihao Sun. 多机吊运在线轨迹优化，极限性能演示。本地 PDF：`scirobotics.adu8015.pdf`
- **MIT MSLS Thesis (2024)** — Harvey Merton. PX4+ROS2+Gazebo 户外多机吊运，视觉 PnP 状态估计
- **[多旋翼无人机协同吊挂载荷控制方法](http://hkgcjz.ijournals.cn/hkgcjz/article/abstract/2023206)** — 中原工学院. U-K方程建模 + 串级PID，四机正方形编队
- **[事件触发队形优化](https://opaj.napstic.cn/periodicalArticle/0120240800030239)** — 南航, 2024. 滑模+反步法+Lyapunov, 最小化缆索力总和

## 推荐技术路线

```text
Phase 1: 动力学建模 → MATLAB/Simulink
  ├── 非 Y 型双索/多索几何约束 + 显示屏载荷刚体参数
  └── 牛顿-欧拉 / Udwadia-Kalaba 方程

Phase 2: 控制算法 → Python (原型) / MATLAB
  ├── 串级 PID (基准) → UDE 鲁棒控制 → MPC+负载均衡
  └── 容错控制 (执行器故障 + 缆索断裂应急)

Phase 3: SITL 仿真 → XTDrone 或 Aerostack2
  ├── PX4 + Gazebo → 四机联吊场景
  └── FC200 参数注入 SITL 模型

Phase 4: 缩比实机 → Crazyflie + Crazyswarm2
  ├── 3D打印非 Y 型屏幕挂架 + Lighthouse/OptiTrack 定位
  └── 仿真控制器 → Crazyflie 固件部署
```

## 项目相关文件

**项目根目录：**

| 文件 | 用途 |
|------|------|
| `drones-08-00103.pdf` | Y形吊运 Drones 2024 论文全文 |
| `scirobotics.adu8015.pdf` | Science Robotics 高速穿缝论文全文 |
| `大疆 FlyCart 200 (FC200) 旗舰运载无人机全技术栈与多机协同控制系统深度研究报告.pdf` | FC200 深度技术研究报告 |
| `survey_report/` | LaTeX 文献综述项目（含编译 PDF） |

**上级目录（位于 ../）：**

| 文件 | 用途 |
|------|------|
| `大创【多无人机协同吊运理论与应用研究】中期检查报告.docx` | 中期检查 |
| `大创结题论文【一种"Y"字形的双多旋翼无人机协同吊运方法】.pdf` | 结题论文 |
| `2一种"Y"字形的双多旋翼无人机协同吊运方法.pptx` | Y形吊运方法 |
| `20220301-Crazyflie无人机协同控制实验平台-技术方案.pdf` | Crazyflie 实验平台方案 |
| `大创项目预算表.xlsx` | 项目预算 |

## 真实性边界

本项目是基于公开参数与合理假设的 MATLAB 多四旋翼协同吊运工程仿真平台。FC200 官方飞控、ESC、电机/桨叶气动、吊挂传感器和真实风场参数不可得，因此 `fc200_hypothesis` 为科研假设参数组，非 DJI 官方数据。

## Codex 通用工作准则

### 任务处理顺序

1. 先用一小段话复述当前目标，明确本轮要解决的问题，不把范围扩大到无关重构。
2. 定位最小检查范围，优先读取 `AGENTS.md`、`README.md`、`AI_CONTEXT.md`、`docs/`、报错直接指向的文件、构建脚本、配置文件和入口文件。
3. 根据实际文件、报错、配置和命令输出做证据分析，不凭经验猜测项目结构或文件内容。
4. 修改前简要说明判断的问题位置、准备读取的文件、准备修改的文件和风险范围。
5. 做最小可验证修改，保持项目现有风格，除非必要不改无关文件。
6. 验证后总结根因、修改内容、验证方式，以及如果失败下一步该查什么。

### 上下文管理

- 不要一次性读取整个项目，也不要把长日志、依赖源码、第三方库全部纳入上下文。
- 如果项目很大，先使用或维护项目索引文件：`AGENTS.md`、`README.md`、`AI_CONTEXT.md`、`docs/`。
- 长日志只分析关键部分：执行命令、第一处 error、error 前后上下文、系统环境和已经尝试过的方法。
- 如果上下文不足，明确说明缺少什么文件或信息，再继续定位。
- 避免反复扫描全仓库；优先用 `rg` 针对关键词、入口和报错路径做定向搜索。

### 修改边界

- 不做大重构，优先选择局部、可回退、可验证的修改。
- 不修改 `third_party/`、`external/`、`vendor/`、`build/`、`dist/`、`.git/` 等目录，除非用户明确要求。
- 不删除用户代码，除非已经说明原因并确认它确实无用。
- 不无依据修改配置，不虚构项目结构，不假设文件存在。
- 不在没有验证路径的情况下声称问题已解决。

### 验证要求

完成后给出可直接运行的验证命令。对本项目优先使用：

```matlab
results = runtests('matlab/tests');
assert(all([results.Passed]));
```

```powershell
$env:PYTHONPATH = 'python'
python `
  -m unittest discover -s python\tests -v
```

涉及 MATLAB App、导出、批量仿真或 LaTeX 文献综述时，按被修改模块补充更具体的验证命令。

### 大型工程专项检查

如果后续任务涉及 Unreal、AirSim、ROS、CMake、Python 或 C++，优先检查系统版本、编译命令、`CMakeLists.txt`、`package.xml`、launch 文件、`settings.json`、Unreal Engine 版本、插件路径、环境变量和报错对应源码文件。处理这类问题时必须给出具体文件路径和可执行命令。
