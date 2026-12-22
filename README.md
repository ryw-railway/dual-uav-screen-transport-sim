# 双 UAV 刚性显示屏协同吊运仿真平台

本仓库用于大创项目“多无人机协同吊运理论与应用研究”的 MATLAB/Python 科研仿真归档。当前主线聚焦 **双四旋翼 UAV 协同吊挂刚性显示屏**：系统从 JSON 场景配置出发，完成起吊、长距离平移、定点自旋、圆弧转弯、回收放置、UAV 降落、动画可视化、指标导出和论文图表生成。

> 当前实现更准确地说是 **集中式虚拟结构协同规划 + 单机局部自稳控制**。载荷参考轨迹作为虚拟领导者，两架 UAV 不是主从机关系，而是并列跟踪虚拟编队中的两个偏置点。

## 关键展示

### 科研展示 GIF

下图展示了双 UAV 吊挂刚性显示屏完成起吊、平移、自旋、圆弧转弯、回收放置与降落的全过程。动画只改变展示方式，不改变仿真状态或实验数据。

<p align="center">
  <img src="outputs/dual_screen_rigid_transport_optimized/animation.gif" alt="Dual-UAV rigid screen transport animation" width="900">
</p>

### 结果总览图

中文总览图：

<p align="center">
  <img src="outputs/dual_screen_rigid_transport_optimized/figures/summary_cn.png" alt="双 UAV 刚性显示屏协同吊运中文结果总览图" width="900">
</p>

英文总览图：

<p align="center">
  <img src="outputs/dual_screen_rigid_transport_optimized/figures/summary_en.png" alt="Dual-UAV rigid screen transport English summary figure" width="900">
</p>

## 当前主线指标

主线场景：

```text
configs/scenarios/dual_screen_rigid_transport.json
```

主线输出：

```text
outputs/dual_screen_rigid_transport_optimized/
```

| 指标 | 数值 | 含义 |
|---|---:|---|
| 最大载荷跟踪误差 | 0.1995 m | 载荷质心相对参考轨迹的最大位置误差 |
| RMS 载荷跟踪误差 | 0.0921 m | 全过程均方根跟踪误差 |
| 最终载荷误差 | 0.0991 m | 终端放置精度 |
| 最大载荷倾角 | 5.7744 deg | 显示屏 roll/pitch 合成倾角峰值 |
| 最大吊索张力 | 122.78 N | 两根吊索中的最大张力 |
| 最大张力变化率 | 415.28 N/s | 张力曲线平滑性指标 |
| 重绷事件数 | 0 | 从近零张力瞬时重绷到高张力的事件数 |
| UAV 推力峰值占比 | 0.3460 | 相对最大推力的峰值占比 |
| 任务完成 | 是 | 起吊、运输、放置和 UAV 降落均完成 |

## 系统动力学建模

### 坐标与吊索几何

载荷质心位置、速度、姿态和角速度分别记为 $p_L, v_L, R_L, \omega_L$。第 $i$ 架 UAV 的位置、速度和姿态记为 $p_i, v_i, R_i$。载荷挂点在载荷本体系中的坐标为 $r_i$，则挂点世界坐标为：

$$p_{a,i}=p_L+R_Lr_i.$$

第 $i$ 根吊索的空间向量、当前长度和方向为：

$$l_i=p_i-p_{a,i},\quad \ell_i=\|l_i\|,\quad q_i=\frac{l_i}{\ell_i}.$$

### 张力-only 吊索模型

吊索只能受拉，不能受压。设吊索名义长度为 $L_0$，伸长量为：

$$\delta_i=\max(\ell_i-L_0,0).$$

张力采用弹簧阻尼形式，并通过连续接合函数 $s(\delta_i)$ 抑制松弛到重绷时的数值尖峰：

$$T_i=\mathrm{clip}_{[0,T_{\max}]}(s(\delta_i)[k\delta_i+c\dot{\delta}_i]).$$

其中 $k$ 为等效刚度，$c$ 为等效阻尼，$T_{\max}$ 为张力上限。该模型保留松弛/绷紧切换的物理现象，但不允许吊索产生压力。

### 载荷刚体动力学

载荷平动方程写为：

$$m_L\dot{v}_L=\sum_i T_iq_i-m_Lge_3-D_vv_L+f_{\mathrm{env}}.$$

载荷转动方程写为：

$$J_L\dot{\omega}_L+\omega_L\times J_L\omega_L=\sum_i r_i\times(T_iq_i)-D_\omega\omega_L+\tau_{\mathrm{soft}}.$$

其中 $m_L$ 和 $J_L$ 分别为载荷质量与转动惯量，$D_v$ 与 $D_\omega$ 为线性和角速度阻尼，$\tau_{\mathrm{soft}}$ 为软姿态约束产生的连续恢复力矩。

### 软姿态约束

为了避免硬夹角导致的“姿态平顶”，姿态约束不直接把角度截断，而是在接近约束边界时施加连续恢复力矩。对 roll/pitch 方向 $j$：

$$\tau_{\mathrm{soft},j}=-k_s(|\theta_j|-\alpha\theta_{\max,j})\mathrm{sgn}(\theta_j)-d_s\dot{\theta}_j,\quad |\theta_j|>\alpha\theta_{\max,j}.$$

这样既保留载荷真实扰动，又避免姿态曲线长时间贴住硬限幅。

## 协同控制律

协同层负责把载荷参考轨迹转换为每架 UAV 的位置、速度和航向设定值。它不直接输出电机推力，而是生成虚拟结构中的 UAV 跟踪点。

设载荷参考位置、速度和航向为 $p_{\mathrm{ref}}, v_{\mathrm{ref}}, \psi_{\mathrm{ref}}$。第 $i$ 架 UAV 在虚拟编队坐标系中的偏置为 $a_i$。协同层生成：

$$p_i^{sp}=p_{\mathrm{ref}}+\Delta p_c+R_z(\psi_f)a_i.$$

$$v_i^{sp}=v_{\mathrm{ref}}+\dot{R}_z(\psi_f)a_i.$$

其中编队中心修正为：

$$\Delta p_c=\mathrm{clip}(K_{pc}(p_{\mathrm{ref}}-p_L)+K_{vc}(v_{\mathrm{ref}}-v_L)).$$

编队航向为：

$$\psi_f=\psi_{\mathrm{ref}}+\mathrm{clip}(k_\psi(\psi_{\mathrm{ref}}-\psi_L)-d_\psi\dot{\psi}_L).$$

作用：

- 让 UAV 编队中心跟随载荷参考轨迹；
- 让编队对载荷质心误差和速度误差产生小幅反馈修正；
- 让编队航向对载荷航向误差和航向角速度产生阻尼；
- 避免 UAV 机械复读参考轨迹，提高载荷闭环收敛性。

当前主线不是严格分布式控制。协同层统一读取载荷状态、两架 UAV 状态和吊索耦合力，再统一生成每架 UAV 的设定点。因此它属于 **集中式虚拟结构控制**，不是主从机控制，也不是只依赖邻居信息的分布式一致性控制。

## 单机控制律

单机层采用类似 PX4 的位置-速度-姿态-角速度串级控制。每架 UAV 只根据自己的设定点、当前状态和对应吊索反力计算推力与力矩。

### 位置与速度环

位置误差先转换为速度设定值：

$$v_i^{cmd}=v_i^{sp}+K_p^p(p_i^{sp}-p_i).$$

速度环生成期望加速度：

$$a_i^{des}=K_p^v(v_i^{cmd}-v_i)+K_i^v\int(v_i^{cmd}-v_i)\,dt+a_{\mathrm{ff}}.$$

### 吊索反力前馈补偿

吊索反力不直接一比一注入 UAV 控制，而是先进行增益缩放、一阶滤波和变化率限制：

$$F_{c,i}^{ff}=\mathrm{rateLimit}(\mathrm{LPF}_{\tau}(G_fF_{c,i})).$$

补偿后的加速度为：

$$a_i^{comp}=a_i^{des}-\frac{F_{c,i}^{ff}}{m_i}.$$

该设计的作用是削弱吊索松弛/重绷时的尖峰传播，避免张力突变直接变成 UAV 的大幅姿态和推力指令。

### 姿态与推力映射

将补偿后的横向加速度变换到航向坐标系，近似映射为期望 roll/pitch：

$$\phi_i^{sp}\approx-\frac{a_{y,b}^{comp}}{g},\quad \theta_i^{sp}\approx\frac{a_{x,b}^{comp}}{g},\quad \psi_i^{sp}=\psi_f.$$

姿态角误差和角速度误差生成力矩：

$$\tau_i=K_R(\eta_i^{sp}-\eta_i)+K_\omega(\omega_i^{sp}-\omega_i).$$

总推力为：

$$T_i=m_i(g+a_{z,i}^{comp}).$$

控制器还会对速度、加速度、倾角、推力和力矩进行限幅，使仿真结果体现有限控制带宽，而不是理想执行器瞬时响应。

## 运行方式

在 MATLAB 中运行主线演示：

```matlab
cd('<repo-root>');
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
python `
  -m unittest discover -s python\tests -v
```

## 目录结构

```text
configs/    场景配置和参数协议
matlab/     MATLAB 主求解器、控制器、可视化、导出和 App 入口
python/     Python 镜像求解器与回归测试
docs/       配置协议、运行说明和 App 使用说明
outputs/    仿真输出、论文图表和 Word 草稿
```

## 论文与展示材料

当前仓库已包含面向论文写作的初步材料：

- `outputs/paper_sections_method_results.docx`：论文第 II/III 部分中文初稿；
- `outputs/paper_sections_method_results_polished.docx`：按论文论证链优化后的 polished 版；
- `outputs/dual_screen_rigid_transport_optimized/figures/summary_cn.png`：中文结果总览图；
- `outputs/dual_screen_rigid_transport_optimized/figures/summary_en.png`：英文结果总览图；
- `outputs/dual_screen_rigid_transport_optimized/animation.gif`：英文科研展示 GIF。

这些材料适合作为 IEEE/SCI 论文初稿基础，但仍需要后续补充完整引言、相关工作、对比实验、消融实验、结论和参考文献。

## 真实性边界

FC200 官方飞控、ESC、电机/桨叶气动、吊挂传感器、真实风场和闭源控制律参数不可得。因此，`fc200_hypothesis` 仅为科研假设参数组，不能宣称为 DJI 官方模型或实机等效结果。

所有已归档曲线和指标均来自仿真状态或控制器内部诊断；可视化优化只改变展示方式，不改变实验数据、不加入隐藏外力、不注入用于美化曲线的随机扰动。

## 参考文献

> 出于论文版权规范，本仓库不直接托管第三方期刊论文 PDF，请通过以下官方 DOI 链接获取原文；自研调研报告 PDF 仍保留在仓库根目录。

1. Sihao Sun, Xuerui Wang, Dario Sanalitro, Antonio Franchi, Marco Tognon, and Javier Alonso-Mora, *"Agile and cooperative aerial manipulation of a cable-suspended load,"* **Science Robotics**, 2025. DOI: [10.1126/scirobotics.adu8015](https://doi.org/10.1126/scirobotics.adu8015)
2. Erquan Wang, Jinyang Sun, Yuanyuan Liang, Boyu Zhou, Fangfei Jiang, and Yang Zhu, *"Modeling, Guidance, and Robust Cooperative Control of Two Quadrotors Carrying a 'Y'-Shaped-Cable-Suspended Payload,"* **Drones**, vol. 8, no. 3, art. 103, 2024. DOI: [10.3390/drones8030103](https://doi.org/10.3390/drones8030103)
