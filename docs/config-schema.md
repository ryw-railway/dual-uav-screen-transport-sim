# 场景配置协议

所有正式场景使用 JSON 描述，位于 `configs/scenarios/`。

## 顶层字段

- `meta`：场景名称、描述、预设族和随机种子。
- `vehicle`：无人机预设、数量、动力学、可视化尺度和安全约束。
- `payload`：载荷质量、箱体尺寸、惯量、质心和挂点。
- `cables`：吊索固定长度、张力上下限、刚度和阻尼。
- `formation`：编队参考点。
- `controller`：载荷跟踪、无人机跟踪、自稳优先控制、消摆和增益。
- `disturbance`：稳态风、阵风、传感器噪声和通信延迟。
- `faults`：推力降额等故障事件。
- `solver`：起止时间、步长和积分器。
- `reference`：期望轨迹类型、航点、航向、质量惯性规划和任务层限幅。
- `scene`：障碍物/狭缝等可视化和安全评估元素。
- `outputs`：导出和显示选项。

## `vehicle`

- `preset`：`fc30_public`、`fc100_public` 或 `fc200_hypothesis`。
- `count`：当前固定为 `4`。
- `mass_kg`、`inertia_kgm2`、`max_total_thrust_n`、`max_body_torque_nm`、`actuator_time_constant_s`、`drag_coeff_linear` 可由预设补齐。
- `visual.radius_m`：无人机可视化外廓半径。App 和 GIF 使用同一套尺度，并限制在安全间距内。
- `dynamics.max_tilt_rad`：最大倾角。FC200 100kg 场景默认 `0.34906585 rad`，即 `20°`。
- `dynamics.max_body_rate_rads`、`max_velocity_mps`、`max_accel_mps2`：自稳控制和任务层限幅。
- `dynamics.min_uav_separation_m`、`min_payload_clearance_m`：无人机间、无人机与载荷之间的安全距离。

## `payload`

- `mass_kg`：载荷质量。FC200 默认箱体场景使用 `100 kg`，保持在 200kg 以内。
- `shape`：可选；`"box"` 表示按长方体箱体渲染。
- `size_m`：当 `shape = "box"` 时使用，格式为 `[length, width, height]`。
- `inertia_kgm2`：载荷刚体转动惯量。未配置时按均匀长方体或挂点外廓估算。
- `center_of_mass_body_m`：载荷质心在载荷体坐标系中的位置，默认 `[0,0,0]`。
- `angular_damping`：载荷刚体角速度阻尼，可为标量或 `[roll,pitch,yaw]`。
- `attach_points_body_m`：每架无人机对应一个载荷体坐标系挂点，必须为 `4x3` 且不重复。FC200 100kg 箱体场景使用上表面四角：`[0.8,0.6,0.4]`、`[0.8,-0.6,0.4]`、`[-0.8,0.6,0.4]`、`[-0.8,-0.6,0.4]`。

## `cables`

- `length_m`：吊索固定长度。求解器会约束无人机到对应载荷挂点的距离不超过该长度。
- `min_tension_n`：吊索张紧后的最小预张力。
- `max_tension_n`：张力上限。
- `damping_gain`：张力阻尼系数。
- `stiffness_npm`：可选；吊索集中参数刚度。

注意：吊索物理模型不允许拉长。视觉层的柔性曲线只表现下垂，不代表端点距离超过 `length_m`。

## `controller`

- `vehicle_tracking = "px4_self_stabilized_load_transport"`：自稳优先吊运模式。
- `vehicle_tracking = "px4_pid_like"`：PX4 风格位置-速度-姿态-角速度串级 PID。
- `self_stabilize_enabled`：未配置时默认 `true`。
- `mode_priority`：建议为 `["emergency_hold","self_stabilized_hold","position_hold","load_transport"]`。
- `gains.load_position_lead_gain`、`load_velocity_follow_gain`：载荷吊运任务层前馈/跟随增益。
- `gains.vehicle_velocity_kp`、`vehicle_velocity_ki`、`vehicle_integral_limit`：速度环和积分限幅。

自稳优先模式中，任务层只发布 `position_sp`、`velocity_sp`、`yaw_sp` 和吊运目标；控制器内部统一做速度、加速度、倾角、推力、角速度、积分和安全间距限幅。

## `reference`

- `profile`：例如 `s_curve_transport`。
- `waypoints`：载荷质心的期望航点。
- `max_speed_mps`：可选；期望轨迹最大速度。
- `max_accel_mps2`：可选；期望轨迹最大加速度。
- `max_jerk_mps3`：可选；期望轨迹最大加加速度，用于重载转向平滑。
- `corner_blend_fraction`：可选；转角邻域速度削减比例，用于降低转弯过冲。
- `planning_mode = "mass_inertia_conservative"`：按载荷质量、惯量、推力裕度和倾角限制自动降低速度/加速度。
- `payload_mass_speed_scale_enabled`：默认可开启质量降额。
- `turn_speed_scale`：转角处速度缩放，越小转弯越保守。

文档和 UI 使用“期望轨迹”描述系统理想目标。旧字段名 `referencePosition` 继续保留为兼容别名。

## `solver` 终止条件

- `stop_condition = "fixed_time"`：按 `t_end_s` 结束，兼容旧场景。
- `stop_condition = "payload_settled_at_final"`：期望轨迹完成后继续计算，直到载荷质心到达终点并稳定，或达到 `max_t_end_s`。
- `max_t_end_s`：自动延长仿真的最大结束时间。
- `terminal_position_tolerance_m`：终点位置误差阈值。
- `terminal_speed_tolerance_mps`：终点速度阈值。
- `terminal_attitude_tolerance_rad`：终点载荷姿态/摆动阈值。
- `terminal_hold_s`：连续满足阈值的保持时间。

## `outputs`

- `export_animation`：是否导出 GIF。
- `export_results`：是否导出 CSV、MAT、JSON、PNG。
- `recent_trail_duration_s`：过去 N 秒延时轨迹窗口，默认 `2.0`，只影响显示。

## 结果结构

MATLAB 本地求解结果常用字段：

- `time`
- `payloadPosition`：载荷质心真实位置。
- `payloadCenterOfMassPosition`：质心位置别名，等同于 `payloadPosition`。
- `payloadEulerRad`
- `payloadBodyRateRadS`
- `desiredPosition`：期望轨迹。
- `referencePosition`：兼容别名，等同于 `desiredPosition`。
- `swingAngleRad`：兼容诊断，由载荷姿态或吊索几何派生。
- `tensions`
- `vehiclePosition` / `uavPosition`
- `vehicleVelocity` / `uavVelocity`
- `vehicleEulerRad` / `uavEulerRad`
- `vehicleBodyRateRadS` / `uavBodyRateRadS`
- `uavPositionSetpoint`
- `uavVelocitySetpoint`
- `uavAttitudeSetpoint`
- `uavRateSetpoint`
- `uavControlMode`
- `uavSelfStabilizeActive`
- `uavSafetyLimited`
- `uavEmergencyHoldActive`
- `sceneObstacles`
- `recentTrailDurationS`
- `referenceCompleteTimeS`
- `terminalSettled`
- `terminalSettleTimeS`
- `terminalReason`
- `metrics`

旧 `vehicle*` 字段保留兼容历史脚本；新代码建议优先读取 `uav*` 字段。

## 常用指标

- `final_altitude_m`
- `final_payload_tracking_error_m`
- `max_swing_deg`
- `rms_swing_deg`
- `peak_vehicle_thrust_ratio`
- `mean_vehicle_thrust_ratio`
- `vehicle_saturation_duration_s`
- `tension_min_n`
- `tension_max_n`
- `tension_violation_count`
- `max_uav_attitude_error_deg`
- `max_uav_body_rate_rads`
- `uav_thrust_command_rate_nps`
- `uav_thrust_saturation_ratio`
- `uav_safety_limited_ratio`
- `uav_emergency_hold_ratio`
- `min_uav_separation_m`
- `min_uav_payload_clearance_m`
- `cable_tension_saturation_duration_s`
- `min_obstacle_clearance_m`

## 导出文件

一次完整导出通常包含：

- `timeseries.csv`
- `timeseries.mat`
- `metrics.json`
- `run_manifest.json`
- `figures/summary.png`
- `animation.gif`
