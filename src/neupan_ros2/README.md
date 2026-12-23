如果你指的是让 **Foxglove Studio 连接机器人 ROS 2**，在机器人上另开一个终端运行：

```bash
source /opt/ros/humble/setup.bash
source ~/longtan/longtan_ws/install/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```
然后在 Foxglove Studio 连接 `ws://<机器人IP>:8765`。


先启动底盘驱动和传感器，再在一个终端单独启动 Cartographer 定位：
```bash
cd ~/longtan/longtan_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch longtan_cartographer localization_2d.launch.py \
  use_sim_time:=false \
  start_reloc_bridge:=false
```
该 launch 默认加载 longtan_cartographer 的 default 地图；start_reloc_bridge:=true 可接收 RViz 的 2D Pose Estimate（/initialpose），用于指定初始位姿。启动后保持这个终端运行。

已按确认的接口完成改造，**但尚未在实机或运行中的 Nav2 上验证完整路径闭环**。

- 新增 `nav2_global_path_bridge.py`：每次收到 `/goal_pose`，将目标通过最新 TF 转换到 `map` 并刷新时间戳，再请求 Nav2 的 `/compute_path_to_pose`；成功后将 `map` 路径发布到 `/plan`。
- 实机 launch 将 Nav2 BT Navigator 自身的 topic goal 输入改为 `/nav2/goal_pose`，避免同一个 `/goal_pose` 同时触发 Nav2 控制器和 NeuPAN。`/goal_pose` 仅用于生成全局路径；NeuPAN 速度仍经安全仲裁发布。
- `circle_diff_real.launch.py` 可选启动 Cartographer 定位和 Nav2 主规划栈；Nav2 地图指定为 Cartographer 的 `default.pbstream.yaml`，规划器使用 `GridBased`。
- `robot.yaml` 将融合扫描坐标系设为 `base_link`；禁用收到目标后直接生成引导路径，改由 Nav2 返回路径驱动 NeuPAN。
- NeuPAN 速度改发到 `/cmd_vel_neupan_safe`，并已在 `cmd_vel_arbiter.cpp` 增加独立仲裁源。新目标到达时会先撤销 NeuPAN 使能；有效路径返回后仍需操作员显式重新使能，避免规划失败时沿用旧路径继续驱动。

构建两个改动包已通过；launch 参数检查、桥接节点隔离 ROS 域启动检查也通过。尚未验证真实 `ComputePathToPose` 请求和实机行驶。

**部署前在工作区根目录构建全部改动包：**

```bash
cd ~/longtan/longtan_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  longtan_cmd_mux longtan_nav2_bringup neupan_ros2 --symlink-install
```

然后启动时先保持底盘安全、急停可用：

```bash
source /opt/ros/humble/setup.bash
source /home/aidlux/longtan/longtan_ws/install/setup.bash

ros2 launch neupan_ros2 circle_diff_real.launch.py \
  start_global_planner:=true

```

默认 `auto_enable_after_path=true`：Nav2 成功返回有效全局路径并发布到
`/plan` 后，路径桥会自动发布 `/neupan/enabled=true`。发送新目标时会先
自动禁用 NeuPAN，规划失败时保持禁用。

默认 `disable_other_sources_on_auto_enable=true`：自动使能 NeuPAN 前，路径桥
会同时发布 `/charge_dock/enabled=false`、`/human_follower/enabled=false` 和
`/nav2_human_follower/enabled=false`，避免 `cmd_vel_arbiter` 因多个自治源同时
使能而输出零速。

如需恢复旧行为，可将 launch 参数 `auto_enable_after_path` 设为 `false`，
然后手动使能：

```bash
ros2 topic pub --rate 5 --qos-durability transient_local \
  /neupan/enabled std_msgs/msg/Bool "{data: true}"
```

停止 NeuPAN 可发布同一话题 `"{data: false}"`。

## 相机与激光雷达障碍物融合

实机 launch 会启动 `obstacle_scan_fusion`，将 `/scan` 和
`/aurora_3/points2` 融合为 `/scan_fused`，NeuPAN 从该话题读取障碍物。

融合节点只缓存传感器回调，实际融合由独立定时器执行，默认 20 Hz；
两路传感器订阅和融合定时器使用不同 callback group，并由多线程 executor 执行，
避免点云处理阻塞传感器回调。

相机点云和激光点转换到 `base_link` 后都会做机身自过滤，默认过滤半径
`robot_body_radius=0.225 m`，额外余量 `robot_body_margin=0.02 m`。
只有相机点云继续按 `base_link` 高度过滤（默认 0.10–1.50 m）。
两路数据都限制在 0.10–5.0 m，相机点云每隔一个点抽样一次。
两路数据时间差需不超过 `sync_slop=0.15 s`；超时日志会分别打印
`laser_age` 和 `cloud_age`，便于定位是哪一路传感器停发。
传感器固定外参通过 TF 转换到 `base_link`，再按角度格取最近障碍。

Aurora 3 相机驱动需单独启动，并确保与机器人 ROS 图处于同一 DDS 配置：

```bash
./launch_aurora3.sh
/home/aidlux/launch_aurora3.sh
```

`launch_aurora3.sh` 使用 ROS domain 15 和机器人 CycloneDDS 配置；
`circle_diff_real.launch.py` 也会设置相同环境。启动融合后检查：

```bash
ros2 topic info /aurora_3/points2
ros2 topic echo --once /aurora_3/points2 --field header.frame_id
ros2 topic echo --once /scan_fused --field header.frame_id
ros2 topic hz /scan_fused
```

launch 默认发布完整相机 TF 链：

- `base_footprint → rgbd_camera_link_3`：安装外参，平移
  `(0.060, 0.062, 0.848) m`，四元数 `(-0.024, 0.012, -0.032, 0.999)`。
- `rgbd_camera_link_3 → depth_camera_link_3`：四元数
  `(-0.5, 0.5, -0.5, 0.5)`。
- `depth_camera_link_3 → rgb_camera_link_3`：平移
  `(-0.010, 0.00034, 0.00040) m`，四元数
  `(-0.000925, 0.000438, -0.006384, 0.999979)`。

若机器人其他节点已发布这些 TF，可用 `publish_aurora_static_tf:=false`
关闭本 launch 中的相机静态 TF。点云 frame `depth_camera_link_3` 可经此链连接到
`base_link`。
点云或融合扫描超时后，NeuPAN 会发布零速度。

---

## 当前版本说明与外部接口

### 版本状态

当前版本面向 `circle_diff_real` 差速实机，已满足实机导航需求。核心能力：

- **局部避障与绕障**：NeuPAN 基于 `/scan_fused` 障碍点云和 Nav2 全局路径做局部 MPC 规划，可主动偏离全局路径绕开障碍；参数经多轮实机调优，兼顾绕障能力、转向平稳性与终点收敛。
- **全局路径闭环**：`/goal_pose` 触发 Nav2 `/compute_path_to_pose` 规划一次全局路径；NeuPAN 采用 `refresh_initial_path=true`，重规划后的新 `/plan` 会被采纳并重置规划状态。
- **停滞自动重规划**：稀疏建图下全局路径可能不可通行，局部规划又无解时，看门狗检测停滞并重发目标触发全局重规划。
- **到达判定**：NeuPAN 到达终点时发布 latched 的 `/neupan/arrive`，看门狗据此停止检测，避免误报。

### 节点与可执行入口

`circle_diff_real.launch.py` 启动的主要节点（`setup.py` 的 `console_scripts`）：

| 可执行文件 | 节点名 | 职责 |
|---|---|---|
| `neupan_node` | `neupan_node` | NeuPAN 局部规划、速度命令与诊断记录 |
| `nav2_global_path_bridge` | `nav2_global_path_bridge` | `/goal_pose` → Nav2 `/compute_path_to_pose` → `/plan`，并管理使能与仲裁源互斥 |
| `obstacle_scan_fusion` | `obstacle_scan_fusion` | 融合 `/scan` 与 `/aurora_3/points2` 为 `/scan_fused` |
| `stall_replan_watchdog` | `stall_replan_watchdog` | 停滞检测、重发 `/goal_pose` 触发全局重规划 |

可选拉起：`longtan_cartographer/localization_2d.launch.py`（`start_localization`）、`global_planner_only.launch.py`（`start_global_planner`，仅 map_server / costmap_filter_info_server / planner_server）、`rviz2`（`use_rviz`）。

### 话题接口（实机 launch 生效值）

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| 订阅 | `/goal_pose` | `geometry_msgs/PoseStamped` | 导航目标；同时被路径桥与看门狗订阅 |
| 订阅 | `/plan` | `nav_msgs/Path` | Nav2 全局路径，驱动 NeuPAN 初始路径 |
| 订阅 | `/scan_fused` | `sensor_msgs/LaserScan` | 融合障碍点云（BEST_EFFORT） |
| 订阅 | `/odom` | `nav_msgs/Odometry` | 看门狗与诊断记录位移/角速度 |
| 发布 | `/cmd_vel_neupan_safe` | `geometry_msgs/Twist` | NeuPAN 速度命令，送入底盘仲裁器 |
| 发布 | `/neupan_plan` | `nav_msgs/Path` | 优化后预测轨迹 |
| 发布 | `/neupan_ref_state` | `nav_msgs/Path` | 参考状态序列 |
| 发布 | `/neupan_initial_path` | `nav_msgs/Path` | 初始引导路径 |
| 发布 | `/neupan/arrive` | `std_msgs/Bool` | latched，到达终点时 true，供看门狗与外部消费者 |
| 发布 | `/plan` | `nav_msgs/Path` | 路径桥发布的 Nav2 全局路径 |
| 发布 | `/neupan/enabled` | `std_msgs/Bool` | latched，NeuPAN 使能状态 |
| 发布 | `/charge_dock/enabled`、`/human_follower/enabled`、`/nav2_human_follower/enabled` | `std_msgs/Bool` | 自动使能 NeuPAN 前互斥关闭其他自治源 |
| 发布 | `/scan_fused` | `sensor_msgs/LaserScan` | 融合节点输出（20 Hz） |

动作客户端：`/compute_path_to_pose`（`nav2_msgs/action/ComputePathToPose`，`planner_id=GridBased`）。

可视化话题（`enable_neupan_visualization=true` 时）：`/dune_point_markers`、`/nrmp_point_markers`、`/robot_marker`。

速度仲裁链路：`/cmd_vel_neupan_safe` → `longtan_cmd_mux` 仲裁器 → `/cmd_vel` → 底盘；诊断还监听 `/cmd_vel_raw`（仲裁输入）与 `/cmd_vel`（底盘命令）。

### launch 参数（`circle_diff_real.launch.py`）

| 参数 | 默认值 | 说明 |
|---|---|---|
| `use_rviz` | `false` | 启动 RViz2 |
| `start_localization` | `false` | 启动 Cartographer 定位 |
| `start_global_planner` | `false` | 启动最小 Nav2 全局规划栈 |
| `enable_stall_watchdog` | `true` | 启用停滞重规划看门狗 |
| `enable_neupan_diagnostics` | `false` | 启用诊断 CSV 记录 |
| `neupan_diagnostics_path` | `/tmp/neupan_yaw_diag.csv` | 诊断 CSV 输出路径 |
| `enable_neupan_visualization` | `false` | 发布 RViz 标记（耗 CPU） |
| `enable_neupan_cpu_affinity` | `true` | 将 `neupan_node` 绑定到 `neupan_cpu_core` |
| `neupan_cpu_core` | `7` | CPU 核（实机 7 为大核） |
| `publish_aurora_static_tf` | `true` | 发布相机静态 TF 链 |

launch 通过 `additional_env` 设置 `NEUPAN_DIAGNOSTICS`、`NEUPAN_DIAGNOSTICS_PATH`、`NEUPAN_CPU_CORE`、`NEUPAN_CPU_AFFINITY` 及单线程 BLAS 环境变量；shell 中直接设 `NEUPAN_DIAGNOSTICS=1` 会被 launch 默认值覆盖，应使用 `enable_neupan_diagnostics:=true`。

### 关键配置参数

`config/robots/circle_diff_real/planner.yaml`（实机生效值）：

| 分组 | 参数 | 值 |
|---|---|---|
| MPC | `receding` / `step_time` / `ref_speed` | 12 / 0.25 / 0.35（预测时域约 1.05 m） |
| 机器人 | `max_speed` / `max_acce` | `[0.40, 0.80]` / `[0.40, 1.00]` |
| 到达 | `arrive_threshold` / `arrive_index_threshold` | 0.45 / 3 |
| PAN | `iter_num` / `dune_max_num` / `nrmp_max_num` | 2 / 200 / 10 |
| PAN | `dune_checkpoint` | `models/dune_model_5000.pth`（16 顶点圆形 footprint） |
| adjust | `q_s` / `p_u` / `eta` | 0.15 / 1.0 / 10.0 |
| adjust | `d_max` / `d_min` / `ro_obs` | 0.10 / 0.01 / 400 |
| adjust | `r_delta_omega` | 0.06 |
| adjust | `a_omega_max` × `dt_ctrl` | 1.0 × 0.25 = 0.25 rad/s（跨周期角速度硬约束） |

`config/robots/circle_diff_real/robot.yaml`：

- `control_frequency: 20.0`，`direct_mpc_command: true`
- `refresh_initial_path: true`，`goal_generates_initial_path: false`
- `path_resample_spacing: 0.02`，`map_frame: map`，`base_frame/base_link/lidar_frame: base_link`
- `scan_range_min/max: 0.01/5.0`，`scan_timeout: 0.30`
- 命令平滑：`cmd_linear_filter_tau: 0.12`、`cmd_angular_filter_tau: 0.08`、`cmd_angular_deadband: 0.01`、`cmd_angular_accel_safety_factor: 1.5`

`stall_replan_watchdog` 节点参数（launch 内）：`stall_timeout: 4.0`、`progress_radius: 0.10`、`replan_cooldown: 6.0`、`goal_distance_threshold: 0.55`、`max_replans: 4`。

### 外部依赖接口

- **定位**：`longtan_cartographer` 的 `localization_2d.launch.py`，提供 `map → base_link` TF 与 `/odom`；Cartographer 地图 `default.pbstream.yaml`。
- **全局规划**：`longtan_nav2_bringup` 的 `nav2_params.yaml` + `nav2_obstacle_lidar.yaml`，全局代价地图含 `static_layer + obstacle_layer(/scan) + inflation_layer`，`track_unknown_space: true`。
- **传感器**：激光 `/scan`、Aurora 3 相机点云 `/aurora_3/points2`（由 `launch_aurora3.sh` 单独启动，ROS domain 15）。
- **速度仲裁**：`longtan_cmd_mux` 的 `cmd_vel_arbiter`，`/cmd_vel_neupan_safe` 为独立仲裁源；另有 `/neupan/enabled`、`/charge_dock/enabled`、`/human_follower/enabled`、`/nav2_human_follower/enabled` 使能信号。
- **算法核心库**：`neupan` 通过 editable install 映射至 `/home/aidlux/NeuPAN-src/neupan`，不可删除。

### 诊断 CSV 接口

启用 `enable_neupan_diagnostics:=true` 后按周期追加记录，共 30 列：

`time, point_index, yaw_ref, yaw_actual, yaw_error, cross_track_error, dist_to_cur_point, v_raw, omega_raw, omega_cmd, neupan_enabled, dock_enabled, follow_enabled, nav2_follow_enabled, manual_override, cmd_arbiter_linear, cmd_arbiter_angular, cmd_chassis_linear, cmd_chassis_angular, omega_odom, linear_cmd, stop, arrive, min_distance, min_obs_dist_geom, nearest_obs_local_x, nearest_obs_local_y, obstacle_count, path_update_age, solve_time`

其中 `v_raw`/`omega_raw` 为规划器原始输出，`min_distance` 为 DUNE 估计最小距离，`min_obs_dist_geom` 与 `nearest_obs_local_x/y` 为障碍点云到 footprint 的真实几何距离与最近障碍局部坐标，可用于核对障碍输入链路与绕障效果。

### 保留的示例与模板

`config/robots/` 下保留 `_template/`（新增机器人模板）、`README.md`（多机器人配置说明）、`limo/` 与 `simulation/` 两套完整示例（含对应 `launch/*.launch.py`），以及实机 `circle_diff_real/`。`rviz/` 保留 `neupan_sim.rviz`（实机 launch 使用）。