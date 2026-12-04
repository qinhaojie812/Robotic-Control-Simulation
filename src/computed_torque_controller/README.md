# computed_torque_controller

ROS 2 Jazzy / Gazebo Sim 的七轴 Franka FR3 关节空间计算力矩控制器。Pinocchio 直接解析 Gazebo 与
控制器管理器使用的 URDF。默认模型为固定基座、无夹爪的 FR3，TCP 取 `fr3_link8`。

## 控制律与底层重力语义

CTC 模式计算：

```text
a = ddq_d + Kp (q_d - q) + Kd (dq_d - dq)
tau_total = M(q) a + c(q,dq) + g(q) + tau_friction
```

当前工程的 `FrankaGazeboHardwareInterface` 在 `write()` 后自动叠加 `g(q)`。因此控制器记录完整的
`tau_total`，限幅也作用于完整总力矩，但实际 effort 命令为 `tau_total_limited - g(q)`。配置项
`hardware_adds_gravity` 必须与底层保持一致；本包启动文件固定对应 `true`。

对照模式：

- `pd`：总需求仅为关节 PD；下发时减去底层将添加的重力，因此仿真中的最终总力矩仍是纯 PD。
- `pd_g`：PD 加重力。
- `inverse_dynamics_ff`：`M(q) ddq_d + c(q,dq) + g(q) + friction` 加普通力矩域 PD。
- `ctc`：完整计算力矩控制；`ctc_kp`/`ctc_kd` 的单位分别是 `s^-2`、`s^-1`。

前三种模式的 `torque_kp`/`torque_kd` 单位为 `Nm/rad`、`Nm·s/rad`。
可选摩擦补偿为黏性项加平滑库仑项，默认关闭，仅在后两种完整动力学模式中使用。

## 安装与启动

首次使用时在[工作区根目录](../../README.md#首次初始化-fr3-仿真)执行
`BUILD_TYPE=Release ./setup.sh --ctc-only`。已有工作区可运行
`./setup.sh --ctc-only --check` 检查本地源码版本与系统依赖。

从同一工作区根目录加载 ROS 2 和本工作区，再启动仿真：

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 launch computed_torque_controller sim.launch.py mode:=ctc rviz:=false
```

无窗口 smoke test 可用：

```bash
ros2 launch computed_torque_controller sim.launch.py \
  mode:=ctc rviz:=false gz_args:="-r -s empty.sdf"
```

控制器配置时校验 Gazebo 后端与重力补偿模式。轨迹从激活后的首个实测关节位置出发，默认以七次
多项式（`trajectory_profile: septic`）移动 6 秒，之后保持末端位置。速度、加速度和加加速度
在首尾均为零，使惯性前馈力矩在接入保持段时平缓收尾。保持姿态仍可能需要非零反馈力矩。
可用 `config:=/绝对路径/参数.yaml` 传入配置副本，调整曲线类型、偏移、时间、限幅、增益和往返选项。
`trajectory_profile: quintic` 可复现旧版五次参考。相同位移和时长下，七次曲线的理论峰值速度为五次的
`7/6`，将七次轨迹时长从 6 秒增至 7 秒即可对齐旧曲线的峰值速度。
终点按 URDF 与配置的交集限位裁剪，配置阶段按所选曲线检查峰值速度。限幅和变化率限幅作用于
重力叠加后的模型估算总力矩，首周期从当前模型重力维持力矩开始。

默认将七轴 URDF 的静摩擦在启动时设为 0 Nm，保留原有黏性阻尼和惯性参数。该设置用于让小幅、
低加速度轨迹可用于刚体动力学对照。使用 `joint_friction:=original` 保留 FR3 原始模型的静摩擦，
或输入非负 Nm 值做敏感性测试。两种设置均不改上游 xacro。

暂停时轨迹时钟随仿真停止。控制器在收到倒退时间、大间隔或位置突跳时重新采样起点。
当前锁定版 `gz_ros2_control` 会在时钟倒退时停止调用控制器，直到时间追上重置前的更新点。
整场重置请结束并重新启动本 launch，重新运行一轮对照时也从独立启动开始。

## 数据

统一调试 topic 为 `/computed_torque_controller/debug`，消息时间戳来自仿真时间。默认 100 Hz，
`debug_publish_rate` 可设为 1000 Hz 尝试逐周期记录，实际速率受 1 kHz 控制周期、非阻塞发布器和
DDS 负载限制，可能丢样。实际加速度是低通滤波后的速度差分估计。`tau_measured` 来自 Gazebo 的
关节传递力矩投影，外力为 Franka Gazebo 根据残差估计的 TCP 坐标系六维力。可用性由消息标志表示，
不可用值用 NaN 表示。`tau_total_applied_estimated` 由已写入的 effort 加预测的后端重力得到。

记录、回放和分析：
录制：在终端 A 运行 record_debug.sh ctc_bags/fr3_ctc，再在终端 B 启动 Gazebo。录制程序会等待仿真时钟，并把 Debug 数据、关节状态、时钟和坐标变换保存到 ctc_bags/fr3_ctc/。跑完后在终端 A 按 Ctrl+C，让录包正常收尾。每次录制用一个新目录名。
回放：`replay_debug.sh ctc_bags/fr3_ctc` 会把录包中的消息重新发布出来。这样可以在不启动 Gazebo 的情况下，用 PlotJuggler 重看曲线，或用 RViz 的轨迹可视化节点重看 TCP 路径。回放不会重新计算控制力矩或驱动机械臂。回放前先停止同一 ROS 域里的实时仿真，以免两路数据混在一起。
分析：`analyze_bag.py` 直接读取录包，无需先回放。你的命令会在 ctc_analysis/fr3_ctc/ 下生成 summary.json（误差和力矩统计）、`samples.csv`（采样数据）和 tracking.png（跟踪曲线）。

```bash
ros2 run computed_torque_controller record_debug.sh ctc_bags/fr3_ctc
ros2 run computed_torque_controller replay_debug.sh ctc_bags/fr3_ctc
ros2 run computed_torque_controller analyze_bag.py ctc_bags/fr3_ctc --output ctc_analysis/fr3_ctc
```

录制可在启动仿真前执行，以覆盖动作起点。回放使用 bag 内的原始 `/clock`，请先结束同一 ROS 域的
实时仿真。分析输出 `summary.json`、`samples.csv` 和 `tracking.png`，包含每关节 RMSE、峰值误差、
峰值力矩、TCP 误差、计算耗时和限幅计数。

安装可选的 `ros-jazzy-plotjuggler-ros` 后，可通过 ROS 2 插件实时订阅 Debug。离线时先导入
`samples.csv` 并选择 `time_sec` 为时间列，再加载 [PlotJuggler 布局](config/plotjuggler_csv.xml)，
即可查看关节误差、关节 4 跟踪、七轴力矩、TCP 误差和控制耗时。
如需三维轨迹，启动时传入 `rviz:=true`，青色与橙色分别表示实际与期望 TCP 路径。

### 在 RViz 中查看录包

结束实时仿真后，在三个终端分别加载 Jazzy 和当前工作区环境。先保持轨迹转换节点与 RViz 运行，
最后从工程根目录播放。使用 `--loop` 可循环查看：

```bash
# 终端 A：将录包的 Debug 消息转换为 RViz 轨迹标记
ros2 run computed_torque_controller trajectory_visualizer.py \
  --ros-args -p use_sim_time:=true -p max_points:=3000

# 终端 B：打开 RViz
ros2 run rviz2 rviz2 \
  -d "$(ros2 pkg prefix --share computed_torque_controller)/rviz/computed_torque.rviz" \
  --ros-args -p use_sim_time:=true

# 终端 C：回放录包
ros2 bag play ctc_bags/fr3_ctc --loop
```

RViz 的固定坐标系为 `world`，`Actual and desired TCP paths` 的 `Topic` 为
`/computed_torque_controller/trajectory_markers`。默认录包不含 `/robot_description`，
仅看轨迹时可取消勾选 `Franka` 模型。

## 本地验证

运行 `colcon test --packages-select computed_torque_controller` 检查两种多项式、端点平滑性和力矩变化率。
早期无窗口 Gazebo 五次轨迹试跑中，七个 effort 命令接口全部占用。暂停时 Debug 停止发布，恢复后继续。
1625 条样本覆盖 0 至 16.24 秒仿真时间，包含 6 秒运动和后续保持。最大单轴 RMSE 为
0.00262 rad（第 7 轴），最大单轴峰值误差为 0.00623 rad（第 7 轴），TCP 峰值误差为 0.158 mm。
该结果仅对应本包的默认模型和轨迹。
