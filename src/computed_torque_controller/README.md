# computed_torque_controller

ROS 2 Jazzy / Gazebo Sim 的七轴 Franka FR3 关节空间计算力矩控制器。Pinocchio 直接解析 Gazebo 与
控制器管理器使用的 URDF。默认模型为固定基座、无夹爪的 FR3，法兰 `fr3_link8` 沿局部 +Z
安装一根 0.30 m 长的圆柱器械，TCP 取尖端 `fr3_instrument_tip`。
器械的默认仿真质量为 0.10 kg，半径为 8 mm，定义于 [器械模型](urdf/instrument.urdf.xacro)。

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

## pd_g 调参

运行 `ros2 launch computed_torque_controller sim.launch.py mode:=pd_g` 时，启动器先加载
`config` 指定的通用参数，再用 [pd_g_gains.yaml](config/pd_g_gains.yaml) 覆盖两组力矩增益。
可用 `pd_g_gains:=/absolute/path/to/gains.yaml` 试验另一组参数。数组按 J1 至 J7 排列。
运行时可用 `ros2 param get /computed_torque_controller torque_kd` 核对生效值。

默认增益按 FR3 同轴器械、1 ms 控制周期、32 s 笛卡尔 S 轨迹整定。
重力补偿后的惯性和速度相关力矩由反馈提供。先降低低惯量 J7 的微分增益，
避免速度反馈在离散控制中反复过度修正。再提高 J1 至 J6 的比例增益减小动态滞后，
按各轴惯量分别调整微分增益。改变负载、轨迹速度或周期后，用相同轨迹逐组对照，
先检查力矩饱和、限速和停止后的振荡，再比较关节峰值误差与 TCP 均方根误差。
器械尖端与 J7 同轴，评估自转精度时应单独检查 J7 角误差。

## 安装与启动

首次使用时在[工作区根目录](../../README.md#首次初始化-fr3-仿真)执行
`BUILD_TYPE=Release ./setup.sh --ctc-only`。已有工作区可运行
`./setup.sh --ctc-only --check` 检查本地源码版本与系统依赖。

从同一工作区根目录加载 ROS 2 和本工作区，再启动仿真：

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 launch computed_torque_controller sim.launch.py mode:=ctc rviz:=true
```

无窗口 smoke test 可用：

```bash
ros2 launch computed_torque_controller sim.launch.py \
  mode:=ctc rviz:=false gz_args:="-r -s ctc_world.sdf"
```

默认加载包内的 [CTC 仿真世界](worlds/ctc_world.sdf)，重力为 `0 0 -9.81` m/s²，
与 Pinocchio 和 Franka Gazebo 硬件层的模型相同。旧启动命令中的裸文件名
`empty.sdf` 在本启动文件中也映射到这个世界。传入其他 SDF 的绝对路径时，使用该世界文件中的重力。

启动时覆盖七轴出生角，默认 J1–J7 为 `[-0.144792, -0.777604, -1.42423, -2.25709, 0.279186, 2.1167, 0.0]` rad。
可传入 `initial_positions:="q1,q2,q3,q4,q5,q6,q7"` 覆盖，需重启仿真生效。

控制器配置时校验 Gazebo 后端与重力补偿模式。默认 `trajectory_shape: cartesian_s`，
器械尖端从激活时的实测起点出发，在 world 的 XY 平面用 42 秒前进 310 mm，Y 方向横摆
±170 mm，保持起始高度与姿态，走完后保持终点。用 `cartesian_s_length` 和
`cartesian_s_amplitude` 配置距离和单侧振幅，单位均为米，`trajectory_duration` 的单位为秒。

S 形由路径参数 `s` 定义为 `x=x0+length*s`、`y=y0+amplitude*sin(2*pi*s)`、
`z=z0`。激活时对路径采样求逆运动学，拟合二阶连续关节样条并检查关节位置、速度和 TCP
拟合误差。控制循环按七次时间曲线（`trajectory_profile: septic`）采样，输出期望关节位置、
速度和加速度。时间曲线首尾的速度、加速度和加加速度为零，使惯性前馈平缓收尾。
S 形模式的 Debug 目标 TCP 为解析曲线位置，跟踪误差包含规划拟合与控制跟踪两部分。

可用 `config:=/绝对路径/参数.yaml` 传入配置副本。设置 `trajectory_shape: joint_offset`
可回到七轴偏移轨迹，配合 `trajectory_profile: quintic` 和 `trajectory_duration: 6.0`
可复现最初的五次参考。旧配置未指定 `trajectory_shape` 时保留关节偏移模式。
总力矩限幅及变化率限幅作用于重力叠加后的模型估算总力矩。另有
`effort_command_rate_limit` 限制 CTC 实际写入 effort 的单拍变化率，默认 0.15 Nm/s，每个正常
控制周期生效；设为 0 可关闭。两种限幅冲突时，总力矩约束优先。激活和轨迹重置仍走原初始化流程。
Debug 的变化率限幅标志合并报告两层限速。保持末端仍可能需要非零反馈力矩。

默认将七轴 URDF 的静摩擦在启动时设为 0 Nm，保留原有黏性阻尼和惯性参数。该设置用于让小幅、
低加速度轨迹可用于刚体动力学对照。使用 `joint_friction:=original` 保留 FR3 原始模型的静摩擦，
或输入非负 Nm 值做敏感性测试。两种设置均不改上游 xacro。

暂停时轨迹时钟随仿真停止。收到倒退时间、大间隔或位置突跳时，关节偏移重新采样起点，
S 形轨迹进入当前位置保持，重新激活时重新规划。
当前锁定版 `gz_ros2_control` 会在时钟倒退时停止调用控制器，直到时间追上重置前的更新点。
整场重置请结束并重新启动本 launch，重新运行一轮对照时也从独立启动开始。

## 数据

统一调试 topic 为 `/computed_torque_controller/debug`，消息时间戳来自仿真时间。默认 100 Hz，
`debug_publish_rate` 可设为 1000 Hz 尝试逐周期记录，实际速率受 1 kHz 控制周期、非阻塞发布器和
DDS 负载限制，可能丢样。实际加速度是低通滤波后的速度差分估计。`tau_measured` 来自 Gazebo 的
关节传递力矩投影，外力为 Franka Gazebo 根据残差估计的 TCP 坐标系六维力。可用性由消息标志表示，
不可用值用 NaN 表示。`tau_total_applied_estimated` 由已写入的 effort 加预测的后端重力得到。

仿真默认自动收集 Debug 数据。首次运动走完并经过配置的保持时间后，会在命令执行目录下
的 `ctc_analysis/run_*` 中生成 `summary.json`、`samples.csv` 和 `tracking.png`。
当前默认在轨迹时钟达到 44 秒时输出一次，之后仿真可继续运行。提前退出或轨迹中途重置时，
不会生成完整轨迹的自动报告。可传 `auto_analyze:=false` 关闭，或用 `analysis_dir:=...` 更改目录。

如需保留可回放的 rosbag2，手动录制流程仍可独立使用：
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

运行 `colcon test --packages-select computed_torque_controller` 检查 S 形几何、关节样条连续性、
两种时间曲线、端点平滑性和力矩变化率。
早期无窗口 Gazebo 五次轨迹试跑中，七个 effort 命令接口全部占用。暂停时 Debug 停止发布，恢复后继续。
1625 条样本覆盖 0 至 16.24 秒仿真时间，包含 6 秒运动和后续保持。最大单轴 RMSE 为
0.00262 rad（第 7 轴），最大单轴峰值误差为 0.00623 rad（第 7 轴），TCP 峰值误差为 0.158 mm。
该结果仅对应本包的默认模型和轨迹。
