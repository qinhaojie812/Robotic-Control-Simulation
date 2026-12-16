# Robotic_Dynamic_Control

Franka ROS 2 力控开发工作区。仓库采用“一个主仓库 + 自研包直接提交 + 第三方源码清单化”的方式管理：

- 主仓库跟踪工作区配置、力控资料和 `src/` 下的自研 ROS 2 包；
- 第三方源码不提交到主仓库，统一由 [`dependencies.repos`](dependencies.repos) 锁定来源和版本；
- [`setup.sh`](setup.sh) 负责导入缺失的第三方源码、通过 rosdep 安装依赖并编译；
- `build/`、`install/`、`log/`、`ctc_bags/`、`ctc_analysis/` 和第三方源码目录均不进入版本控制。

## 力控路线与自研包

当前随工作区提供的自研包是 `computed_torque_controller`。其余条目保留为力控路线图。

| 场景 | 控制路线 | 自研包 |
| --- | --- | --- |
| 直线拖拽（力矩接口） | 任务空间各向异性阻抗；允许方向低刚度、约束方向高刚度 | `franka_linear_drag` |
| 直线拖拽（位置/速度接口） | 外力方向投影 + 一维导纳 + 原生运动环 | `franka_force_control` |
| RCM 拖拽 | 直接力矩柔顺 + RCM 高优先级约束 | `franka_rcm_drag` |
| 零空间拖拽（力矩接口） | 末端位姿保持 + 零空间外力/阻尼控制 | `franka_nullSpace_drag` |
| 零空间拖拽（位置/速度接口） | 零空间外力投影 + 导纳 + 速度接口 | `franka_nullSpace_drag_admit` |
| 关节轨迹跟踪（Gazebo Sim） | 完整动力学计算力矩控制 | `computed_torque_controller` |

路线图和相关资料位于 `resource/`。

## 环境与依赖

已验证环境为 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Sim Harmonic。先安装 ROS 2 Jazzy，再安装初始化工具：

```bash
sudo apt update
sudo apt install git python3-vcstool python3-rosdep python3-colcon-common-extensions python3-yaml
```

[`dependencies.repos`](dependencies.repos) 锁定 Git 源码版本，其中 FR3 模型来自 `franka_description`，
effort 后端来自 `franka_ros2` 的 `franka_gazebo_hardware` 与锁定的 `gz_ros2_control`。
`realtime_tools` 随当前 `franka_ros2` 提交提供，`libfranka/common` 由其父仓库固定。
Pinocchio、Eigen、ROS–Gazebo 桥接、rosbag2 MCAP 和离线分析库由各包的 `package.xml` 交给 rosdep 安装。
PlotJuggler 是可选桌面工具，可另行安装 `ros-jazzy-plotjuggler-ros`。

## 首次初始化 FR3 仿真

在新终端进入项目根目录：

```bash
BUILD_TYPE=Release ./setup.sh --ctc-only
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
```

脚本按清单导入缺失的仓库。已有检出的 HEAD 必须匹配清单，脚本不会自动切换版本或覆盖本地改动。
`--ctc-only` 将 rosdep 安装和编译范围限制在 CTC 的依赖链。首次安装系统依赖时，rosdep 可能请求
`sudo`。脚本默认使用 Jazzy 和 `RelWithDebInfo`，上例显式使用 `Release`。

仅检查已有环境时执行 `./setup.sh --ctc-only --check`。它读取本地版本和现有 rosdep 缓存，
无需重新拉取源码、安装系统包或编译。可用 `./setup.sh --help` 查看参数。

不带 `--ctc-only` 的 `./setup.sh` 仍用于全工作区。该路径包含上游双臂和视觉功能。当前本地环境
的全工作区 rosdep 检查仍需要解决 `zed_wrapper` 和 `franka_mobile_fr3_duo_moveit_config`；
它们不在 FR3 CTC 依赖链内。

## 日常构建和仿真

已完成初始化后，可在同一工作区增量构建、运行单元测试并启动无窗口仿真：

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
colcon build --symlink-install --packages-select computed_torque_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
colcon test --packages-select computed_torque_controller
colcon test-result --test-result-base build/computed_torque_controller --verbose
ros2 launch computed_torque_controller sim.launch.py mode:=ctc rviz:=false gz_args:="-r -s ctc_world.sdf"
```

选择重力补偿 PD 时，运行 `ros2 launch computed_torque_controller sim.launch.py mode:=pd_g`。
启动文件自动加载 [pd_g 独立增益](src/computed_torque_controller/config/pd_g_gains.yaml)，
[调参方法](src/computed_torque_controller/README.md#pd_g-调参)包含增益单位和验证步骤。

在另一个终端加载同一工作区环境，可用 `ros2 control list_hardware_interfaces` 检查七路
`fr3_joint*/effort` 是否已占用。需要覆盖起步阶段时，先在另一终端开始录包，再启动 Gazebo：

```bash
ros2 run computed_torque_controller record_debug.sh ctc_bags/fr3_ctc
# 完成录制并结束仿真后，分析或回放
ros2 run computed_torque_controller analyze_bag.py ctc_bags/fr3_ctc --output ctc_analysis/fr3_ctc
ros2 run computed_torque_controller replay_debug.sh ctc_bags/fr3_ctc
```

控制参数、底层重力语义、静摩擦选项、PlotJuggler/RViz2 和重置限制见
[`computed_torque_controller` 使用说明](src/computed_torque_controller/README.md)。
CTC 的 [Gazebo 世界](src/computed_torque_controller/worlds/ctc_world.sdf) 显式使用
`0 0 -9.81` m/s²，与 Pinocchio 重力补偿一致。
提交时跟踪自研源码、配置和说明，生成结果保存在本地。第三方版本变更通过清单管理，应在重新构建并
验证 Gazebo 后更新对应版本。
