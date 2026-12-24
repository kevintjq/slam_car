<h1 align="center">slam_car</h1>

<p align="center">ROS 2 差速小车建图、定位与自主导航</p>

<p align="center">
  <a href="#快速开始">快速开始</a> ·
  <a href="#功能与包">功能与包</a> ·
  <a href="#运行方式">运行方式</a> ·
  <a href="#接口与配置">接口与配置</a> ·
  <a href="#常见问题">常见问题</a>
</p>

---

`slam_car` 是一个 ROS 2 多包仓库，包含差速底盘串口控制、Nav2 配置、Cartographer 配置和 conductor 组件。将仓库克隆到 ROS 2 工作空间的 `src` 目录后，可从工作空间根目录统一发现和构建仓库内的 ROS 包。

## 快速开始

### 环境

需要已安装并加载 ROS 2 环境，以及 `colcon` 和 `rosdep`。仓库没有固定 ROS 发行版；请使用与目标系统及所安装 ROS 包兼容的发行版。

导航和传感器启动文件会查找 Nav2、Cartographer、FAST-LIO、Livox 等 ROS 包。底盘节点还需要可访问的串口设备。此仓库提供自身代码和配置，不包含传感器驱动、飞控/底盘固件或硬件标定。

### 克隆与构建

以下示例假设工作空间为 `~/ros2_ws`：

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/kevintjq/slam_car.git

cd ~/ros2_ws
source /opt/ros/$ROS_DISTRO/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

构建在工作空间根目录执行，不需要为本仓库单独指定 `--base-paths`。`rosdep` 只会安装已声明且可解析的依赖；对启动文件引用的外部驱动或私有包，请按其各自说明安装。

## 功能与包

| ROS 包 | 内容 |
| --- | --- |
| `control_car` | 订阅 `/cmd_vel`，按差速运动学计算左右轮命令并通过串口发送 |
| `fishbot_navigation2` | Nav2 启动文件、参数、URDF 和示例栅格地图 |
| `fishbot_cartographer` | Cartographer 配置、启动文件和辅助节点 |
| `conductor` | conductor-ros2 组件；保留为独立 ROS 包，随本仓库一起克隆和构建 |

## 运行方式

### 底盘串口控制

```bash
ros2 launch control_car control_car.launch.py
```

默认串口为 `/dev/ttyUSB_A`。按实际设备覆盖串口路径，例如：

```bash
ros2 launch control_car control_car.launch.py serial_port:=/dev/ttyUSB1
```

启动前确认串口权限、波特率和底盘协议设置与硬件一致。

### Nav2、雷达与 FAST-LIO 组合

```bash
ros2 launch fishbot_navigation2 fishbot_navigation2.launch.py
```

该启动文件会引用 `livox_ros_driver2` 的 MID360 启动文件和 `fast_lio` 的 mapping 启动文件，并启动 Nav2 与 RViz。相关驱动、设备连接、话题和 TF 必须先与实际平台匹配。

默认地图配置是 `fishbot_navigation2/maps/map.yaml`，对应同目录下的 `map.pgm`。可通过 launch 参数 `map:=/绝对路径/地图.yaml` 指定其他地图。`map1.pgm` 和 `map2.pgm` 当前不由默认 YAML 引用。

### Cartographer 启动文件

```bash
ros2 launch fishbot_cartographer cartographer.launch.py
```

该启动文件会引用其自身配置中指定的雷达和里程计外部包。注意：`fishbot_navigation2.launch.py` 当前没有启用 Cartographer 节点；两种启动方式不要误认为是同一个默认运行链路。

## 接口与配置

| 接口或配置 | 默认值 / 位置 | 说明 |
| --- | --- | --- |
| 速度输入 | `/cmd_vel` (`geometry_msgs/msg/Twist`) | 底盘控制节点的输入 |
| 控制串口 | `/dev/ttyUSB_A` | 可通过 `serial_port` launch 参数覆盖 |
| 底盘参数 | `control_car/config/car_params.yaml` | 轮距、轮半径、波特率和速度限制 |
| Nav2 参数 | `fishbot_navigation2/param/fishbot_nav2.yaml` | 速度、代价地图、规划器和行为配置 |
| 默认地图 | `fishbot_navigation2/maps/map.yaml` | 地图 YAML 与对应 PGM 图像 |
| Cartographer 参数 | `fishbot_cartographer/config/fishbot_2d.lua` | 2D Cartographer 配置 |
| 机器人模型 | 各包的 `urdf/` 目录 | 示例 URDF，需按真实几何和传感器外参核对 |

请在实车使用前核对机器人底盘尺寸、轮径/轮距、速度边界、激光雷达安装外参、里程计来源、TF 树和地图坐标。仓库内的地图及 URDF 是项目配置资产，不应视为通用标定结果。

## 常见问题

### 克隆后找不到 launch 文件或包

确认已在工作空间根目录构建，并在新终端加载环境：

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 pkg list | grep -E 'control_car|fishbot_navigation2|fishbot_cartographer|conductor'
```

### 启动提示找不到外部包

检查启动文件引用的 Nav2、Cartographer、FAST-LIO 或传感器驱动是否已安装，并确保当前终端 source 了对应工作空间。仓库克隆成功不代表这些外部组件已包含在仓库中。

### 底盘没有响应

确认 `/cmd_vel` 有消息、串口设备路径正确且当前用户有串口访问权限；同时核对控制器波特率和实际底盘协议。不要在未验证硬件参数时直接使用导航速度控制实体车辆。

## 许可证

仓库包含多个 ROS 包和第三方组件，各组件许可范围以对应包内的许可证和源文件声明为准。`conductor` 包保留其随附的 MIT `LICENSE` 及版权声明。本仓库目前没有统一的根目录许可证声明。
