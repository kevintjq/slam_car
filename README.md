# slam_car

ROS 2 差速小车建图与自主导航项目，仓库包含底盘串口控制节点、Nav2 配置，以及 Cartographer 相关配置和辅助节点。硬件驱动和部分定位组件以外部 ROS 包形式使用，需按实际设备另行安装。

## 仓库内容

- `control_car/src/`：差速底盘控制 ROS 2 包，通过串口接收 `/cmd_vel` 并发送底盘协议命令。
- `my_ugv_slam/src/fishbot_navigation2/`：Nav2 参数、启动文件、URDF 和示例地图。
- `my_ugv_slam/src/fishbot_cartographer/`：Cartographer 配置、启动文件和辅助节点。
- `my_ugv_slam/src/conductor-ros2/`：独立的 ROS 2 conductor 包；是否参与当前小车启动流程需结合实际部署确认。

## 环境与依赖

项目面向 ROS 2。仓库没有锁定 ROS 发行版或提供容器环境，因此请使用与目标设备上已安装的 ROS 2、Nav2、Cartographer 和传感器驱动兼容的发行版。

除 ROS 2 基础组件外，启动文件还引用了外部包，包括 `nav2_bringup`、`fast_lio` 和 `livox_ros_driver2`。具体驱动及其硬件配置不包含在本仓库中；请根据传感器型号、驱动版本和设备网络配置单独安装并验证。构建依赖可在 ROS 环境加载后通过 `rosdep` 检查：

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd <repository-root>
rosdep install --from-paths my_ugv_slam/src control_car/src --ignore-src -r -y
```

如果本机 ROS 发行版或第三方驱动不满足要求，以上命令不能替代对应驱动的安装与配置。

## 构建

在仓库根目录执行：

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install --base-paths my_ugv_slam/src control_car/src
source install/setup.bash
```

如只需构建部分包，可使用 `--packages-select <包名>`。首次构建前请先确认所有外部依赖均已安装。

## 启动

### Nav2 与传感器启动组合

```bash
ros2 launch fishbot_navigation2 fishbot_navigation2.launch.py
```

该启动文件会引用 Livox MID360 驱动包和 `fast_lio` 的 mapping 启动文件，并启动 Nav2 与 RViz。请先确认这些外部包、传感器连接和对应参数已配置。启动参数可用下列命令查看：

```bash
ros2 launch fishbot_navigation2 fishbot_navigation2.launch.py --show-args
```

### 底盘串口控制

```bash
ros2 launch control_car control_car.launch.py
```

默认串口为 `/dev/ttyUSB_A`，可覆盖设备路径：

```bash
ros2 launch control_car control_car.launch.py serial_port:=/dev/ttyUSB1
```

请先核对串口设备名、权限、波特率和底盘实际通信协议。导航与底盘控制都使用 `/cmd_vel`，启动多个底盘控制节点前应确认没有重复订阅并向硬件发送命令。

### Cartographer 独立启动文件

仓库另提供：

```bash
ros2 launch fishbot_cartographer cartographer.launch.py
```

此启动文件依赖其 launch 中声明的外部雷达和里程计包。当前 `fishbot_navigation2.launch.py` 中 Cartographer 节点被注释，因此不要将其描述为该组合启动文件默认启用的 SLAM 后端。

## 地图与配置

Nav2 默认地图配置位于 `my_ugv_slam/src/fishbot_navigation2/maps/map.yaml`，引用同目录的 `map.pgm`。启动时可通过 `map:=/absolute/path/to/map.yaml` 指定其他地图。`map1.pgm` 和 `map2.pgm` 目前没有被默认 YAML 引用。

运行前请核对 Nav2 参数中的话题名、坐标系、机器人外形和速度限制，并确保雷达、里程计、TF 与实际硬件一致。URDF 和参数是示例配置，不保证适用于其他底盘或传感器安装方式。

## 许可证与贡献

本仓库包含多个 ROS 2 包和可能来自上游项目的组件。各组件的许可声明应以其目录内的许可证及源文件声明为准；修改或再分发第三方组件前，请保留并遵守适用的版权和许可证要求。项目自身的许可范围尚未统一声明。提交问题时，请附 ROS 发行版、硬件/驱动版本、启动命令和关键日志。