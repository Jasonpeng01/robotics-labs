# 矿山地形仿真

这里有四份 Gazebo Classic 场景、一台以基本几何体描述的差速巡检车和一组独立的 Lite3 仿真脚本。两种机器人使用不同的模型和控制接口。

## 查看地形与巡检车

在安装了 `gazebo_ros` 和 `gazebo_plugins` 的 Ubuntu / ROS 2 Humble 环境中，从本目录运行。请在与真机隔离的仿真域中操作。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
ros2 launch gazebo_ros gazebo.launch.py world:="$PWD/worlds/mine_terrain.world"
```

另开终端，进入同一目录并使用相同环境。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
ros2 run gazebo_ros spawn_entity.py -entity mine_scout -file "$PWD/urdf/mine_scout.urdf" -z 0.4
ros2 topic list
```

在 Gazebo 中检查模型位置和碰撞体。URDF 配置了差速、雷达和 IMU 插件。先查看 `/scan`、`/imu`、`/odom` 等话题是否有数据，再开展仿真实验。

## Lite3 实验脚本

`lite3/` 下的三个脚本是既有 ROS 工作空间的配套源码。启动脚本依赖 `mine_slam_sim` 包中的 `worlds/mine_terrain.world`、`urdf/Lite3_gazebo.urdf` 及对应网格。模型和插件由使用者自行准备。

- `lite3_gait_controller.py` 读取关节状态，并通过 Gazebo 的关节力矩服务执行 PD 控制实验。
- `lite3_gait_publisher.py` 使用轨迹消息，需要对应的轨迹插件。

代码仅供仿真。场景文件已检查 XML 结构，物理稳定性和插件兼容性需要在目标 Gazebo 环境验证。
