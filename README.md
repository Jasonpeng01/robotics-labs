# ROS 2 机器人实验

- [矿山地形与巡检车](mine-sim) · Gazebo 场景、差速车 URDF、Lite3 仿真脚本
- [点云处理与回放](point-cloud) · 体素、ICP、聚类和可视化

## 点云实验

在 NumPy 和 SciPy 中实现点云处理，再用 ROS 2 Humble 和 RViz 查看结果。代码集中在 [point-cloud](point-cloud)。

## 无数据集自测

```bash
python -m pip install -r requirements.txt
cd point-cloud
python -m unittest test_geometry
```

两组小样本检查体素质心、负坐标分箱、ICP 配准误差与旋转矩阵。后续命令均在 `point-cloud` 中运行。

| 实验 | 输入和命令 | 观察结果 |
| --- | --- | --- |
| 滤波和配准 | `python analysis.py ./inputs` | 对比三档体素分辨率，计算近邻距离剔除离群点，再以 SVD 求解刚体变换。输出 `map.npz`、`map_filtered.pcd`、`icp.npz`。 |
| 地面分割和聚类 | `python cluster.py` | 读取当前目录的 `000008.bin`，拟合地面并按距离聚类，对比三档阈值。 |
| RViz 回放 | `python3 view_lab.py aligned` | 加载上一步的结果。可选 `raw`、`filtered`、`before`、`aligned`、`kitti`。 |
| 双海龟轨迹 | 另开一个终端启动 `ros2 run turtlesim turtlesim_node`，再运行 `python3 turtle_lab.py` | 两只海龟绘制五边形并记录轨迹。 |

`inputs` 需要自行提供 `autoware-230531.pcd`（ASCII XYZI）、`source (1).pcd` 和 `target (1).pcd`（同一组点的两种位姿）。KITTI 帧为连续的小端 float32 XYZI。阈值以原实验的米制坐标为准。`check.py` 仅用于核对原实验数据的固定计数。仓库不分发点云和录制数据。
