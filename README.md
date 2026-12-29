# 点云实验室 · Robotics Labs

[**在线体验三维点云**](https://jasonpeng01.github.io/robotics-labs/)　·　[配准算法](point-cloud/analysis.py)　·　[聚类算法](point-cloud/cluster.py)　·　[矿山仿真](mine-sim)

两次扫描同一个货场，只有一次扫到右侧的墙。把这两帧点云叠在一起，墙会把货车和吊架拉偏多少？

[![点云配准回放界面，青色为源点云，橙色为目标点云，右侧比较两种算法的误差](preview.jpg)](https://jasonpeng01.github.io/robotics-labs/)

直接打开在线实验，或下载仓库后双击 `docs/index.html`。网页在浏览器中运行，无需安装 ROS、Python 或下载额外数据。

## 三个实验

1. **配准回放**。点击播放，在最后一步切换标准 ICP 和截尾 ICP，观察货车轮廓。拖动旋转，滚轮或双指缩放，点击图例可隐藏图层。曲线上的点对应真实迭代。
2. **体素滤波**。把体素边长从 0.12 m 调到 0.65 m，观察吊索和货箱的细节。去噪时，若一个点到最近 20 个邻点的平均距离超过全局均值加一个标准差，就将它标为橙色。
3. **障碍物聚类**。先用 RANSAC 拟合地面，再按距离连接非地面点。把半径从 0.35 m 调到 0.70 m，可以看到相邻货箱合并，点簇数从 8 降到 5。点击列表查看各簇的包围框和尺寸。

每个实验都可导出 CSV。前端读取 Python 预计算的参数档位和迭代轨迹，三维视角实时渲染。显示坐标使用 16 位量化，误差和统计量来自量化前的点云。

## 如何读配准结果

[场景生成器](point-cloud/yard.py) 使用固定随机种子，在货车、集装箱和龙门吊表面采样。目标点云有 25,876 个点。源点云经 8° 旋转、平移和噪声扰动，再加上仅源帧可见的墙，共 29,572 个点。

| 合成货场 | 初始对应点 RMSE | 最终对应点 RMSE | 更新次数 |
| --- | ---: | ---: | ---: |
| 标准 ICP，保留全部匹配 | 1.1795 m | 0.3986 m | 41 |
| 截尾 ICP，每步保留最近的 80% | 1.1795 m | 0.0347 m | 28 |

**曲线**对两种算法都使用同一批已知对应点评分，排除额外的墙。只有评估代码知道这些对应关系。**当前拟合 RMSE** 使用该迭代实际选中的最近邻。标准 ICP 可能在改善拟合误差的同时，让有真实对应关系的点偏离目标。

这是特定合成场景的结果。截尾比例过低可能丢失有效约束。ICP 依赖初始位姿与重叠区域，两种方法都可能收敛到错误位置。

## 用自己的 PCD 生成本地报告

在仓库根目录运行，建议使用 Python 3.10 或以上版本。

```bash
python -m pip install -r requirements.txt
python point-cloud/lab.py pair source.pcd target.pcd --name scan-01 --keep 0.8
```

打开 `reports/scan-01/index.html`。该目录同时保存两份对齐后的 PCD 和 `transforms.json`。重新运行时请换一个名称，已有目录不会被覆盖。**报告包含输入点云的可视化副本**，`reports/` 已加入 Git 忽略清单。生成和查看都在本地完成。

- 输入单位为米。支持 ASCII 与未压缩的小端二进制 PCD，读取按名称匹配的 XYZ 和可选 intensity。拒绝非有限值、维度错误及压缩编码。输出保留源点强度。
- `--keep` 是截尾法的匹配保留比例，默认 0.8。`--max-steps` 默认为 100。变换从源帧指向目标帧，`R` 按行展开，NumPy 计算式为 `aligned = source[:, :3] @ R.T + t`。
- 本地数据通常无已知对应关系，因此曲线改为全部源点到目标最近邻的 RMSE。每帧最多展示 40,000 个点，计算使用完整数据。仅合成演示提供滤波和聚类两页。

## 复现和测试

```bash
python point-cloud/lab.py demo
python -m unittest discover -s point-cloud -v
```

`demo` 只从合成几何生成 `docs/scene.js`。更改场景或算法后重新生成。测试覆盖读写、体素边界、截尾配准、停止条件、退化输入、地面分割、连接半径和公开演示的一致性。

浏览器测试可选，使用独立的 Playwright 依赖。

```bash
python -m pip install playwright
python -m playwright install chromium
python tests/browser_smoke.py
```

已安装 Edge 时可使用 `python tests/browser_smoke.py --channel msedge`。增加 `--pair reports/scan-01/index.html` 可测试本地双帧报告。

## ROS 2 与原始课程实验

在 [point-cloud](point-cloud) 目录中运行。原始数据需自行准备，ROS 相关脚本面向 Humble。

| 入口 | 用途 |
| --- | --- |
| `python analysis.py ./inputs` | 从 `autoware-230531.pcd`、`source (1).pcd` 和 `target (1).pcd` 生成 `map.npz`、`map_filtered.pcd`、`icp.npz` |
| `python cluster.py 000008.bin` | 对小端 float32 XYZI 帧执行地面分割和三种半径的聚类。默认感兴趣区域和地面高度针对原 KITTI 坐标系 |
| `python3 view_lab.py aligned` | 在 RViz 中回放，可选 `raw`、`filtered`、`before`、`aligned`、`kitti` |
| `python3 turtle_lab.py` | 另开终端启动 `ros2 run turtlesim turtlesim_node`，再绘制双五边形并记录轨迹 |

`check.py` 核对原始课程输入的固定计数，仅适用于该批数据。矿山地形、差速巡检车 URDF 与 Lite3 脚本见 [Gazebo 实验说明](mine-sim/README.md)。
