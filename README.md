# terrain_analyzer

基于 **PCA、RANSAC 地面拟合与高斯统计** 的 ROS 2 地形分析功能包。

节点订阅一路激光点云，用 TF 统一到 `target_frame`（默认 `odom`）后按固定边长栅格化。对每个栅格内的点集做 PCA，提取特征值、线状性 / 面状性 / 散乱性、法向量、坡度、高度统计与平面残差；再用 RANSAC 拟合栅格内的局部地面平面。分析结果按时序融合成一张以机器人为中心、带超时淘汰的局部地形地图，并在此基础上：

- 对地形分类（平地 / 斜坡 / 起伏 / 杂乱 / 边缘 / 未知）；
- 把相邻斜坡栅格聚类成**坡面区域**，估计坡面朝向、主方向尺寸与上坡方向；
- 从地面以上的低矮顶板点中识别**隧道 / 挡板结构**，跟踪入口、出口与穿越状态；
- 输出过滤后的点云（去掉已确认的隧道顶板点与坡面地面点）。

结果通过自定义消息、RViz Marker 和 `nav_msgs/OccupancyGrid` 代价地图发布。

核心算法（PCA、地面拟合、残差统计）实现在不依赖 ROS 的 `terrain_analyzer_core` 共享库中，可单独复用。

---

## 1. 环境要求

### 1.1 软件环境

环境：

Ubuntu 24.04 
ROS2 Jazzy
GCC 13，C++17
CMake ≥ 3.8 + colcon
Eigen 3.4

安装依赖：

```bash
sudo apt install \
  ros-jazzy-rclcpp ros-jazzy-sensor-msgs ros-jazzy-std-msgs \
  ros-jazzy-nav-msgs ros-jazzy-visualization-msgs ros-jazzy-geometry-msgs \
  ros-jazzy-tf2 ros-jazzy-tf2-ros ros-jazzy-rviz2 \
  ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime \
  ros-jazzy-launch ros-jazzy-launch-ros ros-jazzy-ament-index-python \
  libeigen3-dev python3-colcon-common-extensions
```

`package.xml` 声明的依赖：`rclcpp`、`sensor_msgs`、`std_msgs`、`nav_msgs`、`visualization_msgs`、`geometry_msgs`、`tf2`、`tf2_ros`、`eigen`、`rosidl_default_generators`、`rosidl_default_runtime`。

### 1.2 TF 要求

节点每帧点云都要查两次 TF，时间戳取点云 `header.stamp`，超时 0.1 s：

```
odom (target_frame)
 └── base_link (base_frame)     → 机器人位置与朝向（地图裁剪、隧道前后判断）
      └── livox_frame (点云 frame_id) → 把点云变换到 odom
```

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
ros2 topic hz /livox/lidar
ros2 topic echo /livox/lidar --field header.frame_id   # 确认雷达坐标系名
ros2 run tf2_ros tf2_echo odom base_link                # 确认本体 TF
ros2 run tf2_ros tf2_echo odom livox_frame            # 确认雷达 TF
ros2 run tf2_ros tf2_tools view_frames                  # 导出 TF 树
```

---

## 2. 目录结构

```
terrain_analyzer/
├── CMakeLists.txt                       # 构建脚本
├── package.xml                          # 功能包清单
├── README.md
├── include/
│   └── terrain_analyzer/
│       └── terrain_analyzer.hpp         # TerrainAnalyzer / TerrainResult 声明
├── src/
│   ├── terrain_analyzer.cpp             # 核心算法：PCA、地面拟合、残差统计
│   └── terrain_analyzer_node.cpp        # ROS 2 节点：TF、建图、坡面/隧道识别、发布
├── msg/
│   ├── TerrainAnalysis.msg              # 逐栅格地形分析结果
│   ├── SlopeRegions.msg                 # 坡面区域列表
│   └── TunnelStatus.msg                 # 隧道识别与穿越状态
├── config/
│   └── terrain_analyzer.yaml            # 节点默认参数
├── launch/
│   └── terrain_analyzer.launch.py       # 加载 config 并启动节点
└── rviz /                                # 注意：目录名末尾有一个空格，路径需加引号
    └── terrain_analyzer.rviz            # RViz 显示配置
```

构建产物：

| 目标 | 类型 | 说明 |
| `terrain_analyzer_core` | 共享库 | 纯算法，只依赖 Eigen |
| `terrain_analyzer_node` | 可执行 | 订阅点云、分析、建图、发布结果 |
| `terrain_analyzer/msg/*` | 消息接口 | 由 `rosidl_generate_interfaces` 生成 |

> `rviz ` 目录未在 `CMakeLists.txt` 中安装，RViz 配置直接从源码目录加载。

---

## 3. 算法说明

### 3.1 总体流程

```
点云 → TF 变换到 target_frame → 按 cell_size 划分 XY 栅格
     → 每格点数 ≥ min_points 才分析
     → PCA 几何特征 + RANSAC 地面平面
     → 分类 / 置信度 / 可通过性
     → 与已有地图按 EMA 融合
     → 裁剪（map_radius）+ 超时淘汰（cell_timeout）
     → 坡面聚类、隧道识别、滤波点云
     → 发布消息 / Marker / 代价地图
```

栅格索引为 `floor(x / cell_size), floor(y / cell_size)`，栅格中心为 `(index + 0.5) · cell_size`。

### 3.2 单栅格 PCA

对栅格内 N 个点 `p_i`：

1. 质心 `p_mean = (1/N) Σ p_i`
2. 协方差 `C = (1/N) Σ (p_i - p_mean)(p_i - p_mean)^T`
3. 特征分解，得到升序特征值 `λ3 ≤ λ2 ≤ λ1`
4. 提取：
   - 法向量 `n` = `λ3` 对应特征向量（单位化，符号统一为 `n_z ≥ 0`）
   - 坡度 `slope = acos(|n_z|)`，单位弧度
   - 线状性 `linearity = (λ1 - λ2) / λ1`
   - 面状性 `planarity = (λ2 - λ3) / λ1`
   - 散乱性 `scattering = λ3 / λ1`
5. 高度统计：z 的均值与标准差
6. 平面残差 `r_i = n · (p_i - p_mean)`，统计均值与标准差
7. 异常点比例：`|r_i - mean| > 3σ` 的点占比

点数不足、协方差退化（`trace(C) < 1e-12`）、特征分解失败、`λ2` 过小或任一输出非有限时，该栅格判为无效并跳过。

### 3.3 局部地面平面（RANSAC）

对每个栅格单独拟合平面 `z = a·x + b·y + c`：

1. 按 z 排序，取最低 40% 的点作为地面候选（至少 6 个）；
2. RANSAC 迭代 100 次，每次随机取 3 点解平面，坡度 > 35° 的假设丢弃；
3. 内点判据 `|z - (ax+by+c)| ≤ 0.03 m`，内点数需 ≥ 候选点的 50%；
4. 空间校验：内点 XY 质心距栅格中心 ≤ 0.20 m，XY 分布不能退化（最小特征值 ≥ 0.0025）；
5. 用全部内点最小二乘重拟合，要求坡度 ≤ 35°、最大残差 ≤ 0.10 m、RMSE ≤ 0.06 m；
6. 栅格中心处的地面高度 `ground_height = a·x_c + b·y_c + c` 与内点平均 z 相差 ≤ 0.20 m。

全部通过才标记 `ground_valid = true`，平面参数 `a, b, c` 一并保留。

### 3.4 地形分类

按顺序判定，命中即返回：

| 顺序 | 类型码 | 名称 | 条件 |
| --- | --- | --- | --- |
| 1 | 1 | `FLAT` 平地 | `slope < 10°` 且 `planarity > 0.8` |
| 2 | 2 | `SLOPE` 斜坡 | `10° ≤ slope < 30°` 且 `planarity > 0.7` |
| 3 | 3 | `ROUGH` 起伏 | `scattering > 0.1` |
| 4 | 5 | `EDGE` 边缘 | `linearity > 0.6` |
| 5 | 4 | `IRREGULAR` 杂乱 | `planarity < 0.5` |
| 6 | 0 | `UNKNOWN` 未知 | 其余情况或栅格无效 |

### 3.5 置信度与可通过性

**置信度**（0~1）：

```
confidence = 0.5·min(point_count/200, 1)
           + 0.3·clamp(planarity, 0, 1)
           + 0.2·(1 - min(outlier_ratio, 1))
```

**可通过性**（0~1）：

```
slope_score     = max(0, 1 - slope / 30°)
roughness_score = max(0, 1 - min(residual_std / 0.05, 1))
traversability  = slope > 30° ? 0 : 0.6·slope_score + 0.4·roughness_score
```

残差标准差达到 5 cm 时粗糙度得分归零。

### 3.6 时序融合与地图生命周期

栅格已存在时按指数滑动平均融合，`α = 0.5`：

```
fused = (1 - α)·old + α·new
```

- 位置 `x`、`y`、`point_count`、`last_update_ns` 直接取新观测；
- `z`、特征值、几何特征、`slope`、`height_std`、残差统计、`outlier_ratio`、`confidence`、`traversability`、地面平面参数按 EMA 融合；
- 法向量先做符号对齐（`old·new < 0` 时取反）再融合并归一化；
- 融合后重新分类 `terrain_type`。

地图保留条件（每帧点云处理时和 200 ms 定时器中都会清理）：

- 栅格中心到机器人 XY 距离 ≤ `map_radius`；
- 距最近一次观测 ≤ `cell_timeout`。

机器人位置来自 `target_frame ← base_frame` 的平移分量。

### 3.7 坡面区域聚类

对地图中 `terrain_type == SLOPE` 且地面有效的栅格做 **8 邻域连通域** 搜索（洪泛填充），每个连通域统计：

- 区域 ID、中心、包围盒、宽高；
- 用协方差矩阵主轴求坡面 **延伸方向 `orientation`**，并在旋转坐标系下计算主方向长度 / 宽度；
- 面积 = 有效栅格数 × `cell_size²`；
- 平均坡度与最大坡度；
- **上坡方向**：对各栅格法向量的水平分量取反后求和，一致性 `|Σ| / count > 0.1` 时才输出有效方向。

少于 3 个有效栅格的区域不发布。

### 3.8 隧道 / 挡板识别

假设隧道结构由一块 **低矮顶板** 和 **左右两侧壁** 组成。每帧点云在拟合出的地面平面基础上计算相对高度：

1. 相对高度在 **0.15 ~ 0.50 m** 的点作为顶板候选；
2. 投影到 **0.1 m** 栅格，做 8 邻域连通域，至少 20 个格子才算候选顶板；
3. 对顶板点做 PCA：平面法向量与平面 RMSE；对顶板栅格中心做 XY PCA，得到顶板方向、长度、宽度、面积、包围盒；
4. 几何筛选：
   - 主长度 0.5 ~ 1.2 m，主宽度 0.5 ~ 1.0 m，面积 0.20 ~ 1.10 m²；
   - 长宽比 ≥ 1.2，平面 RMSE ≤ 0.025 m，法向量 `n_z ≥ 0.5`；
5. 侧壁筛选（候选地形栅格）：
   - 相对高度 0.03 ~ 0.45 m，`planarity ≥ 0.5`，`|n_z| ≤ 0.5`；
   - 法向量水平分量与顶板宽度方向夹角余弦 ≥ 0.7；
   - 位于顶板长度范围内，距顶板边缘 0 ~ 0.75 m，总宽度 ≤ 1.6 m；
   - 左右两侧各至少 2 个候选栅格，左右距离差 ≤ 0.35 m；
6. 顶板方向统一到机器人前进方向一侧（来自 `base_frame` 的 yaw），入口取 `中心 - 方向 × 主长度/2`；
7. 当入口在机器人前方且方向夹角 ≤ 30° 时视为候选，取入口距离最近的一个。

**状态机**：

- 连续 5 帧（`tunnel_confirm_required`）入口位置漂移 ≤ 0.3 m，才置 `tunnel_detected = true`；
- 确认后记录出口：`入口 + 方向 × principal_length`；
- 机器人沿隧道方向越过出口超过 0.3 m（`tunnel_exit_pass_distance`）并连续 5 帧（`tunnel_exit_confirm_required`），置 `tunnel_exited = true`；
- 已穿越后又在前方 `turn_trigger_distance` 之外发现新隧道时，重置状态。

`can_turn` 在“已确认、未穿越、隧道在前方、入口距离在 `(0, turn_trigger_distance]`”时为 true，可用于触发折头决策。

### 3.9 滤波点云

每帧输出一帧过滤后的点云（`target_frame`）：

- 去掉已通过几何筛选的隧道顶板点（相对高度 0.15 ~ 0.50 m 且落在顶板连通域内）；
- 去掉坡面栅格中距局部地面 ≤ `slope_ground_filter_height`（默认 0.08 m）的地面点。

可用于后续导航 / 感知模块避开顶板与坡面地面点。

---

## 4. 编译

工作空间根目录为包含 `terrain_analyzer/`、`build/`、`install/`、`log/` 的目录（示例为 `~/cod_terrain`）：

```bash
cd ~/cod_terrain
source /opt/ros/jazzy/setup.bash
colcon build --symlink
```

---

## 5. 运行方式

### 5.1 使用 launch（推荐，自动加载 config）

```bash
source install/setup.bash
ros2 launch terrain_analyzer terrain_analyzer.launch.py
```

启动后节点打印 `Terrain Analyzer started.` 和订阅的话题名，随后等待点云。

### 5.2 直接运行节点

```bash
source install/setup.bash
ros2 run terrain_analyzer terrain_analyzer_node
```


### 5.3 参数表

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `pointcloud_topic` | string | `/livox/lidar` | 输入点云话题 |
| `filtered_pointcloud_topic` | string | `/terrain_filtered_points` | 滤波后点云输出话题 |
| `target_frame` | string | `odom` | 变换、栅格地图和输出的参考坐标系 |
| `base_frame` | string | `base_link` | 机器人本体坐标系 |
| `min_points` | int | `30` | 单栅格最少点数（必须 ≥ 3） |
| `cell_size` | double | `0.5` | 栅格边长（m），也是代价地图分辨率 |
| `map_radius` | double | `5.0` | 局部地图保留半径（m） |
| `cell_timeout` | double | `2.0` | 栅格观测超时（s） |
| `slope_ground_filter_height` | double | `0.08` | 坡面地面点过滤高度带（m） |
| `turn_trigger_distance` | double | `0.8` | 触发折头的入口距离（m） |
| `tunnel_exit_pass_distance` | double | `0.3` | 判定越过出口的距离（m） |
| `tunnel_confirm_required` | int | `5` | 隧道确认所需连续帧数 |
| `tunnel_exit_confirm_required` | int | `5` | 穿越出口确认所需连续帧数 |

`min_points`、`cell_size`、`map_radius`、`cell_timeout` 启动时会校验，非法值直接抛异常退出。

### 5.4 输入输出话题

**订阅**

- `pointcloud_topic`：`sensor_msgs/msg/PointCloud2`，`SensorDataQoS`（Best Effort，Keep Last 5）。

**发布**

| 话题 | 类型 | QoS | 说明 |
| --- | --- | --- | --- |
| `/terrain_analysis` | `terrain_analyzer/msg/TerrainAnalysis` | Reliable，深度 10 | 当前局部地图全部有效栅格的分析结果；点云帧的时间戳沿用输入，定时器发布时用当前时间 |
| `filtered_pointcloud_topic` | `sensor_msgs/msg/PointCloud2` | SensorDataQoS | 过滤后的点云，`frame_id = target_frame` |
| `/terrain_markers` | `visualization_msgs/msg/MarkerArray` | Reliable，深度 10 | 每格一个 CUBE（按可通过性红→绿渐变）＋坡面区域蓝色 CUBE_LIST |
| `/terrain_costmap` | `nav_msgs/msg/OccupancyGrid` | Reliable，深度 10 | 局部地形代价地图 |
| `/slope_regions` | `terrain_analyzer/msg/SlopeRegions` | Reliable，深度 10 | 坡面区域列表，每帧点云发布一次 |
| `/tunnel_status` | `terrain_analyzer/msg/TunnelStatus` | Reliable，深度 10 | 隧道识别 / 入口 / 穿越状态，每帧点云发布一次 |

`/terrain_analysis`、`/terrain_markers`、`/terrain_costmap` 还会由 200 ms 定时器周期性发布（约 5 Hz），地图空时同样发布。

### 5.5 代价地图

`/terrain_costmap` 在裁剪与超时淘汰之后生成：

| 项 | 取值 |
| --- | --- |
| `frame_id` | `target_frame` |
| `info.resolution` | `cell_size` |
| `info.width` / `height` | `ceil(2·map_radius / cell_size)` |
| `origin.position.x` | `floor((robot_x - map_radius)/cell_size)·cell_size` |
| `origin.position.y` | 同上（y 方向） |
| 未覆盖栅格 | `-1`（未知） |
| 有效栅格 | `round((1 - clamp(traversability,0,1))·100)` |
| 坡度 > 30° | 强制 `100` |

`0` 完全可通行，`100` 不可通行，`-1` 未知，原点对齐栅格边界，可直接作为导航代价地图层的数据源。

### 5.6 RViz 可视化

从工作空间根目录加载源码中的配置（`rviz ` 目录名末尾带空格，路径要整体加引号）：

```bash
source install/setup.bash
rviz2 -d "terrain_analyzer/rviz /terrain_analyzer.rviz"
```

预置显示项：

| 显示项 | 话题 / 参考系 | 备注 |
| --- | --- | --- |
| Grid | Fixed Frame `odom` | 0.5 m 栅格 |
| TF | 整棵 TF 树 | 显示坐标轴与名称 |
| Robot Center | `base_link` | 机器人当前位置 |
| Raw PointCloud | `/livox/lidar` | Best Effort，AxisColor |
| Terrain Markers | `/terrain_markers` | 地形 CUBE |
| Terrain Costmap | `/terrain_costmap` | 默认关闭，需要时勾选 |

`/slope_regions`、`/tunnel_status`、`/terrain_filtered_points` 未预置显示项，可在 RViz 中手动添加。

### 5.7 日志

- 每个有效栅格一行详情（1 s 节流）：索引、中心、类型、点数、坡度、法向量、面状性、散乱性、特征值、高度标准差、置信度、可通过性。
- 每帧 `Terrain map cell: N`：地图栅格总数。
- 每帧 `Terrain summary: FLAT=… | SLOPE=… | …`：本帧新观测的类型统计。
- 每个坡面区域一行 `Slope Region …`：栅格数、面积、中心、平均 / 最大坡度。
- 隧道确认 / 记录出口 / 穿越恢复时打印 `record out position`、`out tunnel and recover` 等日志。

常用调试命令：

```bash
ros2 topic echo /terrain_analysis --once
ros2 topic echo /slope_regions --once
ros2 topic echo /tunnel_status
ros2 topic hz /terrain_markers
ros2 topic echo /terrain_costmap --field info
```

---

## 6. 输出消息字段

### 6.1 `TerrainAnalysis`

所有数组逐元素对应同一栅格，长度一致。

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | `frame_id = target_frame` |
| `x` / `y` / `z` | `float64[]` | 栅格中心坐标；`z` 为融合后高度 |
| `lambda1` / `lambda2` / `lambda3` | `float64[]` | PCA 特征值，从大到小 |
| `linearity` / `planarity` / `scattering` | `float64[]` | 线状性 / 面状性 / 散乱性 |
| `normal_x` / `normal_y` / `normal_z` | `float64[]` | 单位法向量 |
| `slope` | `float64[]` | 坡度，弧度 |
| `mean_height` | `float64[]` | 当前实现填融合后栅格高度（与 `z` 相同） |
| `ground_height` | `float64[]` | 栅格中心处的地面高度 |
| `ground_valid` | `bool[]` | 地面平面是否拟合成功 |
| `height_std` | `float64[]` | 高度标准差 |
| `residual_mean` / `residual_std` | `float64[]` | 平面残差均值 / 标准差 |
| `outlier_ratio` | `float64[]` | 3σ 异常点比例 |
| `terrain_type` | `uint8[]` | 地形类型码，见 3.4 |
| `point_count` | `uint32[]` | 最新一帧的点数 |
| `confidence` | `float64[]` | 置信度 0~1 |
| `traversability` | `float64[]` | 可通过性 0~1 |

### 6.2 `SlopeRegions`

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | `frame_id = target_frame` |
| `region_id` | `uint32[]` | 区域编号 |
| `center_x` / `center_y` | `float64[]` | 区域中心（m） |
| `min_x` / `max_x` / `min_y` / `max_y` | `float64[]` | 栅格对齐后的包围盒（m） |
| `width` / `height` | `float64[]` | 包围盒宽高（m） |
| `orientation` | `float64[]` | 坡面主方向（rad） |
| `principal_length` / `principal_width` | `float64[]` | 主方向长度 / 宽度（m） |
| `uphill_direction` | `float64[]` | 上坡方向（rad） |
| `uphill_direction_valid` | `bool[]` | 上坡方向是否有效 |
| `area` | `float64[]` | 面积（m²） |
| `average_slope` / `maximum_slope` | `float64[]` | 平均 / 最大坡度（rad） |
| `cell_count` | `uint32[]` | 区域栅格数 |

### 6.3 `TunnelStatus`

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | 目前 `frame_id` 固定为 `odom` |
| `tunnel_detected` | `bool` | 是否已连续确认隧道 |
| `tunnel_in_front` | `bool` | 隧道是否在前方且已确认 |
| `can_turn` | `bool` | 是否到达折头触发距离 |
| `tunnel_exited` | `bool` | 是否已确认穿过隧道 |
| `entry_x` / `entry_y` | `float64` | 隧道入口位置（m） |
| `entry_distance` | `float64` | 沿机器人前进方向到入口的距离（m） |
| `tunnel_length` / `tunnel_width` | `float64` | 顶板主方向长度 / 宽度（m） |

---

## 7. 使用提示

- 隧道识别依赖 **低矮顶板 + 左右侧壁** 的几何结构，顶板相对地面高度需在 0.15 ~ 0.50 m；不满足该假设的场景不会触发。
- `cell_size` 越大，单格点数越多、PCA 越稳，但地形分辨率越低；点数不足时可适当增大 `cell_size` 或提高雷达频率。
- `map_radius` 与 `cell_timeout` 共同决定地图规模；代价地图尺寸为 `ceil(2·map_radius/cell_size)` 的平方，半径过大时注意内存与发布开销。
- `target_frame` 必须与定位 / 里程计输出一致，否则多帧地图无法正确累积。
- 若机器人本体坐标系不叫 `base_link`，务必同时修改 `base_frame` 参数，否则所有帧都会因 TF 查询失败被丢弃。
