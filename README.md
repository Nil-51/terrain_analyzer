# terrain_analyzer

基于**协方差矩阵、PCA 主成分分析与高斯统计**的地形分析 ROS 2 功能包。

节点订阅一路点云，先用 TF 把它从雷达坐标系变换到 `target_frame`（默认 `odom`），在 XY 平面按固定边长栅格化，对每个栅格内的点集做 PCA 平面拟合与几何特征提取，得到特征值、线状性 / 面状性 / 散乱性、法向量、坡度、高度统计、平面残差与异常点比例，据此判定地形类型，并维护一张以机器人为中心、带时序融合与超时淘汰的局部地形栅格地图。地图以三种形式对外输出：自定义分析消息、RViz 可视化 Marker、以及可直接接入导航栈的 `OccupancyGrid` 地形代价地图。

核心算法编译为不依赖 ROS 的共享库 `terrain_analyzer_core`，可单独复用。

---

## 功能特性

- **PCA 几何特征**：由协方差矩阵特征分解得到线状性、面状性、散乱性。
- **局部平面法向量与坡度**：取最小特征值对应的特征向量作为法向量，坡度为法向量与竖直方向的夹角。
- **高度统计**：栅格内 z 的均值与标准差。
- **平面残差统计**：点到拟合平面的有符号距离的均值与标准差。
- **高斯异常点比例**：残差偏离均值超过 `3σ` 的点占比（双侧判据），用于识别突起 / 坑洞。
- **数值健壮性校验**：输入点、质心、协方差、特征分解结果与全部输出量逐级做有限性与退化检查，任一项不满足即判为无效栅格，避免 NaN 污染地图。
- **TF 坐标变换**：逐帧查询 `target_frame ← 点云 frame_id`，统一到目标坐标系后再栅格化，多帧观测可累积到同一张地图。
- **栅格化地形建图**：按 `cell_size` 划分 XY 栅格，逐格分析，栅格中心为 `(index + 0.5) · cell_size`。
- **时序融合**：已存在栅格与新观测按指数滑动平均（α = 0.5）融合，法向量融合前先对齐符号，抑制单帧抖动。
- **地形分类**：平地 / 斜坡 / 起伏 / 杂乱 / 边缘 / 未知六类。
- **置信度与可通过性**：每格输出 0~1 的 `confidence` 与 `traversability`。
- **局部地图裁剪**：按 `target_frame ← base_frame` 取机器人当前位置，移除超出 `map_radius` 的栅格，地图随机器人移动。
- **超时淘汰**：栅格记录最近观测时间，超过 `cell_timeout` 未被重新观测即删除，走过区域的旧地形不会长期残留。
- **参数校验**：启动时检查 `min_points` / `cell_size` / `map_radius` / `cell_timeout`，非法取值直接报错退出。
- **可视化**：发布 `MarkerArray`（CUBE），每帧先清除上一帧 Marker，再按可通过性由红（不可通过）渐变到绿（可通过）。
- **地形代价地图**：每帧把局部地形图转换为 `nav_msgs/OccupancyGrid` 发布，`traversability` 映射为 0~100 代价值，原点随机器人位置对齐栅格边界。
- **自定义消息**：`terrain_analyzer/msg/TerrainAnalysis` 输出全部栅格的逐字段数组。
- **RViz 配置**：随包提供 `terrain_analyzer.rviz`，预置点云、TF、机器人中心坐标轴、地形 Marker 与代价地图显示项。

---

## 工作原理

对单个栅格内的点集 `{p_i}`（N ≥ 3）：

1. **质心**：`p_mean = (1 / N) · Σ p_i`
2. **协方差矩阵**：`C = (1 / N) · Σ (p_i - p_mean)(p_i - p_mean)^T`
3. **特征分解**：`Eigen::SelfAdjointEigenSolver` 求得升序特征值 `λ3 ≤ λ2 ≤ λ1` 与对应特征向量，微小负特征值截断为 0。
4. **特征提取**：
   - 法向量 `n` = `λ3` 对应的特征向量（单位化）
   - 坡度 `slope = acos(clamp(abs(n_z), 0, 1))`，单位弧度
   - 线状性 `linearity = (λ1 - λ2) / λ1`
   - 面状性 `planarity = (λ2 - λ3) / λ1`
   - 散乱性 `scattering = λ3 / λ1`
5. **高度统计**：z 分量的均值与标准差。
6. **平面残差**：`r_i = n · (p_i - p_mean)`，统计均值与标准差。
7. **异常点比例**：残差偏离均值超过 `3σ` 的点所占比例。

点数不足、协方差退化（`trace(C) < 1e-12`，即点几乎重合）、特征分解失败或任一输出量非有限时，该栅格标记为无效并被丢弃。

### 地形分类

按以下顺序判定，命中即返回：

| 顺序 | 类型码 | 名称 | 判定条件 |
| --- | --- | --- | --- |
| 1 | `1` | `FLAT` 平地 | `slope < 10°` 且 `planarity > 0.8` |
| 2 | `2` | `SLOPE` 斜坡 | `10° ≤ slope < 30°` 且 `planarity > 0.7` |
| 3 | `3` | `ROUGH` 起伏 | `scattering > 0.1` |
| 4 | `5` | `EDGE` 边缘 | `linearity > 0.6` |
| 5 | `4` | `IRREGULAR` 杂乱 | `planarity < 0.5` |
| 6 | `0` | `UNKNOWN` 未知 | 以上都不满足，或栅格无效 |

> Marker 颜色不按地形类型着色，而是按 `traversability` 由红到绿渐变；`terrain_type` 体现在消息字段与日志中。

### 置信度与可通过性

**置信度 `confidence`**——该栅格分析结果的可靠程度：

`confidence = 0.5 · point_conf + 0.3 · planarity_conf + 0.2 · outlier_conf`

- `point_conf = min(point_count / 200, 1)`：点数越多越可信
- `planarity_conf = clamp(planarity, 0, 1)`：越接近平面越可信
- `outlier_conf = 1 - min(outlier_ratio, 1)`：异常点越少越可信

**可通过性 `traversability`**——该栅格对机器人通行的友好程度：

`slope_score = max(0, 1 - slope / 30°)`

`roughness_score = max(0, 1 - min(residual_std / 0.05, 1))`

- `slope > 30°` 时 `traversability = 0`（超过最大可通行坡度直接判为不可通行）
- 否则 `traversability = 0.6 · slope_score + 0.4 · roughness_score`

即平面拟合残差标准差达到 5 cm 时粗糙度得分归零。

### 时序融合

栅格已存在于地图中时，用指数滑动平均（`α = 0.5`）融合新旧观测：`fused = (1 - α) · old + α · new`

- 位置 `x`、`y`、`point_count` 与最近观测时间直接取新观测
- `z`、特征值、几何特征、`slope`、`height_std`、残差统计、`outlier_ratio`、`confidence`、`traversability` 按 EMA 融合
- 法向量先做符号对齐（`old · new < 0` 时把新法向量取反，因为 PCA 特征向量符号不固定），再按 EMA 求和并归一化；若和的模长过小则保留旧法向量
- 融合完成后用融合值重新分类 `terrain_type`

### 栅格生命周期

每帧融合结束后遍历整张地图，同时满足以下两个条件的栅格才被保留：

| 条件 | 说明 |
| --- | --- |
| 距离 | 栅格中心到机器人的 XY 距离 ≤ `map_radius` |
| 时效 | 距最近一次观测的时间 ≤ `cell_timeout` |

机器人位置来自 `target_frame ← base_frame` 的 TF 平移分量。任一条件不满足即从地图中删除。

### 坐标系与 TF

栅格坐标、地图裁剪与代价地图原点计算全部在 `target_frame`（默认 `odom`）下完成，发布的消息、Marker 与代价地图的 `frame_id` 也统一为 `target_frame`，因此不同时刻的观测能落在同一张地图上累积。

需要的 TF 关系：

```
odom  (target_frame)
 └── base_link
      ├── baselink   (base_frame)              → 取机器人当前位置，用于地图裁剪与代价地图原点
      └── mid360     (点云 header.frame_id)     → 把点云变换到 odom
```

每帧点云回调做两次 `lookupTransform`，时间戳取点云 `header.stamp`，超时 `0.1 s`：

| 查询 | target | source | 用途 |
| --- | --- | --- | --- |
| `transform` | `target_frame` | `msg->header.frame_id` | 逐点计算 `p_odom = R · p_lidar + t` |
| `base_transform` | `target_frame` | `base_frame` | 取 `robot_x`、`robot_y` |

任一次查询失败都会以 2 s 节流打印 `TF lookup failed` / `Base TF lookup failed` 并丢弃该帧。

---

## 环境

### 软件环境

开发验证环境如下，同版本或更高的 Jazzy 环境均可：

| 组件 | 版本 |
| --- | --- |
| 操作系统 | Ubuntu 24.04.5 LTS（x86_64，内核 6.8） |
| ROS 2 | Jazzy |
| 编译器 | GCC 13.3.0，C++17（编译选项 `-Wall -Wextra -Wpedantic`） |
| 构建工具 | CMake 3.28.3 + colcon（ament_cmake） |
| 数学库 | Eigen 3.4.0（`/usr/include/eigen3`） |

需要安装的 ROS 包：

```bash
sudo apt install ros-jazzy-rclcpp ros-jazzy-sensor-msgs ros-jazzy-std-msgs \
                 ros-jazzy-nav-msgs ros-jazzy-visualization-msgs ros-jazzy-geometry-msgs \
                 ros-jazzy-tf2 ros-jazzy-tf2-ros ros-jazzy-rviz2 \
                 ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime \
                 libeigen3-dev python3-colcon-common-extensions
```

`package.xml` 中声明的依赖：

```
rclcpp
sensor_msgs
std_msgs
nav_msgs
visualization_msgs
tf2
tf2_ros
geometry_msgs
eigen
rosidl_default_generators     # 构建工具
rosidl_default_runtime        # 运行依赖
```

核心库 `terrain_analyzer_core` 只依赖 Eigen，不依赖任何 ROS 组件；离线测试程序同样只需 Eigen。

### 传感器与数据环境

| 项 | 说明 |
| --- | --- |
| 激光雷达 | Livox Mid-360（TF 中的坐标系名 `mid360`） |
| 点云话题 | `/livox/lidar`，`sensor_msgs/msg/PointCloud2`，Best Effort |
| 点云字段 | `x` / `y` / `z`，`float32`；非有限值自动过滤 |
| 点云频率 | 无硬性要求，建议 ≥ 10 Hz，以保证 `cell_timeout` 内的栅格能被持续刷新 |
| 机器人本体坐标系 | `baselink`（可用 `base_frame` 参数改成实际名称） |
| 全局参考坐标系 | `odom`（可用 `target_frame` 参数修改） |

换用其他雷达时，只需保证话题类型、字段与 QoS 一致，并用 `pointcloud_topic` / `base_frame` 参数覆盖默认值。

### TF 环境

节点每帧都要查两次 TF，因此运行前必须保证 TF 树连通，且时间戳与点云 `header.stamp` 对齐：

```
odom  (target_frame)                       ← 由里程计 / 定位模块发布
 └── base_link                             ← 由 robot_state_publisher 或定位模块发布
      ├── baselink   (base_frame)          → 取机器人当前位置，用于地图裁剪与代价地图原点
      └── mid360     (点云 frame_id)        → 把点云变换到 odom
```

环境自检：

```bash
source /opt/ros/jazzy/setup.bash
ros2 doctor --report | head -20                       # 检查 ROS 环境与网络配置
ros2 pkg prefix tf2_ros                               # 确认依赖包已安装
ros2 topic list                                       # 确认点云话题存在
ros2 topic hz /livox/lidar                            # 确认点云在正常发布
ros2 topic echo /livox/lidar --field header.frame_id  # 确认点云坐标系名
ros2 run tf2_ros tf2_echo odom baselink               # 确认本体 TF 连通
ros2 run tf2_ros tf2_echo odom mid360                 # 确认雷达 TF 连通
ros2 run tf2_ros tf2_tools view_frames                # 导出整棵 TF 树为 PDF
```

### 工作空间

以 `/home/daiyuxin/cod_terrain` 作为 colcon 工作空间根目录，功能包位于其下的 `terrain_analyzer/`：

```
/home/daiyuxin/cod_terrain/        # 工作空间根目录（在此执行 colcon build）
├── terrain_analyzer/              # 功能包源码
├── build/                         # colcon 自动生成
├── install/                       # colcon 自动生成，运行前需 source
└── log/                           # colcon 自动生成
```

每个终端在使用本包之前都要先加载环境：

```bash
source /opt/ros/jazzy/setup.bash      # ROS 2 基础环境
source install/setup.bash             # 本工作空间环境（在工作空间根目录执行）
```

> 换到别的机器上部署时，只需复制 `terrain_analyzer/` 目录到工作空间根下重新编译，RViz 配置随源码目录一起带走。

---

## 目录结构

```
terrain_analyzer/
├── CMakeLists.txt                    # 构建脚本
├── package.xml                       # 功能包清单
├── README.md
├── include/
│   └── terrain_analyzer/
│       └── terrain_analyzer.hpp      # 核心类与结果结构体声明
├── src/
│   ├── terrain_analyzer.cpp          # 核心算法实现（库）
│   ├── terrain_analyzer_node.cpp     # ROS 2 节点（TF 变换、建图、发布）
│   └── test_terrain_analyzer.cpp     # 离线测试 / 演示程序
├── msg/
│   └── TerrainAnalysis.msg           # 自定义消息定义
├── rviz /                             # 目录名末尾带一个空格，引用时需加引号
│   └── terrain_analyzer.rviz         # RViz 显示配置
├── config/                           # 预留参数目录
└── launch/                           # 预留 launch 目录
```

构建产物：

| 目标 | 类型 | 说明 |
| --- | --- | --- |
| `terrain_analyzer_core` | 共享库 | 纯算法实现，`libterrain_analyzer_core.so` |
| `terrain_analyzer_node` | 可执行 | ROS 2 订阅 / 建图 / 发布节点 |
| `test_terrain_analyzer` | 可执行 | 合成数据的离线演示，不依赖 ROS |
| `terrain_analyzer/msg/TerrainAnalysis` | 消息接口 | 由 `rosidl_generate_interfaces` 生成 |

---

## 编译

在工作空间根目录（即包含 `terrain_analyzer/`、`build/`、`install/`、`log/` 的 `/home/daiyuxin/cod_terrain`）执行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select terrain_analyzer
source install/setup.bash
```

---

## 使用方法

### 1. 启动节点

```bash
source install/setup.bash
ros2 run terrain_analyzer terrain_analyzer_node
```

节点启动后打印 `Terrain Analyzer started.` 与订阅的点云话题名，随后等待点云输入。

### 2. 节点参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `pointcloud_topic` | string | `/livox/lidar` | 订阅的点云话题 |
| `target_frame` | string | `odom` | 点云变换、地形栅格与全部输出消息所在的坐标系 |
| `base_frame` | string | `baselink` | 机器人本体坐标系，用于取裁剪中心与代价地图原点 |
| `min_points` | int | `30` | 单个栅格点数少于该值则跳过分析 |
| `cell_size` | double | `0.5` | 栅格边长（米），同时也是代价地图分辨率 |
| `map_radius` | double | `5.0` | 局部地图保留半径（米，距机器人当前位置） |
| `cell_timeout` | double | `2.0` | 栅格观测龄超过该秒数即被淘汰 |

运行时覆盖参数：

```bash
ros2 run terrain_analyzer terrain_analyzer_node \
  --ros-args -p pointcloud_topic:=/livox/lidar \
             -p target_frame:=odom -p base_frame:=baselink \
             -p min_points:=50 -p cell_size:=0.4 \
             -p map_radius:=8.0 -p cell_timeout:=3.0
```

### 3. 输入输出话题

**订阅**

- `pointcloud_topic`（`sensor_msgs/msg/PointCloud2`），`SensorDataQoS`（Best Effort，Keep Last 5）。
- 需包含 `float32` 的 `x`、`y`、`z` 字段，非有限值自动过滤。
- `header.frame_id` 与 `base_frame` 都必须能在 TF 中查到至 `target_frame` 的变换，否则该帧被丢弃。

**发布**

| 话题 | 类型 | QoS | 说明 |
| --- | --- | --- | --- |
| `/terrain_analysis` | `terrain_analyzer/msg/TerrainAnalysis` | 深度 10，Reliable | 当前局部地图全部有效栅格的分析结果；`header.stamp` 沿用输入点云，`header.frame_id = target_frame` |
| `/terrain_markers` | `visualization_msgs/msg/MarkerArray` | 深度 10，Reliable | 每格一个 CUBE，`frame_id = target_frame`，命名空间 `terrain`，位置为栅格中心，`scale.x = scale.y = cell_size`、`scale.z = 0.05`，按 `traversability` 着色（`r = 1-t`、`g = t`、`b = 0`，`alpha = 0.8`）；数组首元素为 `DELETEALL`，用于清除上一帧 Marker |
| `/terrain_costmap` | `nav_msgs/msg/OccupancyGrid` | 深度 10，Reliable | 地形代价地图，每帧发布，字段见下节 |

运行前先确认 TF 树连通：

```bash
ros2 topic echo /livox/lidar --field header.frame_id   # 确认点云坐标系名
ros2 run tf2_ros tf2_echo odom baselink
ros2 run tf2_ros tf2_echo odom mid360
```

### 4. 地形代价地图

`/terrain_costmap` 在半径裁剪与超时淘汰之后生成，与内部地图内容一致：

| 项 | 取值 |
| --- | --- |
| `header.stamp` | 节点当前时间 |
| `header.frame_id` | `target_frame` |
| `info.resolution` | `cell_size` |
| `info.width` / `info.height` | `ceil(2 · map_radius / cell_size)` |
| `info.origin.position.x` | `floor((robot_x - map_radius) / cell_size) · cell_size` |
| `info.origin.position.y` | `floor((robot_y - map_radius) / cell_size) · cell_size` |
| `info.origin.position.z` | `0` |
| `info.origin.orientation` | 单位四元数（`w = 1`） |
| 未覆盖栅格 | `-1`（未知） |
| 已覆盖栅格 | `round((1 - clamp(traversability, 0, 1)) · 100)` |
| 陡坡栅格 | `slope > 30°` 时强制 `100` |

代价语义与 ROS 代价地图约定一致：`0` 完全可通行，`100` 不可通行，`-1` 未知。原点随机器人位置向下取整对齐到栅格边界，因此代价地图与地形栅格严格重合，机器人移动时不会出现半格漂移，可直接作为导航代价地图层的数据源。

### 5. RViz 可视化

随包提供配置文件，从源码路径加载（`rviz ` 目录名末尾有一个空格，路径需整体加引号）：

```bash
source install/setup.bash
rviz2 -d "terrain_analyzer/rviz /terrain_analyzer.rviz"
```

配置内容：

| 显示项 | 类型 | 话题 / 参考系 | 备注 |
| --- | --- | --- | --- |
| Grid | Grid | Fixed Frame `odom` | 栅格 0.5 m |
| TF | TF | 树 `odom → base_link → {baselink, mid360}` | 显示坐标轴与名称 |
| Robot Center | Axes | 参考系 `baselink` | 长 0.6 m、半径 0.06 m，标出机器人当前位置 |
| Raw PointCloud | PointCloud2 | `/livox/lidar` | Best Effort，AxisColor，点样式 |
| Terrain Markers | MarkerArray | `/terrain_markers` | Reliable，命名空间 `terrain` |
| Terrain Costmap | Map | `/terrain_costmap` | `costmap` 配色，Draw Behind，默认关闭，需要时在左侧面板勾选 |

视角为 Orbit，距离 14 m、俯仰 0.85 rad。Marker 颜色偏绿表示可通行、偏红表示不可通行；代价地图勾选后叠加在下方，绿色为低代价、红色为高代价。

### 6. 离线测试程序

用合成点云验证核心算法，只链接 `terrain_analyzer_core` + Eigen，不依赖 ROS，也不需要 TF：

```bash
ros2 run terrain_analyzer test_terrain_analyzer
```

依次运行 4 个场景并打印各自的特征值、几何特征、法向量、坡度（弧度与角度）、高度统计、平面残差与异常点比例：

| 场景 | 构造方式 | 点数 |
| --- | --- | --- |
| Flat Plane 水平面 | `z = 0` 的规则网格，间距 0.1 m | 121 |
| 30 Degree Slope 坡面 | `z = x · tan(30°)` | 121 |
| Noisy Plane 噪声平面 | `z ~ N(0, 0.01²)`，固定随机种子 42 | 121 |
| Plane With Outliers 平面 + 凸起 | 水平面叠加 5 个高 0.20~0.25 m 的点 | 126 |

### 7. 日志输出

- 每个有效栅格一行详情（1 s 节流）：栅格索引、中心坐标、地形类型、点数、坡度（度）、法向量、面状性、散乱性、特征值、高度标准差、置信度、可通过性。
- 每帧一行 `Terrain map cell: N`：当前地图中的栅格总数（含历史融合栅格）。
- 每帧一行 `Terrain summary: FLAT=… | SLOPE=… | ROUGH=… | IRREGULAR=… | EDGE=… | UNKNOWN=…`：本帧新观测的类型统计。

查看话题数据：

```bash
ros2 topic echo /terrain_analysis --once
ros2 topic hz /terrain_markers
ros2 topic echo /terrain_costmap --field info
```

---

## 输出数据说明

### 自定义消息 `TerrainAnalysis`

`msg/TerrainAnalysis.msg`，所有数组逐元素对应同一个栅格，长度一致：

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | `stamp` 沿用输入点云时间戳，`frame_id = target_frame` |
| `x` / `y` / `z` | `float64[]` | `target_frame` 下的栅格中心坐标，z 为融合后高度 |
| `lambda1` / `lambda2` / `lambda3` | `float64[]` | PCA 特征值，从大到小 |
| `linearity` / `planarity` / `scattering` | `float64[]` | 线状性 / 面状性 / 散乱性 |
| `normal_x` / `normal_y` / `normal_z` | `float64[]` | 法向量分量，`target_frame` 下的单位向量 |
| `slope` | `float64[]` | 坡度，**弧度**（转角度乘 `180 / π`） |
| `mean_height` / `height_std` | `float64[]` | 高度均值 / 标准差 |
| `residual_mean` / `residual_std` | `float64[]` | 平面残差均值 / 标准差 |
| `outlier_ratio` | `float64[]` | 异常点比例 |
| `terrain_type` | `uint8[]` | 地形类型码，见「地形分类」表 |
| `point_count` | `uint32[]` | 该栅格点数（融合时取最新一帧的值） |
| `confidence` | `float64[]` | 置信度，0~1 |
| `traversability` | `float64[]` | 可通过性，0~1 |

`TerrainResult` 字段：

| 字段 | 含义 |
| --- | --- |
| `lambda1` / `lambda2` / `lambda3` | 从大到小排列的 PCA 特征值 |
| `linearity` / `planarity` / `scattering` | 几何特征 |
| `normal` | 局部平面法向量（单位向量） |
| `slope` | 坡度（弧度） |
| `mean_height` / `height_std` | z 的均值 / 标准差 |
| `residual_mean` / `residual_std` | 平面残差均值 / 标准差 |
| `outlier_ratio` | 残差偏离均值超过 `3σ` 的点比例 |
| `valid` | 是否计算成功，`false` 时其余字段为默认值 |

### 内部栅格结构 `TerrainCell`

节点内部地图 `terrain_map_` 的值类型，字段与消息一一对应，另有两个内部字段：

| 字段 | 含义 |
| --- | --- |
| `valid` | 是否有效，无效栅格不会被发布，也不会写入代价地图 |
| `last_update_ns` | 最近一次被观测 / 融合的节点时间（纳秒），用于 `cell_timeout` 超时淘汰 |
