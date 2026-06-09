# 基于 C++ 的自动驾驶路径规划与动态避障仿真系统

本项目是一个面向自动驾驶导航与机器人运动规划方向的 C++17 仿真项目。系统基于二维栅格地图实现 A* 全局路径规划，并结合 DWA 局部规划方法完成动态障碍物避让，最后通过 OpenCV 对地图、路径、车辆运动和障碍物进行可视化展示。

在路径规划闭环之外，项目新增了一个独立的 2D LiDAR ICP SLAM 演示模块，用于模拟二维激光雷达扫描、点云匹配、位姿估计与栅格建图，帮助项目从单纯“路径规划”扩展到“机器人导航与建图”方向。

项目目标不是调用现成导航框架，而是从基础模块开始实现一个完整的路径规划闭环，便于理解导航系统中的地图表示、全局规划、局部避障、车辆运动模型和可视化流程。

## 效果展示

主场景动态避障：

![主场景动态避障](assets/demo_scenario.png)

窄通道路径跟踪：

![窄通道路径跟踪](assets/narrow_passage.png)

视频感知结果参与局部避障：

![视频感知参与规划](assets/perception_planning_demo.png)

2D LiDAR ICP 扫描匹配与栅格建图：

![2D LiDAR ICP SLAM 演示](assets/slam_icp_demo.png)

## 项目功能

- 二维栅格地图构建，支持静态障碍物与随机障碍物生成
- 支持从文本文件加载 0/1 栅格地图
- 支持通过配置文件设置地图、起点、终点、动态障碍物和仿真参数
- A* 全局路径规划，支持 8 邻域搜索
- 禁止斜向穿越障碍物角点，降低路径贴边和碰撞风险
- 基于可视线 shortcut 与角点平滑生成更自然的参考路径
- 简化车辆运动模型，支持速度、航向角和位置更新
- Pure Pursuit 路径跟踪，为局部规划提供参考转向
- DWA 局部轨迹预测与动态障碍物避让
- 视频感知 V2，支持读取视频、检测红色目标区域，并投影为地图中的临时动态障碍物
- 2D LiDAR ICP SLAM 演示，支持扫描模拟、帧间匹配、轨迹估计和栅格建图
- 增加参考路径贴合评分，使车辆优先跟随 A* 全局路径
- 静态地图碰撞检测与动态障碍物碰撞检测
- OpenCV 可视化地图、全局路径、局部轨迹、车辆历史轨迹和障碍物
- 支持无窗口模式，便于快速验证仿真是否到达目标

## 系统架构

```text
Autonomous Path Planner
├── Map Module
│   └── GridMap：栅格地图、障碍物设置、碰撞查询
├── Global Planner
│   └── AStarPlanner：A* 全局路径规划
├── Path Smoother
│   └── PathSmoother：最短路径折点简化与参考路径平滑
├── Path Tracking
│   └── PurePursuitPlanner：根据平滑路径生成参考控制
├── Local Planner
│   └── DWAPlanner：局部轨迹采样、评分与避障
├── Vehicle Model
│   └── Vehicle：车辆状态与运动更新
├── Obstacle Module
│   └── Obstacle：动态障碍物位置更新
├── Perception Module
│   └── VideoPerception：视频读取、颜色目标检测与感知障碍物生成
├── SLAM Module
│   ├── ScanSimulator：二维激光扫描模拟
│   ├── ICPMatcher：点到点 ICP 扫描到局部地图匹配
│   ├── OccupancyGrid：占据栅格地图更新
│   └── SlamViewer：SLAM 建图结果可视化
└── Visualization
    └── Viewer：OpenCV 导航可视化显示
```

## 目录结构

```text
.
├── CMakeLists.txt
├── README.md
├── Autonomous_Path_Planner_README.md
├── assets
│   ├── demo_scenario.png
│   ├── narrow_passage.png
│   ├── perception_planning_demo.png
│   └── slam_icp_demo.png
├── config
│   ├── demo_config.txt
│   ├── no_dynamic_obstacle.txt
│   ├── narrow_passage.txt
│   └── blocked_goal.txt
├── maps
│   ├── demo_map.txt
│   ├── narrow_passage_map.txt
│   └── blocked_goal_map.txt
└── src
    ├── common.h
    ├── main.cpp
    ├── map
    │   ├── GridMap.h
    │   └── GridMap.cpp
    ├── planner
    │   ├── AStar.h
    │   ├── AStar.cpp
    │   ├── DWA.h
    │   ├── DWA.cpp
    │   ├── PathSmoother.h
    │   ├── PathSmoother.cpp
    │   ├── PurePursuit.h
    │   └── PurePursuit.cpp
    ├── vehicle
    │   ├── Vehicle.h
    │   └── Vehicle.cpp
    ├── obstacle
    │   ├── Obstacle.h
    │   └── Obstacle.cpp
    ├── perception
    │   ├── VideoPerception.h
    │   └── VideoPerception.cpp
    ├── simulation
    │   ├── SimulationConfig.h
    │   └── SimulationConfig.cpp
    ├── slam
    │   ├── SlamTypes.h
    │   ├── ScanSimulator.h
    │   ├── ScanSimulator.cpp
    │   ├── ICPMatcher.h
    │   ├── ICPMatcher.cpp
    │   ├── OccupancyGrid.h
    │   ├── OccupancyGrid.cpp
    │   ├── SlamViewer.h
    │   └── SlamViewer.cpp
    ├── slam_demo.cpp
    └── visualization
        ├── Viewer.h
        └── Viewer.cpp
```

## 核心算法

### A* 全局路径规划

A* 用于在栅格地图中从起点搜索到终点。每个节点包含当前位置、路径代价 `g`、启发式代价 `h` 和父节点信息。搜索过程中使用优先队列选择总代价更小的节点进行扩展。

本项目支持 8 邻域搜索，并额外处理了斜向移动的安全性：当斜向移动会从两个障碍物角点之间穿过时，该方向会被禁止，避免生成不符合车辆通行空间的路径。

### 路径平滑

A* 输出的是栅格上的离散最短路径，虽然能够保证可通行，但路径通常包含较多折点，不适合车辆直接跟踪。

本项目在 A* 路径后增加了 `PathSmoother` 模块。该模块先通过可视线检测删除不必要的中间折点，再使用轻量角点平滑生成更自然的参考路径。平滑过程中会检查路径是否穿过静态障碍物，避免为了路径更顺而破坏安全性。

整体导航流程为：

```text
A* 最短路径搜索
→ 路径平滑
→ Pure Pursuit 路径跟踪
→ DWA 局部轨迹预测
→ 车辆运动更新
```

### Pure Pursuit 路径跟踪

Pure Pursuit 根据车辆当前位置，在平滑参考路径上选择前视目标点，并计算车辆应当采用的参考角速度。该控制量不直接作为最终控制输出，而是作为 DWA 轨迹评分中的参考项。

这样系统在无障碍时更倾向于稳定跟随平滑路径，在遇到动态障碍物或静态障碍物风险时，DWA 仍然可以优先选择更安全的局部轨迹。

### DWA 局部规划

DWA 用于车辆运动过程中的局部避障。系统会在当前速度附近采样多组候选速度和角速度，并预测短时间内的车辆轨迹。

每条候选轨迹会根据以下因素进行评分：

- 是否贴近 A* 全局参考路径
- 是否朝局部目标点前进
- 航向是否接近目标方向
- 是否远离静态障碍物
- 是否远离动态障碍物
- 速度是否合理

若预测轨迹进入静态障碍物栅格，或与动态障碍物距离过近，该轨迹会被判定为不可行。

### 2D LiDAR ICP SLAM

SLAM 演示模块用于补充机器人建图方向能力。程序先在二维房间环境中模拟激光雷达扫描，得到每一帧局部坐标系下的点云；随后使用点到点 ICP 将当前扫描与最近几帧组成的局部地图进行匹配，在带漂移的里程计预测基础上修正机器人位姿。

ICP 的基本流程为：

```text
当前帧点云
→ 根据里程计预测进行初始变换
→ 查找局部地图点云中的最近邻点
→ 使用二维刚体变换最小化匹配误差
→ 迭代更新当前位姿
→ 将扫描点写入占据栅格地图
```

该模块不依赖 ROS，重点展示激光扫描匹配、位姿估计和栅格建图的基础过程。后续可以迁移到 ROS2，与 `LaserScan`、`Odometry`、`OccupancyGrid` 等消息类型对接。

## 构建环境

- C++17
- CMake
- OpenCV

## 编译运行

在项目根目录下执行：

```bash
cmake -S . -B build
cmake --build build
```

运行可视化演示：

```bash
./build/autonomous_planner
```

运行无窗口验证：

```bash
./build/autonomous_planner --headless
```

指定配置文件运行：

```bash
./build/autonomous_planner --config config/demo_config.txt
```

指定地图文件运行：

```bash
./build/autonomous_planner --map maps/demo_map.txt
```

导出当前场景最终画面：

```bash
./build/autonomous_planner --headless --config config/demo_config.txt --snapshot assets/demo_scenario.png
./build/autonomous_planner --headless --config config/narrow_passage.txt --snapshot assets/narrow_passage.png
```

运行视频感知演示：

```bash
./build/autonomous_planner --config config/demo_config.txt --video videos/sample_perception.mp4
```

视频感知窗口会检测画面中的红色目标区域，并绘制检测框。程序会将检测框中心按比例投影到当前栅格地图，生成临时动态障碍物，并交给 DWA 参与局部避障。

导出视频感知参与规划的最终画面：

```bash
./build/autonomous_planner --headless --config config/demo_config.txt --video videos/sample_perception.mp4 --snapshot assets/perception_planning_demo.png
```

运行 2D LiDAR ICP SLAM 演示：

```bash
./build/slam_icp_demo
```

导出 SLAM 建图演示图：

```bash
./build/slam_icp_demo --headless --snapshot assets/slam_icp_demo.png
```

如果程序正常到达目标点，会输出类似结果：

```text
Goal reached. Final pose: (56.1109, 25.7763)
```

## 地图文件格式

地图文件使用纯文本 0/1 栅格表示：

- `0` 表示可通行区域
- `1` 表示静态障碍物

示例：

```text
00000
00100
00000
```

当前默认地图为 `maps/demo_map.txt`。每一行宽度必须一致，否则程序会返回错误。

## 测试场景

项目提供多组配置文件，用于验证不同导航场景：

```bash
./build/autonomous_planner --headless --config config/demo_config.txt
./build/autonomous_planner --headless --config config/no_dynamic_obstacle.txt
./build/autonomous_planner --headless --config config/narrow_passage.txt
./build/autonomous_planner --headless --config config/blocked_goal.txt
./build/slam_icp_demo --headless --snapshot /tmp/slam_icp_demo.png
```

其中前三个场景应成功到达目标点。`blocked_goal.txt` 使用被障碍物完全隔断的地图，预期结果是 A* 无法找到全局路径并返回失败，用于验证异常场景处理。

也可以使用脚本批量运行：

```bash
bash scripts/run_headless_tests.sh
```

## 配置文件格式

配置文件使用简单的 `key=value` 文本格式，当前默认配置为 `config/demo_config.txt`。

示例：

```text
map=maps/demo_map.txt
start=2,2
goal=56,26
dt=0.2
max_steps=1200
goal_tolerance=0.9
obstacle=16.0,15.0,0.0,0.45,0.65
```

其中 `obstacle` 的格式为：

```text
obstacle=x,y,vx,vy,radius
```

## 可视化说明

OpenCV 窗口中不同颜色含义如下：

- 黑色：静态障碍物
- 浅橙色：原始 A* 全局路径
- 橙色：平滑后的参考路径
- 绿色：DWA 当前预测局部轨迹
- 紫色：车辆历史运动轨迹
- 红色：动态障碍物
- 蓝色：车辆当前位置
- 绿色圆点：起点
- 红色圆点：目标点

按 `q` 或 `Esc` 可以退出窗口。

## 项目亮点

- 使用 C++17 实现完整导航规划闭环，而不是只展示单个算法
- 将全局路径规划、局部避障、车辆运动和可视化拆分为独立模块
- 支持从文本文件加载地图，便于后续扩展不同测试场景
- 支持通过配置文件切换地图、起终点、动态障碍物和仿真参数
- 提供多组无窗口测试场景，覆盖正常导航、无动态障碍、窄通道和无路可走
- 新增可选视频感知模块，可读取视频并基于 OpenCV 完成简单目标检测
- 可将视频检测结果转换为临时动态障碍物，接入 DWA 局部避障流程
- 新增独立 2D LiDAR ICP SLAM 演示，覆盖扫描模拟、点云匹配、位姿估计和占据栅格建图
- 对 A* 斜向穿越障碍角点的问题进行了处理
- 在最短路径搜索结果基础上增加路径平滑，使参考路径更适合车辆跟踪
- 引入 Pure Pursuit 生成参考转向，并由 DWA 结合安全约束进行最终控制选择
- DWA 同时考虑路径跟踪、静态地图障碍和动态障碍物，避免车辆无障碍时偏离路径过远
- 提供无窗口运行模式，可用于后续自动化测试

## 当前限制

- 车辆模型仍是简化模型，不是严格的自行车模型
- DWA 为教学和演示版本，参数仍需进一步调优
- 视频感知当前使用颜色阈值检测，尚未接入 YOLO 等深度学习目标检测模型
- 视频到地图的映射使用比例投影，暂未进行真实相机标定和坐标变换
- SLAM 模块当前为二维教学演示，尚未接入真实激光雷达、回环检测或图优化
- 暂未加入系统化单元测试

## 后续优化方向

- 继续优化路径平滑效果，例如 Bezier 或 B-spline
- 增加更多 `.txt` 测试地图
- 将 DWA 权重等规划参数放入配置文件
- 增加更多复杂动态避障测试场景
- 使用 YOLO 等模型替换当前颜色阈值检测
- 将 SLAM 演示迁移到 ROS2，接入 `sensor_msgs/LaserScan` 与 `nav_msgs/OccupancyGrid`
- 在 ICP 之外继续加入回环检测、位姿图优化或 Cartographer / slam_toolbox 对比实验
- 录制运行 GIF，并放入 README 展示项目效果

## 简历描述

基于 C++17 实现自动驾驶/机器人导航与动态避障仿真系统，设计二维栅格地图模块、A* 全局路径规划算法、路径平滑模块、Pure Pursuit 路径跟踪、DWA 局部避障算法、视频感知模块、2D LiDAR ICP SLAM 演示模块和简化车辆运动模型，并基于 OpenCV 完成地图、路径、车辆轨迹、动态障碍物、视频目标检测和栅格建图结果的可视化展示。项目支持地图文件加载、仿真配置读取、静态障碍物碰撞检测、动态障碍物避让、视频检测结果生成临时障碍物、激光扫描匹配、占据栅格建图和无窗口仿真验证，可模拟车辆从起点到目标点的导航过程，并展示机器人建图方向的基础算法能力。
