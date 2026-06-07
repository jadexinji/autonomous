# 基于 C++ 的自动驾驶路径规划与动态避障仿真系统

本项目是一个面向自动驾驶导航与机器人运动规划方向的 C++17 仿真项目。系统基于二维栅格地图实现 A* 全局路径规划，并结合 DWA 局部规划方法完成动态障碍物避让，最后通过 OpenCV 对地图、路径、车辆运动和障碍物进行可视化展示。

项目目标不是调用现成导航框架，而是从基础模块开始实现一个完整的路径规划闭环，便于理解导航系统中的地图表示、全局规划、局部避障、车辆运动模型和可视化流程。

## 项目功能

- 二维栅格地图构建，支持静态障碍物与随机障碍物生成
- A* 全局路径规划，支持 8 邻域搜索
- 禁止斜向穿越障碍物角点，降低路径贴边和碰撞风险
- 简化车辆运动模型，支持速度、航向角和位置更新
- DWA 局部轨迹预测与动态障碍物避让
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
├── Local Planner
│   └── DWAPlanner：局部轨迹采样、评分与避障
├── Vehicle Model
│   └── Vehicle：车辆状态与运动更新
├── Obstacle Module
│   └── Obstacle：动态障碍物位置更新
└── Visualization
    └── Viewer：OpenCV 可视化显示
```

## 目录结构

```text
.
├── CMakeLists.txt
├── README.md
├── Autonomous_Path_Planner_README.md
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
    │   └── DWA.cpp
    ├── vehicle
    │   ├── Vehicle.h
    │   └── Vehicle.cpp
    ├── obstacle
    │   ├── Obstacle.h
    │   └── Obstacle.cpp
    └── visualization
        ├── Viewer.h
        └── Viewer.cpp
```

## 核心算法

### A* 全局路径规划

A* 用于在栅格地图中从起点搜索到终点。每个节点包含当前位置、路径代价 `g`、启发式代价 `h` 和父节点信息。搜索过程中使用优先队列选择总代价更小的节点进行扩展。

本项目支持 8 邻域搜索，并额外处理了斜向移动的安全性：当斜向移动会从两个障碍物角点之间穿过时，该方向会被禁止，避免生成不符合车辆通行空间的路径。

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

## 构建环境

- C++17
- CMake
- OpenCV

macOS + Homebrew 环境可使用：

```bash
brew install cmake opencv
```

如果终端无法直接识别 `cmake`，可以先执行：

```bash
export PATH="/opt/homebrew/bin:$PATH"
```

## 编译运行

进入项目目录：

```bash
cd /Users/jade/Desktop/autonomous
```

编译项目：

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH=/opt/homebrew
cmake --build build
```

运行可视化窗口：

```bash
./build/autonomous_planner
```

运行无窗口测试：

```bash
./build/autonomous_planner --headless
```

成功到达目标时会输出类似：

```text
Goal reached. Final pose: (56.2427, 25.6918)
```

## 可视化说明

OpenCV 窗口中不同颜色含义如下：

- 黑色：静态障碍物
- 橙色：A* 全局规划路径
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
- 对 A* 斜向穿越障碍角点的问题进行了处理
- DWA 同时考虑参考路径贴合、静态地图障碍和动态障碍物，避免车辆无障碍时偏离路径过远
- 提供无窗口运行模式，可用于后续自动化测试

## 当前限制

- 车辆模型仍是简化模型，不是严格的自行车模型
- DWA 为教学和演示版本，参数仍需进一步调优
- 地图目前在代码中生成，暂不支持从文件读取
- 暂未加入路径平滑和 Pure Pursuit 跟踪
- 暂未加入系统化单元测试

## 后续优化方向

- 增加 A* 路径平滑，例如 shortcut smoothing、Bezier 或 B-spline
- 加入 Pure Pursuit 路径跟踪模块
- 支持从 `.txt` 或 `.csv` 文件加载地图
- 将速度、加速度、DWA 权重等参数放入配置文件
- 增加多组无窗口测试场景
- 录制运行 GIF，并放入 README 展示项目效果

## 简历描述

基于 C++17 实现自动驾驶路径规划与动态避障仿真系统，设计二维栅格地图模块、A* 全局路径规划算法、DWA 局部避障算法和简化车辆运动模型，并基于 OpenCV 完成地图、路径、车辆轨迹和动态障碍物的可视化展示。项目支持静态障碍物碰撞检测、动态障碍物避让和无窗口仿真验证，可模拟车辆从起点到目标点的导航过程。
