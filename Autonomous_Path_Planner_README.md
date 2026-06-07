# Autonomous Path Planning System (C++)

## 项目名称

基于 C++ 的自动驾驶路径规划与动态避障仿真系统

Autonomous Vehicle Path Planning System

------------------------------------------------------------------------

## 一、项目目标

模拟自动驾驶车辆导航规划模块，实现：

-   地图构建
-   全局路径规划
-   局部动态避障
-   车辆运动模型
-   轨迹生成与可视化

目标方向：

-   Autonomous Driving
-   Robotics Navigation
-   Motion Planning
-   Path Planning

------------------------------------------------------------------------

## 二、开发环境

Language:

-   C++17

IDE:

-   Visual Studio 2022
-   VS Code

Build:

-   CMake

Visualization:

-   OpenCV

Optional:

-   Qt

Libraries:

-   OpenCV
-   Eigen

------------------------------------------------------------------------

# 三、系统架构

AutonomousPlanner

-   Map Module
-   Global Planner
-   Local Planner
-   Vehicle Model
-   Visualization
-   Simulation

------------------------------------------------------------------------

# 四、功能需求

## Module 1: Map Module

实现二维栅格地图 Occupancy Grid Map

0 = free space

1 = obstacle

实现：

class GridMap

功能：

-   load map
-   create random obstacles
-   update obstacles
-   check collision

接口：

bool isObstacle(int x,int y);

void setObstacle(int x,int y);

------------------------------------------------------------------------

## Module 2: Global Planner

实现：

A\* Algorithm

class AStarPlanner

输入：

-   start position
-   goal position

输出：

vector`<Point>`{=html} path

Node:

-   x
-   y
-   g cost
-   h cost
-   parent

支持：

-   4方向搜索
-   8方向搜索

------------------------------------------------------------------------

## Module 3: Vehicle Model

实现车辆运动学模型：

Kinematic Bicycle Model

class Vehicle

State:

-   x
-   y
-   yaw
-   velocity

Control:

-   acceleration
-   steering angle

------------------------------------------------------------------------

## Module 4: Local Planner

实现：

Dynamic Window Approach (DWA)

class DWAPlanner

输入：

-   vehicle state
-   obstacles
-   global path

输出：

-   velocity
-   angular velocity

评价函数：

score = heading + distance + velocity

------------------------------------------------------------------------

## Module 5: Dynamic Obstacles

模拟：

-   pedestrian
-   vehicle

Obstacle:

-   position
-   velocity

支持动态更新

------------------------------------------------------------------------

## Module 6: Visualization

OpenCV显示：

-   Grid Map
-   Obstacles
-   Vehicle
-   Global Path
-   Local Trajectory

------------------------------------------------------------------------

# 五、代码结构

Autonomous_Path_Planner/

src/

    main.cpp

    map/
        GridMap.cpp
        GridMap.h

    planner/
        AStar.cpp
        AStar.h
        DWA.cpp
        DWA.h

    vehicle/
        Vehicle.cpp
        Vehicle.h

    visualization/
        Viewer.cpp
        Viewer.h

CMakeLists.txt

README.md

------------------------------------------------------------------------

# 六、最终效果

Program Start

↓

Generate Map

↓

Generate Obstacles

↓

A\* Global Planning

↓

Vehicle Moving

↓

DWA Avoid Obstacles

↓

Reach Goal

------------------------------------------------------------------------

# 七、工程要求

1.  Object Oriented Programming

2.  Modular Design

3.  Do not put all code in main.cpp

4.  Add English comments

5.  Use Git

6.  Support Windows

------------------------------------------------------------------------

# 八、Extension

Level 2:

-   Hybrid A\*
-   Bezier Curve Smoothing
-   Pure Pursuit Control

Level 3:

-   ROS2 Interface
-   Gazebo Simulation

------------------------------------------------------------------------

# 九、Resume Description

基于 C++ 实现自动驾驶路径规划系统， 设计 A\* 全局路径规划算法与 DWA
局部避障算法， 结合车辆运动学模型完成动态避障与轨迹生成。
