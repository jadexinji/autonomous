# Autonomous Path Planner

A C++17 autonomous vehicle path planning demo with A* global planning, DWA local obstacle avoidance, a simple vehicle model, dynamic obstacles, and OpenCV visualization.

## Requirements

- CMake
- OpenCV
- C++17 compiler

On macOS with Homebrew:

```bash
brew install cmake opencv
```

## Build

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH=/opt/homebrew
cmake --build build
```

## Run

```bash
./build/autonomous_planner
```

Press `q` or `Esc` to close the window.

## Resume Description

Implemented an autonomous vehicle path planning simulation system in C++17, including occupancy grid mapping, A* global path planning, DWA local dynamic obstacle avoidance, a simplified vehicle motion model, and OpenCV-based trajectory visualization.
