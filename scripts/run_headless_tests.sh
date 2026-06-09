#!/usr/bin/env bash
set -euo pipefail

cmake --build build

./build/autonomous_planner --headless --config config/demo_config.txt
./build/autonomous_planner --headless --config config/no_dynamic_obstacle.txt
./build/autonomous_planner --headless --config config/narrow_passage.txt
./build/slam_icp_demo --headless --snapshot /tmp/slam_icp_demo.png

if ./build/autonomous_planner --headless --config config/blocked_goal.txt; then
    echo "blocked_goal scenario unexpectedly found a path"
    exit 1
else
    echo "blocked_goal scenario correctly failed to find a path"
fi
