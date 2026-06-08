#pragma once

#include "common.h"
#include "obstacle/Obstacle.h"

#include <string>
#include <vector>

struct SimulationConfig {
    std::string mapFile = "maps/demo_map.txt";
    Point start{2, 2};
    Point goal{56, 26};
    double dt = 0.2;
    int maxSteps = 1200;
    double goalTolerance = 0.9;
    std::vector<Obstacle> obstacles;

    static SimulationConfig loadFromFile(const std::string& filePath);
};
