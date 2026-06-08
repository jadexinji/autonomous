#pragma once

#include "common.h"

#include <string>
#include <vector>

class GridMap {
public:
    GridMap(int width, int height);

    static GridMap loadFromFile(const std::string& filePath);

    int width() const;
    int height() const;

    bool inBounds(int x, int y) const;
    bool isObstacle(int x, int y) const;
    bool isFree(int x, int y) const;

    void setObstacle(int x, int y);
    void clearCell(int x, int y);
    void addRectangle(int x0, int y0, int x1, int y1);
    void generateRandomObstacles(double obstacleRate, unsigned int seed);

private:
    int width_;
    int height_;
    std::vector<std::vector<int>> cells_;
};
