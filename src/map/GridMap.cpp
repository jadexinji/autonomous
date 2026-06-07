#include "map/GridMap.h"

#include <algorithm>
#include <random>

GridMap::GridMap(int width, int height)
    : width_(width), height_(height), cells_(height, std::vector<int>(width, 0)) {}

int GridMap::width() const {
    return width_;
}

int GridMap::height() const {
    return height_;
}

bool GridMap::inBounds(int x, int y) const {
    return x >= 0 && x < width_ && y >= 0 && y < height_;
}

bool GridMap::isObstacle(int x, int y) const {
    if (!inBounds(x, y)) {
        return true;
    }
    return cells_[y][x] == 1;
}

bool GridMap::isFree(int x, int y) const {
    return inBounds(x, y) && !isObstacle(x, y);
}

void GridMap::setObstacle(int x, int y) {
    if (inBounds(x, y)) {
        cells_[y][x] = 1;
    }
}

void GridMap::clearCell(int x, int y) {
    if (inBounds(x, y)) {
        cells_[y][x] = 0;
    }
}

void GridMap::addRectangle(int x0, int y0, int x1, int y1) {
    const int minX = std::max(0, std::min(x0, x1));
    const int maxX = std::min(width_ - 1, std::max(x0, x1));
    const int minY = std::max(0, std::min(y0, y1));
    const int maxY = std::min(height_ - 1, std::max(y0, y1));

    for (int y = minY; y <= maxY; ++y) {
        for (int x = minX; x <= maxX; ++x) {
            setObstacle(x, y);
        }
    }
}

void GridMap::generateRandomObstacles(double obstacleRate, unsigned int seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> dist(0.0, 1.0);

    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            cells_[y][x] = dist(rng) < obstacleRate ? 1 : 0;
        }
    }
}
