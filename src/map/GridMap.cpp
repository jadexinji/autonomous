#include "map/GridMap.h"

#include <algorithm>
#include <fstream>
#include <stdexcept>
#include <random>
#include <string>
#include <vector>

GridMap::GridMap(int width, int height)
    : width_(width), height_(height), cells_(height, std::vector<int>(width, 0)) {}

GridMap GridMap::loadFromFile(const std::string& filePath) {
    std::ifstream file(filePath);
    if (!file) {
        throw std::runtime_error("Failed to open map file: " + filePath);
    }

    std::vector<std::string> rows;
    std::string line;
    while (std::getline(file, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (!line.empty()) {
            rows.push_back(line);
        }
    }

    if (rows.empty()) {
        throw std::runtime_error("Map file is empty: " + filePath);
    }

    const int width = static_cast<int>(rows.front().size());
    const int height = static_cast<int>(rows.size());
    GridMap map(width, height);

    for (int y = 0; y < height; ++y) {
        if (static_cast<int>(rows[y].size()) != width) {
            throw std::runtime_error("Map file has inconsistent row widths: " + filePath);
        }

        for (int x = 0; x < width; ++x) {
            if (rows[y][x] == '1') {
                map.setObstacle(x, y);
            } else if (rows[y][x] != '0') {
                throw std::runtime_error("Map file contains unsupported character: " + filePath);
            }
        }
    }

    return map;
}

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
