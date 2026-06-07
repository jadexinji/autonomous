#pragma once

struct Obstacle {
    double x = 0.0;
    double y = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    double radius = 0.6;

    void update(double dt, int mapWidth, int mapHeight);
};
