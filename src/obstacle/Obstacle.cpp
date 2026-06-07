#include "obstacle/Obstacle.h"

void Obstacle::update(double dt, int mapWidth, int mapHeight) {
    x += vx * dt;
    y += vy * dt;

    if (x < 1.0 || x > mapWidth - 2.0) {
        vx = -vx;
        x += vx * dt;
    }
    if (y < 1.0 || y > mapHeight - 2.0) {
        vy = -vy;
        y += vy * dt;
    }
}
