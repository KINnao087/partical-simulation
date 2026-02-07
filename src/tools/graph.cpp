#include "graph.h"

#include <cmath>

Vector2 moveAlong(Vector2 p, Vector2 dir, float k) {
    float len = std::sqrt(dir.x*dir.x + dir.y*dir.y);
    if (len < 1e-8f) return p;
    return { p.x + dir.x / len * k,
             p.y + dir.y / len * k };
}

float dist(Vector2 a, Vector2 b) {
    float dx = a.x - b.x;
    float dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

