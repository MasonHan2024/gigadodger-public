#pragma once
#include <algorithm>
#include <cmath>

// Relative-motion test for a linear projectile and a moving entity. Positions
// are in tiles, velocities in tiles/second, and time in seconds.
namespace ShotReach {
inline bool Intersects(float px, float py, float ax, float ay, float flightSeconds,
                       float ex, float ey, float evx, float evy, float radius) {
    if (!(flightSeconds > 0.f) || !std::isfinite(flightSeconds) ||
        !std::isfinite(ex) || !std::isfinite(ey) ||
        !std::isfinite(evx) || !std::isfinite(evy) || !(radius > 0.f)) return false;
    const float rx = px - ex, ry = py - ey;
    const float vx = (ax-px)/flightSeconds - evx;
    const float vy = (ay-py)/flightSeconds - evy;
    const float vv = vx*vx + vy*vy;
    const float t = vv > 1.e-8f ? std::clamp(-(rx*vx+ry*vy)/vv, 0.f, flightSeconds) : 0.f;
    const float dx = rx + vx*t, dy = ry + vy*t;
    return dx*dx + dy*dy <= radius*radius;
}
}
