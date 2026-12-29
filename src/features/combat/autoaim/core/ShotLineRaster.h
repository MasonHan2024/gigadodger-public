#pragma once
#include <cmath>
#include <cstdint>
#include <limits>

namespace ShotPath {
enum class Status { Clear, Blocked, Unknown };

// Supercover traversal. Unknown ground is never interpreted as clear; an
// object's own destination square may block shots but is not an obstacle in
// front of that object. The callback returns the actual terrain flag byte.
template<class FlagsAt>
Status Line(float ax, float ay, float bx, float by, FlagsAt flagsAt,
            uint8_t knownBit, uint8_t shotBlockBit) {
    if (!std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(bx) ||
        !std::isfinite(by) || std::fabs(ax) > 32760.f || std::fabs(ay) > 32760.f ||
        std::fabs(bx) > 32760.f || std::fabs(by) > 32760.f) return Status::Unknown;
    const float dx = bx-ax, dy = by-ay;
    if (dx*dx + dy*dy > 64.f*64.f) return Status::Unknown;
    int x = static_cast<int>(std::floor(ax)), y = static_cast<int>(std::floor(ay));
    const int endX = static_cast<int>(std::floor(bx)), endY = static_cast<int>(std::floor(by));
    if (!(flagsAt(x,y) & knownBit) || !(flagsAt(endX,endY) & knownBit)) return Status::Unknown;
    const int sx = (dx > 0.f) - (dx < 0.f), sy = (dy > 0.f) - (dy < 0.f);
    const float inf = std::numeric_limits<float>::infinity();
    const float stepX = sx ? 1.f/std::fabs(dx) : inf;
    const float stepY = sy ? 1.f/std::fabs(dy) : inf;
    float tx = sx ? ((sx > 0 ? x+1.f : static_cast<float>(x))-ax)/dx : inf;
    float ty = sy ? ((sy > 0 ? y+1.f : static_cast<float>(y))-ay)/dy : inf;
    auto check = [&](int cx, int cy) {
        if (cx == endX && cy == endY) return Status::Clear;
        const uint8_t f = flagsAt(cx,cy);
        if (f & shotBlockBit) return Status::Blocked;
        return (f & knownBit) ? Status::Clear : Status::Unknown;
    };
    for (int iter=0; (x != endX || y != endY) && iter < 256; ++iter) {
        if (std::fabs(tx-ty) < 1.e-7f) {
            const Status a = check(x+sx,y), b = check(x,y+sy);
            if (a == Status::Blocked || b == Status::Blocked) return Status::Blocked;
            if (a == Status::Unknown || b == Status::Unknown) return Status::Unknown;
            x += sx; y += sy; tx += stepX; ty += stepY;
        } else if (tx < ty) { x += sx; tx += stepX; }
        else { y += sy; ty += stepY; }
        const Status status = check(x,y);
        if (status != Status::Clear) return status;
    }
    return (x == endX && y == endY) ? Status::Clear : Status::Unknown;
}
}
