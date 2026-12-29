#pragma once
#include "ComplexADTypes.h"
#include <cmath>

namespace ComplexAD::ServerPos {

// A target farther than this from the drawn body is not one tick of travel
// (22 tiles/s, the fastest recorded dash, over 200 ms): object reuse, an
// unwritten field, a teleport the drawn copy has not taken. Keep the drawn one.
constexpr float kMaxLeadTiles = 4.5f;

inline bool Usable(Vec2 drawn, float tx, float ty)
{
    if (!std::isfinite(tx) || !std::isfinite(ty) || (tx == 0.f && ty == 0.f)) return false;
    const float dx = tx - drawn.x, dy = ty - drawn.y;
    return dx * dx + dy * dy <= kMaxLeadTiles * kMaxLeadTiles;
}

// The position the dodge treats the enemy as standing at.
inline Vec2 Choose(Vec2 drawn, bool haveTarget, float tx, float ty)
{
    return haveTarget && Usable(drawn, tx, ty) ? Vec2{ tx, ty } : drawn;
}

} // namespace ComplexAD::ServerPos
