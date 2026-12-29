#pragma once
// Evaluate floor damage after each movement step using
// the square under the player's centre point (integer truncation), when that square's ground has damage,
// no object on it protects from ground damage, and the square's OWN timer says more than 500 ms have
// passed since it last charged (the timer is a field of the square, not of the player: the next
// damaging square charges at once). The path between two frames is not tested by the client; the frames
// fall where they fall, so a segment counts for every square it passes through. An exact corner crossing
// (both coordinates cross a grid line at the same point) passes diagonally, as it does in the client.
#include "ComplexADTypes.h"

#include <cmath>
#include <cstdint>
#include <limits>

namespace ComplexAD::GroundRule {

constexpr float kTimerMs = 500.f;

// Calls fn(tx, ty, u) for every square the segment a -> b enters after the one it starts in, in order;
// u in (0, 1] is where along the segment it is entered. fn returns true to stop. Returns true when stopped.
template <class Fn>
inline bool Entered(Vec2 a, Vec2 b, Fn&& fn)
{
    int x = static_cast<int>(std::floor(a.x)), y = static_cast<int>(std::floor(a.y));
    const int x1 = static_cast<int>(std::floor(b.x)), y1 = static_cast<int>(std::floor(b.y));
    if (x == x1 && y == y1) return false;
    const float dx = b.x - a.x, dy = b.y - a.y;
    const float inf = std::numeric_limits<float>::infinity();
    const int sx = dx > 0.f ? 1 : -1, sy = dy > 0.f ? 1 : -1;
    float tx = dx != 0.f ? ((dx > 0.f ? static_cast<float>(x + 1) : static_cast<float>(x)) - a.x) / dx : inf;
    float ty = dy != 0.f ? ((dy > 0.f ? static_cast<float>(y + 1) : static_cast<float>(y)) - a.y) / dy : inf;
    const float ddx = dx != 0.f ? 1.f / std::fabs(dx) : inf, ddy = dy != 0.f ? 1.f / std::fabs(dy) : inf;
    for (int guard = 0; guard < 64; ++guard) {
        float u;
        if (tx < ty)      { u = tx; x += sx; tx += ddx; }
        else if (ty < tx) { u = ty; y += sy; ty += ddy; }
        else              { u = tx; x += sx; y += sy; tx += ddx; ty += ddy; }   // through the corner point
        if (!(u <= 1.f)) return false;   // past the end (rounding at a grid line)
        if (fn(x, y, u < 0.f ? 0.f : u)) return true;
        if (x == x1 && y == y1) return false;
    }
    return false;
}

inline bool DamagingNow(const Grid& g, int tx, int ty)
{
    return (g(tx, ty) & Movement::TileOccupancy::kTileDamaging) != 0;
}

// A square is damaging at plan time tMs (a timed vent only while it is on).
inline bool DamagingAt(const Grid& g, int index, float tMs)
{
    if (index < 0) return false;
    if (g.hasTimedHazard) return tMs >= g.hazOnMs[index] && tMs < g.hazOffMs[index];
    return (g.flags[index] & Movement::TileOccupancy::kTileDamaging) != 0;
}

// The gate of Safe Walk, one test for the search and for the frame executor: the segment passes through
// a damaging square (the end square included).
inline bool Crosses(const Grid& g, Vec2 a, Vec2 b)
{
    if (!g.valid) return false;
    return Entered(a, b, [&](int tx, int ty, float) { return DamagingNow(g, tx, ty); });
}

// The corner hop. The client tests only where a frame ends, so the player can go from a safe square to the
// safe square diagonally across a corner whose other two squares are damaging: it lines up just short of
// the corner point, and the next frame's step puts it just past it. Every position issued is inside one of
// the two safe squares; the line between two frames is not something the client looks at.
// kCornerEps is how far from the corner, on both axes, the two positions are: 40 times the spacing of
// floats at coordinate 2048.
constexpr float kCornerEps = 0.01f;
// A step `delta` from `from` that heads across such a corner: `out` is where this frame goes instead (the
// point past the corner when the step reaches it, else as far as the step goes towards the point short of
// it). False when there is no such corner in that direction, or the step is too short to do either.
// R11k release 5, `walls`: a side square may also be closed by a wall or an object on it (blocked, not FullOccupy:
// the game's own test is the point under the centre, Movement::Collision, so the same two positions pass; next
// to a FullOccupy object its half-tile rule refuses them). Used only for the keys-held corner, never in the search.
inline bool CornerStep(const Grid& g, Vec2 from, Vec2 delta, Vec2& out, bool* crosses = nullptr, bool walls = false)
{
    if (crosses) *crosses = false;
    if (!g.valid || !g.cornerCross || delta.x == 0.f || delta.y == 0.f || !(from.x >= 0.f) || !(from.y >= 0.f)) return false;
    const int ax = static_cast<int>(from.x), ay = static_cast<int>(from.y);
    const int sx = delta.x > 0.f ? 1 : -1, sy = delta.y > 0.f ? 1 : -1;
    using namespace Movement::TileOccupancy;
    const uint8_t here = g(ax, ay), there = g(ax + sx, ay + sy);
    if (!(here & kTileKnown) || (here & kTileDamaging) || !(there & kTileKnown) || (there & (kTileDamaging | kTileBlocked | kTileFullOcc))) return false;
    const auto closed = [&](int tx, int ty) {
        const uint8_t f = g(tx, ty);
        return (f & kTileDamaging) != 0 || (walls && (f & kTileBlocked) != 0 && (f & kTileFullOcc) == 0);
    };
    if (walls && (here & kTileBlocked)) return false;
    if (!closed(ax + sx, ay) || !closed(ax, ay + sy)) return false;   // an open side needs no hop
    const float kx = static_cast<float>(sx > 0 ? ax + 1 : ax), ky = static_cast<float>(sy > 0 ? ay + 1 : ay);
    const Vec2 land{ kx + sx * kCornerEps, ky + sy * kCornerEps }, shortOf{ kx - sx * kCornerEps, ky - sy * kCornerEps };
    if (static_cast<int>(land.x) != ax + sx || static_cast<int>(land.y) != ay + sy) return false;       // the float is not in the far square
    if (static_cast<int>(shortOf.x) != ax || static_cast<int>(shortOf.y) != ay) return false;           // nor the near point in this one
    const float step2 = delta.x * delta.x + delta.y * delta.y;
    const float lx = land.x - from.x, ly = land.y - from.y;
    if (lx * lx + ly * ly <= step2) { out = land; if (crosses) *crosses = true; return true; }
    const float vx = shortOf.x - from.x, vy = shortOf.y - from.y, len2 = vx * vx + vy * vy;
    if (len2 < 1e-10f) return false;   // lined up, and the step cannot reach across: wait for a longer frame
    const float u = len2 <= step2 ? 1.f : std::sqrt(step2 / len2);
    out = { from.x + vx * u, from.y + vy * u };
    if (static_cast<int>(out.x) != ax || static_cast<int>(out.y) != ay) return false;
    return true;
}

// The squares that charged within the last 500 ms of a plan, by grid index.
struct Timers {
    int32_t idx[4] = { -1, -1, -1, -1 };
    float at[4] = { 0.f, 0.f, 0.f, 0.f };
    uint8_t next = 0;
    // The player is on square `index` at plan time tMs. True when the square charges now.
    bool Charge(int32_t index, float tMs)
    {
        for (int k = 0; k < 4; ++k) {
            if (idx[k] != index) continue;
            if (!(tMs - at[k] > kTimerMs)) return false;
            at[k] = tMs;
            return true;
        }
        idx[next] = index; at[next] = tMs; next = static_cast<uint8_t>((next + 1) & 3);
        return true;
    }
    void Seed(const Grid& g)
    {
        for (int i = 0; i < g.chargedCount && i < 4; ++i) {
            const int index = g.Index(g.chargedTx[i], g.chargedTy[i]);
            if (index < 0 || !(g.chargedAgeMs[i] >= 0.f) || g.chargedAgeMs[i] > kTimerMs) continue;
            idx[next] = index; at[next] = -g.chargedAgeMs[i]; next = static_cast<uint8_t>((next + 1) & 3);
        }
    }
};

// The damage one charge of the square does, or 0 when it is not known.
inline float Damage(const Grid& g, int tx, int ty)
{
    const int x = tx - g.nearTx0, y = ty - g.nearTy0;
    if (x >= 0 && y >= 0 && x < 5 && y < 5 && g.nearDamage[y * 5 + x] > 0) return static_cast<float>(g.nearDamage[y * 5 + x]);
    return static_cast<float>(g.groundDamage);
}

// One step of a plan from p0 (plan time t0) to p1 (plan time t1): calls charge(tx, ty, tMs) for every
// square that charges. Squares entered on the way charge when entered; the square stood on charges again
// each time its timer runs out.
template <class Fn>
inline void Step(const Grid& g, Timers& timers, Vec2 p0, Vec2 p1, float t0, float t1, Fn&& charge)
{
    if (!g.valid) return;
    auto visit = [&](int tx, int ty, float tMs) {
        const int index = g.Index(tx, ty);
        if (!DamagingAt(g, index, tMs)) return;
        if (timers.Charge(index, tMs)) charge(tx, ty, tMs);
    };
    Entered(p0, p1, [&](int tx, int ty, float u) { visit(tx, ty, t0 + (t1 - t0) * u); return false; });
    visit(static_cast<int>(std::floor(p1.x)), static_cast<int>(std::floor(p1.y)), t1);
}

} // namespace ComplexAD::GroundRule
