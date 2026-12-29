#pragma once
// Use the last observed anchor. The lantern support radius is two tiles.
#include "ComplexADTypes.h"
#include "ComplexADServerPos.h"
#include <algorithm>
#include <cmath>

namespace ComplexAD::Follow {

constexpr float kLanternHealTiles = 2.0f;   // measured reach of the lantern's Healing (see above)
constexpr float kLanternStandTiles = kLanternStandDefault;   // rel-64: where the player is to stand: right on the lantern's known place, so that its next step (0.3 to 0.8 tiles a tick) still leaves it inside the 2.0
constexpr float kLanternOldDisc   = 3.0f;
constexpr float kLanternOldLeadMs = 300.f;  // release 9: anchor = position + velocity x this
constexpr float kLanternNominal   = 1.2f;   // Goal::radius the lantern anchor has always carried (Core widens it to the rule's radius)
constexpr float kMinRadius        = 0.05f;  // followEntityRadius 0 ("stay on the player"): the smallest radius that is not a point
constexpr float kMaxRadius        = 30.f;
constexpr float kDefaultRadius    = 3.f;

inline char Lower(char c) { return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c; }

// The part of `s` before its first comma (the server appends ",xxxx" tags to a name), without blanks at either end.
inline void NamePart(const char* s, const char*& begin, const char*& end)
{
    begin = end = s ? s : "";
    if (!s) return;
    while (*begin == ' ' || *begin == '\t') ++begin;
    end = begin;
    while (*end && *end != ',') ++end;
    while (end > begin && (end[-1] == ' ' || end[-1] == '\t')) --end;
}

// Exact match, letter case ignored, of the two names up to their first comma. No substring match; an empty name
// matches nothing.
inline bool NameMatches(const char* objectName, const char* wanted)
{
    const char *a0, *a1, *b0, *b1;
    NamePart(objectName, a0, a1);
    NamePart(wanted, b0, b1);
    if (a0 == a1 || b0 == b1 || a1 - a0 != b1 - b0) return false;
    for (; a0 != a1; ++a0, ++b0) if (Lower(*a0) != Lower(*b0)) return false;
    return true;
}

// followEntityRadius as the planner uses it.
inline float Radius(float tiles)
{
    if (!std::isfinite(tiles)) return kDefaultRadius;
    return tiles < kMinRadius ? kMinRadius : tiles > kMaxRadius ? kMaxRadius : tiles;
}

// The anchor on a followed player standing at `pos` (its object position this frame).
inline Goal PlayerAnchor(Vec2 pos, float radiusTiles)
{
    Goal g{};
    g.has = true; g.pos = pos; g.vel = {}; g.radius = Radius(radiusTiles); g.weight = 1.f;
    return g;
}

// Auto Follow outranks whatever anchor was built before it (the lantern), but only while it is active and the named
// player was found among the client's objects this frame; otherwise `anchor` is left as it is. Returns Snapshot::anchorFollow.
inline bool Select(Goal& anchor, bool followActive, bool found, Vec2 pos, float radiusTiles)
{
    if (!followActive || !found) return false;
    anchor = PlayerAnchor(pos, radiusTiles);
    return true;
}

inline Goal LanternAnchor(Vec2 drawn, Vec2 vel, bool haveTick, Vec2 tick, bool led, int* source = nullptr)
{
    Goal g{};
    g.has = true; g.radius = kLanternNominal; g.weight = 1.f;
    if (led) {
        g.pos = Add(drawn, Mul(vel, kLanternOldLeadMs)); g.vel = vel;
        if (source) *source = 2;
        return g;
    }
    const bool useTick = haveTick && ServerPos::Usable(drawn, tick.x, tick.y);
    g.pos = useTick ? tick : drawn; g.vel = {};
    if (source) *source = useTick ? 1 : 0;
    return g;
}

constexpr float kUnit       = 4096.f;
constexpr int   kNearLevels = 16;      // the plan's end: quarter tiles for the first four tiles outside,
constexpr int   kFarLevels  = 60;      // then whole tiles (it still has a slope 64 tiles out)
constexpr float kLift       = 524288.f; // > kUnit x (40 levels of a 2 s plan, rel-64, + kNearLevels + kFarLevels) = 475,136

inline int EndLevels(float outsideTiles)
{
    if (!(outsideTiles > 0.f)) return 0;
    if (outsideTiles <= 4.f) return std::min(kNearLevels, static_cast<int>(std::ceil(outsideTiles * 4.f)));
    return kNearLevels + std::min(kFarLevels, static_cast<int>(std::ceil(outsideTiles - 4.f)));
}

} // namespace ComplexAD::Follow
