#pragma once
#include "ComplexADStandOn.h"
#include <algorithm>
#include <vector>

namespace ComplexAD::OwnBox {

constexpr float kHalf = kOwnBoxHalf;   // the client's hit square

constexpr int32_t kShootsElsewhere[] = { 36484 };
inline bool StartsOnItself(int32_t type) { return std::find(std::begin(kShootsElsewhere), std::end(kShootsElsewhere), type) == std::end(kShootsElsewhere); }

struct Source { int32_t id = 0, type = 0; Vec2 pos{}; float hitCost = 0.f; bool fired = false; };   // hitCost: what one of its shots costs (recorded, not charged)

// Only those the player can reach inside the window, nearest first.
inline void InReach(const Snapshot& s, std::vector<Source>& from, Vec2 player, float speedPerMs)
{
    const float speed = speedPerMs > 0.f && std::isfinite(speedPerMs) ? speedPerMs : StandOn::kUnknownSpeedPerMs;
    const float reach = speed * kStepMs * static_cast<float>(s.steps) + kHalf;
    const auto ahead = [&](const Source& q) { return std::max(std::fabs(q.pos.x - player.x), std::fabs(q.pos.y - player.y)); };
    from.erase(std::remove_if(from.begin(), from.end(), [&](const Source& q) { return !Finite(q.pos) || ahead(q) > reach; }), from.end());
    std::sort(from.begin(), from.end(), [&](const Source& a, const Source& b) { const float x = ahead(a), y = ahead(b); return x != y ? x < y : a.id < b.id; });
}

// The nearest kMaxOwnBoxes of those in reach. ownBoxLeftOut says how many the limit dropped.
inline int Append(Snapshot& s, std::vector<Source>& from, Vec2 player, float speedPerMs)
{
    s.ownBoxCount = 0;
    InReach(s, from, player, speedPerMs);
    for (const Source& q : from) {
        if (s.ownBoxCount >= kMaxOwnBoxes) break;
        if (!s.ownBoxCount) s.ownBoxLo = s.ownBoxHi = q.pos;
        s.ownBoxLo = { std::min(s.ownBoxLo.x, q.pos.x), std::min(s.ownBoxLo.y, q.pos.y) };
        s.ownBoxHi = { std::max(s.ownBoxHi.x, q.pos.x), std::max(s.ownBoxHi.y, q.pos.y) };
        s.ownBox[s.ownBoxCount++] = { q.id, q.type, q.pos, q.hitCost, q.fired };
    }
    s.ownBoxLeftOut = static_cast<int>(from.size()) - s.ownBoxCount;
    return s.ownBoxCount;
}

inline bool Inside(Vec2 p, Vec2 centre) { return std::fabs(p.x - centre.x) < kHalf && std::fabs(p.y - centre.y) < kHalf; }

// The part (0..1) of the straight walk a -> b that lies inside the square round `centre`.
inline float ShareInside(Vec2 a, Vec2 b, Vec2 centre)
{
    float u0 = 0.f, u1 = 1.f;
    const float from[2] = { a.x - centre.x, a.y - centre.y }, d[2] = { b.x - a.x, b.y - a.y };
    for (int i = 0; i < 2; ++i) {
        if (std::fabs(d[i]) < 1e-9f) { if (std::fabs(from[i]) >= kHalf) return 0.f; continue; }
        const float p = (-kHalf - from[i]) / d[i], q = (kHalf - from[i]) / d[i];
        u0 = std::max(u0, std::min(p, q)); u1 = std::min(u1, std::max(p, q));
    }
    return std::max(0.f, u1 - u0);
}

// The part of the walk that is inside any of them. Places that overlap count once: the largest single share.
inline float ShareInside(const Snapshot& s, Vec2 a, Vec2 b)
{
    if (std::max(a.x, b.x) <= s.ownBoxLo.x - kHalf || std::min(a.x, b.x) >= s.ownBoxHi.x + kHalf ||
        std::max(a.y, b.y) <= s.ownBoxLo.y - kHalf || std::min(a.y, b.y) >= s.ownBoxHi.y + kHalf) return 0.f;
    float share = 0.f;
    for (int i = 0; i < s.ownBoxCount && share < 1.f; ++i) share = std::max(share, ShareInside(a, b, s.ownBox[i].pos));
    return share;
}

// Do the held keys walk the player onto one? `path`: where they lead, one point per step. One the player already stands on
// counts only when the keys do not lead out of it within the same time: leaving is never held up.
inline bool WalksOnto(const Snapshot& s, const Vec2* path, int count, float withinMs)
{
    const int last = std::min(count - 1, static_cast<int>(withinMs / kStepMs));
    if (last < 1) return false;
    for (int i = 0; i < s.ownBoxCount; ++i) {
        const Vec2 c = s.ownBox[i].pos;
        bool out = !Inside(path[0], c);
        for (int k = 1; k <= last; ++k) {
            if (out && ShareInside(path[k - 1], path[k], c) > 0.f) return true;
            out = out || !Inside(path[k], c);
        }
        if (!out) return true;
    }
    return false;
}

} // namespace ComplexAD::OwnBox
