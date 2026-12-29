#pragma once
// R11k: a shot that already covers the player.
//
// From R11k a shot stays in the plan for as long as the client holds it, whether or not it has hit the
// player (up to R11j the planner dropped it on its own guess that it had "spent" its hit, and dropped
// live shots with it). The reason for that guess was real: a shot sitting on the player is a hit at
// step 0 of every plan, whatever the plan does, so every plan read as a hit and the planner stopped
// telling them apart. The answer here is not to remove the shot but to stop counting the part no move
// can change: the shot starts to count at the first step at which the player, walking flat out, could
// be outside its box. Before that step the overlap is the same in every plan; from that step on, a plan
// that leaves is clear of it and a plan that stays is hit, so leaving ranks first and every other shot
// still counts in full.
#include "ComplexADTypes.h"
#include <algorithm>
#include <cmath>

namespace ComplexAD::StandOn {

constexpr float kUnknownSpeedPerMs = 0.006f;   // walk speed when the player's is unreadable

// Could a player `cheb` (Chebyshev) from the centre of a box of half-extent `half` be outside it after
// walking `walked` tiles? Outside already: yes.
inline bool CanBeOutside(float cheb, float half, float walked)
{
    if (!std::isfinite(cheb) || !std::isfinite(half)) return true;
    return cheb > half || walked >= half - cheb;
}

// First step at which shot `idx` can be avoided by a player now at `player`. 0 for any shot that does
// not cover the player now. Never past lastStep: a shot the player cannot leave in its whole life
// keeps its last step.
inline int FirstAvoidableStep(const Snapshot& s, int idx, Vec2 player, float speedPerMs)
{
    const Projectile& p = s.projectiles[idx];
    if (p.beam) return p.firstStep;   // a beam: Core::StandOnBeams, after the Kogbold tracker has read it
    const float speed = speedPerMs > 0.f && std::isfinite(speedPerMs) ? speedPerMs : kUnknownSpeedPerMs;
    int k = std::max(0, p.firstStep);
    for (; k < p.lastStep; ++k) {
        const Vec2 d = Sub(s.shotPos[k][idx], player);
        if (CanBeOutside(std::max(std::fabs(d.x), std::fabs(d.y)), p.half, speed * kStepMs * static_cast<float>(k))) break;
    }
    return k;
}

} // namespace ComplexAD::StandOn
