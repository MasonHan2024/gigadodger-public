#pragma once
#include <cstdint>
#include "ComplexADTypes.h"

namespace ComplexAD::TickLog {

struct Entry {
    uint8_t trialId=0;
    float updateMs = 0.f;   // this tick's update interval
    float driftIn = -1.f;   // start position vs the previous tick's move target (tiles); -1 = no previous target
    float dirX = 0.f, dirY = 0.f;   // planner heading (output dir)
    float cmdX = 0.f, cmdY = 0.f;   // move target - start position (tiles)
    uint8_t keys = 0, decision = 0, moved = 0;
    // rel-30 (ComplexADCore.h FrameDiag / AltPlan): why this update did what it did.
    uint8_t branch = 0, step = 0, replace = 0;   // FrameTarget's return, StepMove's refusal bits, origin = last target
    uint8_t width = 0, widthRule = 0, widened = 0, planKept = 0, budgetLimited = 0, stale = 0;
    // widthRule: what the budget rule (AdaptBeam) did after this solve: 0 left the width, 1 solve over 1.5 x budget: -4,
    // 2 average over budget: -1, 3 average under half the budget: +1, 4 not run (nothing evaluated / keys-only solve)
    float solveMs = 0.f, emaMs = 0.f, budgetMs = 0.f, phaseMs = 0.f;
    int   evaluated = 0, evaluatedAll = 0, diagUs = -1;
    uint32_t awayUid = 0; float awayDist = -1.f;   // the nearest shot slower than the player ("away" runs straight from it)
    struct Key { int8_t valid = 0; int hits = 0; float firstHitMs = 0.f, minMargin = 0.f; CostBreakdown c{}; };
    Key plan[4]{};   // 0 the plan chosen, 1 stand, 2 straight away from that shot, 3 straight toward the aim target
};
constexpr int kMax = 16;
struct Buffer {
    Entry e[kMax]{};
    int n = 0;
    uint32_t overflow = 0;   // ticks dropped because no frame was recorded for a while (the newest is kept)
    void Push(const Entry& x) { if (n < kMax) e[n++] = x; else { ++overflow; e[kMax - 1] = x; } }
    void Clear() { n = 0; overflow = 0; }
};
inline Buffer& Pending() { static Buffer b; return b; }

} // namespace ComplexAD::TickLog
