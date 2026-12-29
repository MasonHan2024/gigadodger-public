#pragma once
#include "ComplexADCore.h"

// Ferrus, Advanced Kogbold Steamworks. Match the attack, not object IDs:
// opposing stationary 40-tile beams from rails 30 tiles apart, a third
// downward beam, then more markers on the same lines. The recording has
// 39 lines. First warning -> first pulse 1156..1250 ms, last <=2328 ms.
// Hold one finite hazard per line, including short gaps between pulses.
namespace ComplexAD { namespace Kogbold {
constexpr uint64_t kArmMs = 1050;       // ~100 ms before earliest measured pulse
constexpr uint64_t kEndMs = 2650;       // includes the last visible pulse
constexpr uint64_t kGapMs = 450;
constexpr float kPulseMs = 200.f;
constexpr float kReserveMs = 400.f;

class Tracker {
    struct Line {
        Vec2 origin{}, dir{};
        uint64_t start = 0, last = 0, firstLive = 0;
        float truth = 0.f, half = 0.f, cost = 0.f;
        int slot = -1;
        bool repeated = false, matched = false;
    };
    Line lines[3]{};
    uint64_t now = 0, barrageUntil = 0;

    static int Role(const Projectile& p) {
        if (!p.beam || p.firstStep != 0 || p.lastStep < 1 ||
            !(std::fabs(p.beamLen - 40.f) < 0.01f && p.speed < 0.00001f &&
              std::fabs(p.truthHalf - 0.5f) < 0.01f)) return -1;
        const Vec2 d = p.beamDir;
        if (LenSq(Sub(d,{1,0})) < 1e-6f) return 0;
        if (LenSq(Sub(d,{-1,0})) < 1e-6f) return 1;
        if (LenSq(Sub(d,{0,1})) < 1e-6f) return 2;
        return -1;
    }
    static bool Together(const Line& a, const Line& b) {
        return a.start && b.start && std::max(a.start,b.start)-std::min(a.start,b.start) <= 400;
    }
public:
    void Begin(uint64_t tick) {
        if (tick < now) *this = Tracker{};
        now = tick;
        for (Line& l : lines) {
            if (now > l.last + kGapMs || now >= l.start + kEndMs) l = {};
            l.slot = -1;
            l.cost = 0.f;
        }
    }

    // Called in admission order, before projectileCount is advanced. Only
    // coalesce duplicates of an already confirmed line. A real damage
    // observation always makes the representative live immediately.
    bool Keep(const Snapshot& s, int i, uint64_t spawn) {
        const Projectile& p = s.projectiles[i];
        const int role = Role(p);
        if (role < 0 || !spawn || spawn > now) return true;
        const Vec2 q = s.shotPos[0][i];
        if (!Finite(q) || LenSq(Sub(q,s.shotPos[p.lastStep][i])) > 0.001f) return true;
        Line& l = lines[role];
        if (!l.start) {
            if (now-spawn > kGapMs) return true;
            l.origin = q;
            l.dir = p.beamDir;
            l.start = spawn;
            l.truth = p.truthHalf;
            l.half = p.half;
        }
        if (LenSq(Sub(q,l.origin)) > 0.0025f) return true;
        l.last = now;
        if (spawn < l.start && now-spawn <= kGapMs) l.start = spawn;
        if (spawn >= l.start+100 && spawn <= l.start+400) l.repeated = true;
        if (!p.harmless) {
            if (!l.firstLive) l.firstLive = now;
            l.cost = std::max(l.cost, p.hitCost);
        }
        if (l.slot < 0) l.slot = i;
        else if (l.matched) return false;
        return true;
    }

    void Finish(Snapshot& s, float hp, float maxHp) {
        Line &left = lines[0], &right = lines[1], &down = lines[2];
        if (Together(left,right) && std::fabs(right.origin.x-left.origin.x-30.f) < 0.2f &&
            std::fabs(left.origin.y-right.origin.y) < 30.f && left.repeated && right.repeated) {
            left.matched = right.matched = true;
            if (Together(left,down) && down.origin.x >= left.origin.x && down.origin.x <= right.origin.x &&
                down.origin.y <= std::min(left.origin.y,right.origin.y) &&
                down.origin.y+40.f >= std::max(left.origin.y,right.origin.y))
                down.matched = true;
        }
        for (Line& l : lines) {
            if (!l.matched) continue;
            // Do not project a cancelled warning through a missing firing phase.
            if (l.slot < 0 && !l.firstLive && now > l.last+250) continue;
            barrageUntil = now+4000;
            const uint64_t fire = l.firstLive ? l.firstLive : l.start+kArmMs;
            const uint64_t end = l.firstLive ? std::min(l.start+kEndMs,l.firstLive+1450) : l.start+kEndMs;
            if (now >= end) continue;
            const int first = fire <= now ? 0 : static_cast<int>((fire-now)/kStepMs);
            const int last = std::min(s.steps,static_cast<int>(std::ceil((end-now)/kStepMs)));
            if (last <= first) continue;
            int i = l.slot;
            if (i < 0) {
                if (s.projectileCount >= kMaxProjectiles) { s.limited = true; continue; }
                i = s.projectileCount++;
                s.projectiles[i] = {};
                s.shotProvenance[i] = {};
            }
            Projectile& p = s.projectiles[i];
            p.beam = p.pulseBeam = true;
            p.harmless = false;
            p.beamLen = 40.f;
            p.beamDir = l.dir;
            p.speed = 0.f;
            p.truthHalf = l.truth;
            p.half = l.half;
            p.hitCost = l.cost > 0.f ? l.cost :
                Core::DamageCost(&l == &down ? 204.f : 150.f, true, 0.f, hp, maxHp);
            p.firstStep = first;
            p.lastStep = last;
            p.finalStepFraction = 1.f;
            for (int k = 0; k <= s.steps; ++k) s.shotPos[k][i] = l.origin;
            Core::FinalizeProjectile(s,i);
        }
        s.kogboldBarrage = now < barrageUntil;
    }
};
} } // namespace ComplexAD::Kogbold
