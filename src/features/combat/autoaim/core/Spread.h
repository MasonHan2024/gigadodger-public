#pragma once
#include "features/combat/autoaim/core/WeaponProfile.h"
#include "features/combat/autoaim/core/ShotLineRaster.h"
#include "features/movement/sensors/TileOccupancy.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

// A single trigger, a single intended victim. Never count repeated samples of
// one projectile as more damage. All distances in tiles, all times in seconds.
namespace Spread {
constexpr float rad = 0.01745329252f;
constexpr int maxRays = 10;
struct Point { float x, y; };
struct Body { Point pos, velocity; float radius; };
struct Ray {
    float degrees, lateral, forward;
    int low, high;
    bool armorPiercing;
};
struct Pattern {
    int types = 1, count = 0;
    float speed = 0, lifetime = 0, amplitude = 0, sweep = 0;
    bool multiHit = false, protectCenter = false;
    Ray rays[maxRays]{};
};

// Small reviewed subset of objects.xml (6D78C035). Only simultaneous
// groups with the same speed and lifetime. A pattern sequence or burst is
// not a collection of simultaneous shots. Angles are relative to the aim.
inline Pattern Catalog(int type) {
    Pattern p;
    auto add = [&](int count, float gap, int lo, int hi, bool pierce = false,
                   float angle = 0, float lateral = 0, float forward = 0) {
        for (int i = 0; i < count; ++i)
            p.rays[p.count++] = {angle + (i - (count-1)*.5f)*gap, lateral, forward, lo, hi, pierce};
    };
    switch (type) {
    case 0xc03: case 0x6f7: case 0x16d7: case 0xcfc2: // EP, shiny, Iceblast, retro
        p.speed = 11; p.lifetime = .364f; p.amplitude = .15f;
        p.sweep = 18; // one unique sector, including both alternating phases
        if (type == 0xcfc2) add(10,36,80,95);
        else add(10,36,95,110);
        break;
    case 0xa97: case 0xb08: // Energy Staff, Cosmic Whole
        p.speed = 18; p.lifetime = .475f; p.amplitude = .5f; p.sweep = 12;
        if (type == 0xa97) add(2,0,10,30);
        else add(2,0,70,120);
        break;
    case 0xb02: // Covert Havens. Subattacks take precedence over root 3 x 8.
        p.types = 2; p.speed = 16; p.lifetime = .44f; p.multiHit = true; p.sweep = 7;
        p.protectCenter = true;
        add(1,0,125,135);
        add(2,14,25,35,true);
        break;
    case 0x4411: // Cloudstrike Tachi. Rotated PosOffset convention is provisional.
        p.speed = 12; p.lifetime = .384f; p.multiHit = true; p.sweep = 25;
        add(1,0,60,90,false,-25,1,.75f);
        add(1,0,60,90,false,25,-1,.75f);
        break;
    case 0x576: // Caduceus, two opposing shots
        p.speed = 17; p.lifetime = .5f; p.multiHit = true; p.sweep = 90;
        add(2,180,65,90);
        break;
    }
    return p;
}

// Effective collision disc hypothesis, including projectile width. Only
// centered XML hitboxes reviewed for this build. Never use sprite Size,
// Dodge contact/keepout, or a missing type as a firing radius.
inline float Radius(int type) {
    switch (type) {
    case 0x600: case 0x7fb4: case 0x7fb5: case 0x7fb6: return .5f;
    case 0x4fe2: case 0x4fe3: case 0x4fe4: case 0x5683:
    case 0x9f7: case 0xc4d7: case 0xb133: case 0x932: return 1.f;
    default: return 0;
    }
}

inline bool Matches(const Pattern& p, const WeaponProfile& w) {
    // Fail closed on incomplete calibration, buffs and unmodelled motion.
    // Amplitude/Frequency are separate from the client's Wavy flag.
#ifdef REALM_SPREAD_PREVIEW
    if (!w.waveKnown || w.amplitude!=p.amplitude || (p.amplitude && w.frequency!=2)) return false;
#endif
    return p.count && w.isResolved && w.trajectoriesAgree && w.linearMotionKnown &&
        w.projectileTypes == static_cast<unsigned>(p.types) &&
        w.enemyPassKnown && w.passesEnemies == p.multiHit && w.coverKnown && !w.passesCover &&
        w.speedRaw == 10*p.speed && std::abs(w.avgSpeedTps - p.speed) < .001f &&
        std::abs(w.lifetimeMs - 1000*p.lifetime) < .01f &&
        std::abs(w.rangeTiles - p.speed*p.lifetime) < .001f;
}

inline bool Fresh(uint64_t now, uint64_t then, uint64_t limit) {
    return then && now >= then && now - then <= limit;
}
inline bool Valid(const Body& b) {
    return b.radius > 0 && b.radius <= 3 && std::abs(b.pos.x) < 32000 &&
        std::abs(b.pos.y) < 32000 && b.velocity.x*b.velocity.x + b.velocity.y*b.velocity.y <= 400;
}
inline Point At(const Body& b, float t) {
    return {b.pos.x + t*b.velocity.x, b.pos.y + t*b.velocity.y};
}

// Earliest intersection of a chord with a moving circle, including spawn
// overlap. Closest-point sampling alone misses crossings between ticks.
inline float Entry(Point a, Point b, float start, float end, const Body& body) {
    const Point q = At(body,start);
    const float x = a.x-q.x, y = a.y-q.y;
    const float u = b.x-a.x-(end-start)*body.velocity.x;
    const float v = b.y-a.y-(end-start)*body.velocity.y;
    const float c = x*x+y*y-body.radius*body.radius;
    if (c <= 0) return 0;
    const float dot = x*u+y*v, len2 = u*u+v*v;
    const float disc = dot*dot-c*len2;
    if (dot >= 0 || disc < 0 || len2 < 1.e-12f) return 2;
    return c/(-dot+std::sqrt(disc));
}

struct Outcome {
    uint16_t mask = 0;
    int hits = 0, low = 0, high = 0;
    float first = 1.e9f;
    float mean() const { return (low+high)*.5f; }
};
struct Estimate {
    Outcome phase[2]{};
    float degrees = 0;  // delta from the centre intercept
    float floorDamage() const { return std::min(phase[0].mean(),phase[1].mean()); }
    int floorHits() const { return std::min(phase[0].hits,phase[1].hits); }
};

// Only the supported two-cycle sinusoid uses chords. 24 chords/cycle
// bounds the lateral interpolation error by 0.00857 * amplitude.
constexpr int steps = 48;
inline float Wave(int k) {
    static const auto table = [] {
        std::array<float,steps+1> a{};
        for (int i=0; i<=steps; ++i) a[i] = std::sin(i*(720.f*rad/steps));
        return a;
    }();
    return table[k];
}

// clear(a,b,t0,t1) checks this projectile's own path up to first contact.
// Defer raster/obstacle work until geometry predicts a hit.
template<class Clear>
Estimate Evaluate(const Pattern& p, Point origin, Body target, float bearing, float degrees, Clear clear) {
    Estimate result{};
    if (p.count <= 0 || p.count > maxRays || !Valid(target) ||
        !(std::abs(origin.x)<32000 && std::abs(origin.y)<32000) ||
        !std::isfinite(bearing) || !std::isfinite(degrees)) return result;
    result.degrees = degrees;
    const float aim = bearing + rad*degrees, cx = std::cos(aim), cy = std::sin(aim);
    const int n = p.amplitude ? steps : 1;
    const float dt = p.lifetime/n;
    target.radius -= .00857f*p.amplitude;
    if (!(target.radius>0)) return result;
    for (int i=0; i<p.count; ++i) {
        const Ray& r = p.rays[i];
        const float angle = aim + rad*r.degrees, ux = std::cos(angle), uy = std::sin(angle);
        // Observed launch advance on Energy Staff. Model it per spoke but
        // never extend the existing selector's calibrated reach.
        const Point spawn{origin.x + cx*r.forward - cy*r.lateral + .3f*ux,
                          origin.y + cy*r.forward + cx*r.lateral + .3f*uy};
        // The entire wave is contained in a swept capsule about the
        // straight spoke, also in the moving target's frame.
        if (p.amplitude) {
            Body envelope=target;
            envelope.radius+=p.amplitude;
            const Point end{spawn.x+ux*p.speed*p.lifetime,spawn.y+uy*p.speed*p.lifetime};
            if (Entry(spawn,end,0,p.lifetime,envelope)>1) continue;
        }
        for (int phase=0; phase<(p.amplitude ? 2 : 1); ++phase) {
            const float amp = ((i+phase)&1) ? -p.amplitude : p.amplitude;
            auto sample = [&](int k) {
                const float along = k*dt*p.speed, side = amp*Wave(k);
                return Point{spawn.x+ux*along-uy*side,spawn.y+uy*along+ux*side};
            };
            Point a = spawn;
            for (int k=1; k<=n; ++k) {
                Point b = sample(k);
                const float f = Entry(a,b,(k-1)*dt,k*dt,target);
                if (f>1) { a=b; continue; }
                const float t = (k-1+f)*dt;
                const Point hit{a.x+f*(b.x-a.x),a.y+f*(b.y-a.y)};
                bool ok = clear(origin,spawn,0.f,0.f);
                Point from = spawn;
                for (int j=1; ok && j<=k; ++j) {
                    const Point to = j==k ? hit : sample(j);
                    ok = clear(from,to,(j-1)*dt,j==k ? t : j*dt);
                    from=to;
                }
                if (ok) {
                    Outcome& o = result.phase[phase];
                    o.mask |= static_cast<uint16_t>(1u<<i);
                    ++o.hits;
                    o.low += r.low; o.high += r.high;
                    o.first = std::min(o.first,t);
                }
                break;
            }
        }
    }
    if (!p.amplitude) result.phase[1]=result.phase[0];
    return result;
}

// Keep the original lead on ties. Compare the worse of the two possible
// starting parities, never choose an angle from the optimistic phase alone.
template<class Clear>
Estimate Best(const Pattern& p, Point origin, Body target, float bearing, Clear clear) {
    Estimate best = Evaluate(p,origin,target,bearing,0,clear);
    // A side hit on the split bow is worth only 30 vs 130 on the
    // centre arrow. A moving target can turn before an edge hit arrives.
    if (best.floorHits()==p.count || (p.protectCenter && best.floorHits() &&
        (target.velocity.x!=0 || target.velocity.y!=0))) return best;
    for (int i=1; i<=8; ++i) for (int sign : {-1,1}) {
        // On a full ring try the spoke first, not the edge of the gap.
        const int k = p.count*2*p.sweep==360 ? 9-i : i;
        const auto next = Evaluate(p,origin,target,bearing,sign*k*p.sweep/8.f,clear);
        if (next.floorDamage() > best.floorDamage()) best=next;
    }
    return best;
}

// ShotPath exempts the target's square. Chord endpoints may be intermediate
// squares, so demand known, unobstructed endpoints too.
template<class Flags>
bool ClearTiles(Point a, Point b, Flags flags) {
    using namespace Movement::TileOccupancy;
    const auto end = [&](Point q) {
        return (flags(static_cast<int>(std::floor(q.x)),static_cast<int>(std::floor(q.y))) &
                (kTileKnown|kTileShotBlock)) == kTileKnown;
    };
    return ShotPath::Line(a.x,a.y,b.x,b.y,flags,kTileKnown,kTileShotBlock)==ShotPath::Status::Clear &&
           end(a) && end(b);
}
} // namespace Spread
