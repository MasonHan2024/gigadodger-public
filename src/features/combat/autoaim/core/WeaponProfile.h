#pragma once

#include "features/combat/autoaim/core/ShotMotion.h"
#include <cstdint>

// The currently equipped weapon's projectiles. rel-37: read from the equipped item's own projectile list, with the
// lifetime and speed factors of the shots seen (WeaponEvidence.h Table); before, only from shots of the last second.
struct WeaponProfile {
    float   speedRaw    = 0.f;   // raw int as float (divide by 10000 for tiles/ms)
    float   lifetimeMs  = 0.f;   // post-multiplier lifetime
    float   rangeTiles  = 15.f;  // effective range (placeholder until resolved)
    float   avgSpeedTps = 10.f;  // range / lifetime, tiles/sec: a wait before the shot moves is in it. Lead: StraightFlight below
    int32_t projId      = 0;     // projProps objectType id (for weapon-specific tweaks)
    bool    isResolved  = false; // true once calibrated from real projProps data
    bool    passesCover = false; // the weapon's shots pass through obstacles (<PassesCover/>)
    bool    coverKnown = false;
    bool    passesEnemies = false; // MultiHit, independent of cover
    bool    enemyPassKnown = false;
    bool    trajectoriesAgree = true; // false when observed types have different lead/range inputs
    bool    linearMotionKnown = false; // non-linear or unresolved motion is not a straight shot
    float   longestTiles = 0.f;  // rangeTiles is the shortest reach of the item's projectiles, this the longest
    // The distance up to which an enemy is worth aiming at: projectiles that differ are aimed at its place now, and one of them
    // gets that far (Celestial Recurve: a burst of 1.7 tiles beside beams of 7.6).
    float SelectionTiles() const { return !trajectoriesAgree && longestTiles > rangeTiles ? longestTiles : rangeTiles; }
    // The reach the movement planners stand at: the shortest, so that all of an item's projectiles arrive. When that one is under
    // the closest they stand to anything (2 tiles, ComplexADSensors) and another of its projectiles flies further, the longest.
    static constexpr float kPlannerMinTiles = 2.f;
    float PlannerTiles() const { return rangeTiles < kPlannerMinTiles ? SelectionTiles() : rangeTiles; }
    ShotMotion motion;           // the same straight line at a changing speed (Acceleration); known = the client's rule applies
    // The shot's place at any age is known: constant speed (avgSpeedTps), or `motion` when that is known.
    bool StraightFlight() const { return linearMotionKnown || motion.known; }
    int32_t weaponType = 0;
    uint32_t projectileTypes = 0;
#ifdef REALM_SPREAD_PREVIEW
    uint64_t observedAt = 0; // oldest constituent spawn, never the poll time
    uint64_t readAt = 0;     // rel-37: when the properties were read from the equipped item's list (0 = from a spawn only)
    bool waveKnown = false;
    float amplitude = 0, frequency = 0;
    // rel-65: this item's projectiles, as read, are the catalogued ones (VolleyCatalog.h), with these factors of the shots seen.
    bool volleyValid = false;
    float volleySpeed = 1.f, volleyLife = 1.f, volleyLifeMs = 0.f;
    int pathFlags = -1;      // wavy 1, boomerang 2, turning 4, turning delayed 8, parametric 16; -1 not read
#endif
};
