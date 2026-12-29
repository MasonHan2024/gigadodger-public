#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include "ComplexADZonePad.h"

// ComplexAD — receding-horizon (model-predictive) auto-dodge.
//
// WHY ANOTHER ENGINE. Every earlier engine decides from a single snapshot with a
// reactive rule: "pick the heading whose next N ms are clear", "push out of the
// nearest danger cell", "slide perpendicular to the threat". Each one fails the
// same way in game: the rule only sees one step, so it backs straight down a
// bullet's lane (still clear for the next 200 ms, hit at 600 ms), wedges into
// corners, and walks out of weapon range because distance to the target is not
// part of the decision.
//
// This engine plans whole MOVEMENT SEQUENCES instead. A plan is four segments
// (100/200/300/400 ms at the default 1 s horizon), each a heading or "stand".
// A beam search simulates the player through the game's own walkability rule
// (axis slides included) against the game's own projectile trajectories (every
// shot type: straight, wavy, parametric, boomerang, turning, accelerating,
// lasers), AOE landings, damaging ground and enemy keep-outs whose position
// uncertainty grows with time (a boss can lunge sideways). Every plan gets one
// cost and the cheapest plan's first segment is executed; the next update plans
// again from the new state. Hits dominate the cost; below that the planner
// prefers leaving a shot's lane over running down it, staying at the AutoAim
// target's firing distance with line of sight, keeping clear of walls and
// corners, and following the player's WASD when that is safe.
//
// Pure data + inline math here; no game headers, so the planner core runs in
// the host test suite (internal/tests/complexad_core_tests.cpp).
namespace ComplexAD {

// ── Time grid ────────────────────────────────────────────────────────────────
// Every threat is resampled onto one global grid (index k <-> k * kStepMs from
// now), so the planner never interpolates in the inner loop. 25 ms is under one
// server tick and small enough that CCD between samples stays exact for the
// relative motion (both bodies move linearly inside one step).
constexpr float kStepMs        = 25.f;
constexpr float kTerminalMs    = 1200.f;  // the way-out tail checked past the end of a plan (Core::SimTerminal)
constexpr float kMaxHorizonMs  = 2000.f;
constexpr float kDefaultHorizonMs = 1200.f;
constexpr int   kMaxSteps      = static_cast<int>((kMaxHorizonMs + kTerminalMs) / kStepMs);   // 128
constexpr int   kBucketSteps   = 4;       // broad-phase bucket = 100 ms
constexpr int   kBuckets       = kMaxSteps / kBucketSteps + 1;

// ── Capacities (fixed buffers, zero per-frame heap allocation) ──────────────
// Bullet-hell phases put many hundreds of shots on screen; the broad phase is a
// spatial hash per time bucket, so the cost grows with the shots NEAR the
// player, not with this capacity.
constexpr int kMaxProjectiles = 1024;
constexpr int kMaxOwnBoxes = 64;   // rel-49
constexpr float kOwnBoxHalf = 0.5f; // the client's hit square
constexpr int kMaxZones       = 64;   // Core tracks zone hits in a 64-bit mask
constexpr int kMaxZoneStage  = 512;
constexpr int kMaxEnemies     = 64;
constexpr int kGridSide       = 65;       // tiles; centred on the player (±32)

constexpr uint8_t kAuxVisited  = 0x01;    // the player has been near this square (cleared territory)
constexpr uint8_t kAuxNearWall = 0x02;    // a wall, damaging ground or the map edge lies within kWallNearTiles of this square
constexpr float   kWallNearTiles = 2.5f;  // closer than this to a wall costs: open floor is where dodges work
constexpr int     kMaxCrowds   = 16;      // player groups drawn on the overlay (every group is considered)

// ── Search shape ─────────────────────────────────────────────────────────────
constexpr int kDirCount      = 16;        // compass headings per segment (+ stand)
constexpr int kSegments      = 4;
constexpr int kBeamWidth     = 16;
constexpr int kMaxSeeds      = 16;        // extra first-segment headings (intent, goal, warm start, emitter)
constexpr int kMaxPathPoints = kMaxSteps + 1;

constexpr float kTwoPi = 6.28318530717958647692f;

struct Vec2 {
    float x = 0.f;
    float y = 0.f;
};

inline Vec2  Add(Vec2 a, Vec2 b)  { return { a.x + b.x, a.y + b.y }; }
inline Vec2  Sub(Vec2 a, Vec2 b)  { return { a.x - b.x, a.y - b.y }; }
inline Vec2  Mul(Vec2 v, float s) { return { v.x * s, v.y * s }; }
inline float Dot(Vec2 a, Vec2 b)  { return a.x * b.x + a.y * b.y; }
inline float Cross(Vec2 a, Vec2 b){ return a.x * b.y - a.y * b.x; }
inline float LenSq(Vec2 v)        { return Dot(v, v); }
inline float Len(Vec2 v)          { return std::sqrt(LenSq(v)); }
inline Vec2  Normalize(Vec2 v)    { const float n = Len(v); return n > 1e-5f ? Mul(v, 1.f / n) : Vec2{}; }
inline bool  Finite(Vec2 v)       { return std::isfinite(v.x) && std::isfinite(v.y); }
inline float Cheb(float x, float y) { return std::max(std::fabs(x), std::fabs(y)); }

// Exact minimum Chebyshev distance to a segment. Twice the distance
// is |x+y| + |x-y|. The term with the larger absolute slope determines
// where the sum stops decreasing. Clamp its zero to the segment.
inline float MinChebOnSegment(float x0, float y0, float x1, float y1)
{
    const float dx=x1-x0, dy=y1-y0;
    const float plus=dx+dy, minus=dx-dy;
    const bool sum=std::fabs(plus)>=std::fabs(minus);
    const float den=sum ? plus : minus;
    if (den==0.f) return Cheb(x0,y0);
    const float t = (sum ? -x0-y0 : y0-x0)/den;
    if (t<=0.f) return Cheb(x0,y0);
    if (t>=1.f) return Cheb(x1,y1);
    return Cheb(x0+dx*t,y0+dy*t);
}

inline float PointSegDist(Vec2 p, Vec2 a, Vec2 b)
{
    const Vec2 ab = Sub(b, a);
    const float l2 = LenSq(ab);
    float t = l2 > 1e-9f ? Dot(Sub(p, a), ab) / l2 : 0.f;
    t = std::clamp(t, 0.f, 1.f);
    return Len(Sub(p, Add(a, Mul(ab, t))));
}

// ── Threats ──────────────────────────────────────────────────────────────────

// One enemy projectile on the global time grid. Its positions live in the
// snapshot's step-major tables (Snapshot::shotPos[k][i]) so the inner loop,
// which visits every candidate shot at one step, reads contiguous memory.
// Positions are valid for firstStep <= k <= lastStep.
struct Projectile {
    int32_t id = 0;
    // Hit test half: Chebyshev box half (player a point) for a shot, Euclidean
    // radius around the segment for a beam. Already includes the planning pad.
    float half = 0.5f;
    float truthHalf = 0.5f;   // the game's own threshold, for the overlay
    float hitCost = 1.f;      // damage cost of being hit (see Core: DamageCost)
    float paralyseMs = 0.f;   // rel-43: how long its hit holds the player in place, from the shot's own definition (0 = it does not)
    // Does no damage (a moving shot of damage 1, XML Damage 0): touching it is
    // a soft cost, never a hit (see the sensors' IsHarmless).
    bool  harmless = false;
    float speed = 0.f;        // tiles per ms (lane term); 0 = stationary field
    bool  beam = false;
    bool  pulseBeam = false;  // confirmed repeating stationary laser window
    float beamLen = 0.f;
    Vec2  beamDir{};
    int   firstStep = 0;
    int   lastStep = -1;
    float finalStepFraction = 1.f; // valid fraction of the final interval
    float reach = 0.f;        // beyond this Chebyshev distance the shot cannot hit, brush or lane us this step
    float nearReach = 0.f;    // same, for steps that skip the lane term
    float closeBand = 0.f;    // inside this the exact CCD runs; outside, the endpoint distance is enough
};

// Broad-phase box of one shot over one bucket (including the whole beam,
// expanded by its half width). min > max marks an empty bucket.
struct Box {
    float minX = 1e30f, minY = 1e30f, maxX = -1e30f, maxY = -1e30f;
};

// A circular damage zone that is live in [tStartMs, tEndMs] from now: a thrown
// bomb's landing blast, a nova, a circle telegraph, a persistent cloud.
enum class AreaClock : uint8_t { Standard, Rolling, Cadence, Entity };   // Entity: a blast-entity keep-out (ComplexADEmitter.h); the planner does not read this
struct Zone {
    Vec2  c{};
    float r = 1.f;
    float tStartMs = 0.f;
    float tEndMs = 0.f;
    float hitCost = 1.f;
    Vec2 velocityPerMs{};
    int32_t sourceId = 0, sourceType = 0;
    AreaClock areaClock = AreaClock::Standard;
    uint8_t radiusSource = 0;   // R11k: ThrowRadius::Source, where r came from (recorded; the planner does not read it)
    uint8_t rule = 0;           // ZoneRef::Rule (recorded and drawn)
    bool unconfirmedRepeat = false; // tie-break on overflow only
};
inline Vec2 ZoneAt(const Zone& z, float ms)
{
    return Add(z.c, Mul(z.velocityPerMs, ms));
}

// A living enemy. Its future position is a disc: velocity extrapolation plus an
// uncertainty radius growing with time at the fastest speed this enemy type has
// been seen moving (lunges, charges, random sidesteps).
struct Enemy {
    int32_t id = 0;
    Vec2  pos{};
    Vec2  vel{};              // tiles per ms
    float vmax = 0.f;         // tiles per ms, observed for this type
    float keepout = 0.f;      // hard radius (self blast / nova on itself / point-blank shotgun); 0 = none
    float contact = 0.f;      // hard radius of the body itself (walking into it); 0 = none
    bool proximityProxy = false; // explicitly inferred shooter proximity; default preserves conservative legacy handling
    bool reefSpawn = false;      // one of the four CR minions (excludes the Royal and lasers)
    // Soft radius: it MIGHT fire a ring from on itself, or it shoots point-blank.
    // A mild cost per tile inside, never a hit: such enemies are approached when
    // there is a reason (range, a dodge), just not idled next to.
    float caution = 0.f;
    float shotSpeed = 0.f;    // tiles per ms of its fastest projectile; 0 = cannot shoot
    float shotRange = 0.f;    // tiles
    bool  isTarget = false;
    // The keep-out travels with a dash: a proven blast or ring released wherever
    // the dash ends (Oryx 3). Only then is the dash itself budgeted around it; a
    // keep-out that is merely "a fast shooter" stays where it is drawn.
    bool  lunge = false;
    // A lunge keep-out that dashed within the last couple of seconds: its dash
    // phase is on, and the next pass can come from any side.
    bool  dashing = false;
    // Cost of being inside the keep-out (DamageCost); 0 = the default. A ring
    // released on top of the player hits with several shots at once — Oryx 3's
    // pierce — so a lunge keep-out of known damage costs that, not one shot.
    float keepoutCost = 0.f;
    // DamageCost of the hardest shot its type was seen to fire, when that is a
    // real share of the HP; 0 = none known or too weak to matter. Standing
    // close to such a shooter is costed as the shot it can fire from there
    // before any dodge can react (Core: the ambush term).
    float ambushCost = 0.f;
    // Point-blank guard (R5, entity avoidance off): DamageCost of a really
    // hard-hitting shooter's volley, and only while it is firing (a shot of its
    // own spawned within kPointBlankFireMs). A boss in a phase that wants the
    // player on top of it is not firing at them, so it carries 0 then.
    float pointBlankCost = 0.f;
    // Any live shooter: the point-blank guard is on from first sight, not
    // only after it fires (Sensors).
    bool highThreat = false;
    float pointBlankPad = 0.f;   // added to both point-blank radii (Threat::kPointBlankLagPadTiles)
    // pos is the server's position when the game holds one (ServerPos); this is
    // the drawn body. Recorded only, for checking the two against shot spawns.
    Vec2 drawnPos{};
    // DamageCost of the hardest shot its type was seen to fire, whatever its
    // size; 0 = not known yet. Scales how much its body, its caution and its
    // pressure keep the player off: a 2-damage mob is walked up to and
    // killed, a 300-damage one is not crowded (Core: ThreatScale).
    float shotCost = 0.f;
    // Compact replay attribution. Never read by the cost model.
    int32_t objectType = 0;
    bool attributed = false;
    float singleLoss = 0.f, stackLoss = 0.f;
    bool narrowPressure = false;
    bool skipOrdinarySpacing = false; // inferred radius only, retain the evidence for replay
    bool weakPressure = false; // affects only soft pressure and caution
};

// The AutoAim target the player should keep shooting.
struct Target {
    bool  has = false;
    int32_t id = 0;
    Vec2  pos{};
    Vec2  vel{};              // tiles per ms
    float vmax = 0.f;
    float preferDist = 6.f;   // distance the planner tries to hold
    float tolerance = 0.75f;  // no cost inside preferDist ± tolerance
    float maxRange = 8.f;     // our weapon reach: beyond this our shots do not land
    // Dead band. When set (bandHi > 0) there is no range cost anywhere in
    // [bandLo, bandHi]: "roughly at firing distance" is enough, and a tight
    // ring made the player walk every time the target took a step.
    float bandLo = 0.f;
    float bandHi = 0.f;
    // 0..1 scale of the range pull: ramps up after the target changes, so an
    // AutoAim target hopping between a boss's parts does not drag the player.
    float weight = 1.f;
    bool shotPassesCover = false;
    // Why this target (ReachTarget::Why) and the boss in range (ReachTarget::BossState, its id); recorded in the frame.
    uint8_t why = 0;
    uint8_t bossState = 0;
    int32_t bossId = 0;
#ifdef REALM_SPREAD_PREVIEW
    int32_t spreadWeapon = 0;
    float spreadRadius = 0;
    std::chrono::steady_clock::time_point spreadUntil{};
#endif
};

// A place worth being near: the nearest air vent while oxygen runs low, the
// object the players escort (a healing lantern), or the group of other players. `weight` 0..1 scales the pull; inside `radius` it is free.
struct Goal {
    bool  has = false;
    Vec2  pos{};
    float radius = 0.f;
    float weight = 0.f;
    // Non-zero: only the distance along this unit vector counts (a hole in a
    // row of shots is a column the player may stand anywhere in).
    Vec2  axis{};
    float untilMs = 0.f;   // > 0: the goal holds only this long into a plan (a row's hole, until the row has passed)
    Vec2  push{};          // non-zero: the way rows of shots come; giving ground along it costs (Core: kHoleBackPer100)
    Vec2  vel{};           // tiles/ms: a goal that walks (the escorted lantern). rel-33: zero for the lantern (no straight-line
};

// Local walkability raster: whole tiles centred on the player, TileOccupancy
// square bits (kTileKnown/kTileBlocked/kTileFullOcc/kTileDamaging).
struct Grid {
    int tx0 = 0, ty0 = 0;
    bool valid = false;
    bool gameRule = false;    // Movement::Collision rule (Game) vs legacy player box
#ifdef HOST_KEYS_OWN_WALLS
    bool keysOwnWalls = true;    // host QA only
#else
    bool keysOwnWalls = false;
#endif
    bool annotated = false;   // aux near-wall bits and speed / push summaries filled (Core::AnnotateGrid)
    bool hasVisits = false;   // aux kAuxVisited bits are meaningful (visit memory on)
    bool hasSpeedMods = false;
    float maxSpeedMul = 1.f;
    uint8_t flags[kGridSide * kGridSide]{};
    uint8_t aux[kGridSide * kGridSide]{};     // kAux* bits
    float   speed[kGridSide * kGridSide]{};   // ground <Speed> multiplier; 0 = plain ground
    // Conveyors (<Push/> ground): what the square adds to the player's motion,
    // tiles per ms, whether the player moves or stands.
    bool  hasPush = false;
    float maxPush = 0.f;                       // tiles per ms, the strongest in the grid
    float pushX[kGridSide * kGridSide]{};
    float pushY[kGridSide * kGridSide]{};
    // Ground that switches on and off on a timer (Steamworks steam vents): when
    // hasTimedHazard, a square is damaging during [hazOnMs, hazOffMs) of plan time
    // (0 = now) and kTileDamaging only says what it is now. Filled every update
    // from the switch times the sensors learned; see Sensors::TimeGround.
    bool  hasTimedHazard = false;
    float hazOnMs[kGridSide * kGridSide]{};
    float hazOffMs[kGridSide * kGridSide]{};
#ifdef HOST_GROUND_RULE
    bool  groundRule = true;     // host QA only (with cornerCross below)
#else
    bool  groundRule = false;
#endif //
    // The planner may hop the corner between two safe squares whose other two squares at that corner are
    // damaging (ComplexADGroundRule.h, CornerStep). Set per update: only while the frame stands exactly where the bot puts it.
#ifdef HOST_GROUND_RULE
    bool  cornerCross = true;
#else
    bool  cornerCross = false;
#endif //
    uint16_t groundDamage = 0;              // one charge of damaging floor here when the square's own is not known (0: unknown)
    int   nearTx0 = 0, nearTy0 = 0;         // the 5 x 5 squares read live around the player ...
    uint16_t nearDamage[25]{};              // ... and what one charge of each does (0: not damaging, or not read)
    int32_t  nearType[25]{};                // ... its ground type in the client (-1: not read), and
    uint8_t  nearSource[25]{};              // ... WorldTAB::LiveGround::source (recording only)
    int   chargedCount = 0;                 // squares that charged the player within the last 500 ms
    int   chargedTx[4]{}, chargedTy[4]{};
    float chargedAgeMs[4]{};
    int Index(int tx, int ty) const
    {
        const int x = tx - tx0, y = ty - ty0;
        if (!valid || x < 0 || y < 0 || x >= kGridSide || y >= kGridSide) return -1;
        return y * kGridSide + x;
    }
    uint8_t operator()(int tx, int ty) const
    {
        const int i = Index(tx, ty);
        return i < 0 ? 0 : flags[i];
    }
};

// Kept outside the hot Projectile array; source values are not verified server identity.
struct ProjectileProvenance {
    bool available = false;
    int32_t attacker = 0;
    uint32_t owner = 0;
    uint64_t spawnTick = 0;
    Vec2 position{};
    int32_t damage = 0;
    uint32_t uid = 0;   // R11k: ShotLedger::Uid of the projectile object
    // rel-30: what the client's cover test reads for this shot, and where it would end it (ComplexADShotCover.h).
    int8_t  passesCover = -1;      // the projectile's own PassesCover bool; -1 = not read
    float   coverHalf = 0.f;       // projectile + 0x1e8 (CollisionMult * 0.5); 0 = not read
    int16_t coverStep = -1;
    float   coverFraction = 0.f;
    int     coverTx = 0, coverTy = 0;
    int32_t coverObjType = 0;
    uint8_t coverProps = 0;        // ShotCover::k* bits of the object on that square
    uint8_t coverGridFlags = 0;    // what our own grid held for that square (TileOccupancy bits)
    bool    coverApplied = false;  // rel-29: the forecast was ended there
    // rel-31: where the shot is by what it was created with (ProjectilePosAtCopy.h TrackState; 1 = trackPosition set).
    int8_t  trackState = 0;
    Vec2    trackPosition{};
    // rel-38: where this shot's forecast came from, why not from the samples (ComplexADPathCache.h), and the age it was made at.
    // -1: not a shot of the client's pool (made from a packet).
    int8_t  forecast = -1, forecastWhy = 0;
    float   ageMs = -1.f;
};
enum class ReefAir : uint8_t { Off, Reserve, Refill };
// Dammah's invisible Bloodshed Portals share a location. The damaging slot's
// ENEMYSHOOT origin, not the portal position, identifies a launch site.
// These are observed places, never a forecast of the holes in the next wave.
struct LaunchSites {
    struct Site { Vec2 pos; int32_t owner; float half = 0.5f; };
    static constexpr int kMax = 256;
    static constexpr float half = 0.5f; // recorded truthHalf of O3 Knife
    Site site[kMax]{};  // Dammah: 21 distinct positions per direction; Bridge Sentinel: 162 (rel-55)
    int count = 0, leftOut = 0;
    float reach = 0.f; Vec2 lo{}, hi{};   // the widest half and the area the places span (Index)
    static bool Portal(int type) { return type == 9644 || type == 9645; }
    void Note(int id,int type,int slot,int damage,Vec2 pos) {
        if (!Portal(type) || slot != 0 || damage <= 1 || id <= 0 || !Finite(pos)) return;
        for (int i=0; i<count; ++i)
            if (site[i].owner == id && site[i].pos.x == pos.x && site[i].pos.y == pos.y) return;
        if (count < kMax) site[count++] = {pos,id};
    }
    void Remove(int id) {
        for (int i=count-1; i>=0; --i)
            if (site[i].owner == id) site[i] = site[--count];
    }
    // Each place once, whoever fires from it. False: no room.
    bool Add(Vec2 q, float h, int32_t owner) {
        for (int j=0; j<count; ++j) if (site[j].pos.x == q.x && site[j].pos.y == q.y) { site[j].half = std::max(site[j].half, h); return true; }
        if (count >= kMax) return false;
        site[count++] = { q, owner, h };
        return true;
    }
    void Index() {
        std::sort(site, site+count, [](const Site& a, const Site& b) { return a.pos.x != b.pos.x ? a.pos.x < b.pos.x : a.pos.y < b.pos.y; });
        reach = 0.f;
        for (int i=0; i<count; ++i) {
            const Site& q = site[i]; reach = std::max(reach, q.half);
            if (!i) { lo = { q.pos.x-q.half, q.pos.y-q.half }; hi = { q.pos.x+q.half, q.pos.y+q.half }; }
            lo = { std::min(lo.x,q.pos.x-q.half), std::min(lo.y,q.pos.y-q.half) }; hi = { std::max(hi.x,q.pos.x+q.half), std::max(hi.y,q.pos.y+q.half) };
        }
    }
    // rel-54: the planner's copy of Dammah's places (the two portals fire from the same ones).
    void Gather(const LaunchSites& from) {
        count = 0; leftOut = 0;
        for (int i=0; i<from.count; ++i) Add(from.site[i].pos, half, from.site[i].owner);
        Index();
    }
    bool Contains(Vec2 p) const {
        if (!count || p.x <= lo.x || p.x >= hi.x || p.y <= lo.y || p.y >= hi.y) return false;
        const Site* e = site+count;
        for (const Site* q = std::lower_bound(site, e, p.x-reach, [](const Site& a, float x) { return a.pos.x < x; }); q != e && q->pos.x < p.x+reach; ++q)
            if (Cheb(q->pos.x-p.x,q->pos.y-p.y) < q->half) return true;
        return false;
    }
};

inline constexpr float kLanternStandDefault = 0.5f;   // rel-64, tiles
struct Snapshot {
    Projectile projectiles[kMaxProjectiles]{};
    int  projectileCount = 0;
    Vec2 shotPos[kMaxSteps + 1][kMaxProjectiles]{};       // [k][i]
    Vec2 shotHeading[kMaxSteps + 1][kMaxProjectiles]{};   // unit travel direction; zero when still
    Box  shotBounds[kBuckets][kMaxProjectiles]{};         // [bucket][i]
    Zone zones[kMaxZoneStage]{};
    int  zoneCount = 0;
    LaunchSites launch{};
    Enemy enemies[kMaxEnemies]{};
    int  enemyCount = 0;
    int shooterCount = 0; Vec2 shooterCenter[kMaxEnemies]{};
    Goal spin{};   // short-lived O3 counter spacing, independent of ordinary repulsion
    Target target{};
    Goal crowd{};             // the chosen group of other players (pull, never over safety)
    Goal crowdAll[kMaxCrowds]{};   // every group found, best first (overlay)
    int  crowdAllCount = 0;
    Goal air{};               // air vent / fire while the bar under HP is low (strong pull)
    ReefAir reefAir = ReefAir::Off;
    // Current sensor pass only. Keep the nearest vent in air for the
    // existing scorer and compare other observed vents in the route search.
    Vec2 reefVents[12]{};
    int reefVentCount = 0;
    // Under the hole of the next wall of shots (ComplexADWalls.h): strong pull,
    // not faded by dense fire — dense fire is when it matters.
    Goal hole{};
    // The object the fight moves with: an escorted lantern that heals or lights
    // the players around it. When there is one it replaces the crowd's pull —
    // the crowd follows it, and its centre lags behind the object.
    Goal anchor{};
    // The enemy most of the nearby shots come from (a spiral's or ring's
    // centre). Moving around it — with the arms, between them — is the way out
    // of a spiral; running straight away ends at a wall in denser fire.
    bool hasEmitter = false;
    Vec2 emitter{};
    int  emitterShots = 0;
    int  steps = 0;           // valid grid length for this snapshot (horizon + terminal)
    bool kogboldBarrage = false;  // paired rail pattern seen recently
    bool projectileSourceUnavailable = false;
    bool reachTierOff = false;
    // rel-33: `anchor` is the player named by the proxy's Auto Follow (followEntityName), at its object position in
    // client memory; anchor.radius is the follow radius. It outranks the lantern and the crowd (Sensors BuildAnchor).
    bool anchorFollow = false;
#ifdef HOST_LANTERN_RULE_OLD
    bool lanternRuleOld = true;    // host QA only: the suites written for the release 9 rule
#else
    bool lanternRuleOld = false;
#endif
    float lanternStand = kLanternStandDefault;
    // Outside this (the 2.0 its Healing reaches) the lantern ranks above the target in reach. Between the two only the soft cost pulls: it orders
    // plans that are equal in hits, in keeping room and in reach. As a tier down to 0.5 it doubled the hits (57 -> 112, older Moonlight).
    float lanternTier = 2.f;
    bool aoePadOld = ZonePad::kOldDefault;
    bool holdKeysOld = false;
    bool exactShots = true;    // default = the DLL default (Sensors sets it every snapshot)
    // R11b-simple switches (Sensors, flag files; see FlagFile in ComplexADSensors.cpp).
    bool hitLowOn = false;
    bool smoothFirstOff = true;
    bool smoothBetweenOff = false;
    bool safeWalkYieldOff = false;
    bool smoothBetweenLow = false;
    bool holdR11a = false;
    bool lowHpFadeOn = false;
    bool holdOff = false;
    bool spawnHitOn = false;
    bool slackMin = false;
    bool shotPadOld = false;
    bool shotSlackOld = false;
    bool padFirst = true;        // rel-66: the two grid searches run with the old margins first (they only guide, a shot's edge decides) and without them when that finds nothing clean
    bool widenOff = false;
    bool contactFlat = false;
    bool keepReachOld = false;
    bool firstTurnOld = true;
    bool lateWalkOld = false;
    bool keyLineOld = false;
    // rel-67: the places of enemies whose shots start on them (ComplexADOwnBox.h). Their own list: no shots, no hits.
    struct OwnPlace { int32_t id, type; Vec2 pos; float hitCost; bool fired; };
    int  ownBoxCount = 0, ownBoxLeftOut = 0; OwnPlace ownBox[kMaxOwnBoxes]{};
    Vec2 ownBoxLo{}, ownBoxHi{};   // the area their centres span
    bool paralyseFree = false;
    bool keySwapOld = false;
    bool planRetime = false;
    // Diagnostics (recorder): WeaponReachTiles() and whether AutoAim had resolved it.
    float weaponReach = 0.f;
    bool weaponReachResolved = true;   // Sensors sets it; true for host tests
    bool limited = false;
    int weakOffer = 0; // reserved HP for slot 0 in this singleton snapshot only
    ProjectileProvenance shotProvenance[kMaxProjectiles]{};
};

// ── Settings ─────────────────────────────────────────────────────────────────
enum class RangeMode : uint8_t {
    Off  = 0,   // never drive toward the target on its own
    Idle = 1,   // hold the firing distance while no WASD key is held (default)
    Always = 2, // also bias WASD movement toward the firing distance
};

// What to do about an escorted light (the Moonlight Village lantern, see
// Sensors kKnownAnchors). Follow is the behaviour every build so far shipped:
// the light is a goal and the planner walks the player into it. Kitsune Umi's
// true phase wants the run done without the lantern's flame, so the player has
// to be able to keep out of it instead. Held keys win in every mode (the
// light is a soft cost; CheckIntent vetoes WASD on hits and floor only).
enum class LanternMode : uint8_t {
    Follow = 0, // pull into the light (default; the old behaviour)
    Ignore = 1, // no pull either way; the group pull is off beside a lantern too (the group stands in its light)
    Avoid  = 2, // a soft keep-out of the light: idle and dodging plans stay out of it
};

struct Settings {
    float horizonMs   = kDefaultHorizonMs;
    float comfortTiles = 0.08f;   // planning pad over the game's own hit box
    float riskAversion = 1.f;     // scales near-miss / lane / pressure costs
    bool  keysCrossGround = false; // manual intent only
    bool  safeWalk    = true;     // damaging ground is not walkable unless already on it
    RangeMode rangeMode = RangeMode::Idle;
    float rangeFrac   = 0.82f;    // preferred distance as a fraction of weapon range
    bool  outrange    = true;     // prefer staying outside the target's own shot reach
    bool  avoidEnemies = true;    // keep-outs + close-quarters pressure
    bool  respectIntent = true;   // WASD wins whenever it is safe
    bool  explore     = true;     // prefer cleared ground over the unexplored frontier
    bool  crowd       = true;     // soft pull toward a group of other players
    // rel-33: Auto Follow (proxy commands followEntityActive / followEntityRadius; the name goes to EnemyTracker).
    bool  followActive = false;
    float followRadius = 3.f;     // tiles; 0 = stay on the player
    LanternMode lanternMode = LanternMode::Follow; // escorted light: follow / ignore / keep out
    bool  seekAir     = true;     // walk to an air vent / fire when the bar under HP runs low
#ifdef WALLROOM_HOST_ON
    bool  wallRoom    = true;     // host QA only: the setting on
#else
    bool  wallRoom    = false;    // "Keep some room from walls" (complexadWallRoom): the one wall rule, off by default
#endif
    bool  debugOverlay = true;
    bool  noReach     = false;    // test switch: no reachability plan (Core::FindReach)
    bool  noFlood     = false;    // test switch: no damage flood (Core::FindFlood)
    bool  narrowPressure = false; // opt-in smaller inferred radii
    bool  skipOrdinarySpacing = false;
    bool  weakGuard = false; // experimental marker and Cubic Core protection
    int   weakCap = 0;       // 0 disables weak pressure relief, 2..24 requires weakGuard
};

// ── Planner I/O ──────────────────────────────────────────────────────────────
enum class Decision : uint8_t {
    Idle,          // nothing to do — no command issued
    Intent,        // game controls WASD, check best.hitCount for accepted exposure
    Hold,          // standing is the best plan
    Dodge,         // a threat forced a move
    Reposition,    // no hit pending: moving to the firing distance / open space
    Unavoidable,   // every plan is hit: least-damage plan executed
    HazardEscape,  // standing on damaging ground
    Breathe,       // breath / warmth low: walking to an air vent or a fire
};

struct CostBreakdown {
    float total = 0.f;
    float hits = 0.f;
    float nearMiss = 0.f;
    float lane = 0.f;
    float enemy = 0.f;
    float ground = 0.f;       // damaging ground underfoot (the player may choose it with WASD)
    float range = 0.f;
    float los = 0.f;
    float walls = 0.f;
    float space = 0.f;        // little room to dodge, dead ends, unexplored frontier, no retreat from the shooters
    float goal = 0.f;         // away from the air vent / the group
    float intent = 0.f;
    float smooth = 0.f;
    float terminal = 0.f;
    // rel-33: the follow tier (Core kFollowTierUnit): whole levels of "outside the follow / lantern radius" (per 100 ms of
    // the plan outside, and by how far its end lies outside), plus kFollowDamageLift on a plan that is hit or charged by
    // the ground while the tier is on. 0 whenever the tier is off. Part of total.
    float follow = 0.f;
};

struct Plan {
    bool  valid = false;
    Vec2  dir[kSegments]{};    // heading per segment, length = fraction of full speed; zero = stand
    CostBreakdown cost{};
    int   hitCount = 0;
    float firstHitMs = 1e9f;
    float minMargin = 1e9f;    // smallest clearance to any shot over the plan (tiles)
    int   pathCount = 0;
    Vec2  path[kMaxPathPoints]{};
};

struct SensorTiming {
    int knowledgeUs = 0, setupUs = 0, gridUs = 0, enemyUs = 0, shotsUs = 0, zonesUs = 0, goalsUs = 0;
    int gridAge = 0;
    unsigned writeFailures = 0;
    bool cold = false, saving = false, mapChanged = false;
};

// Per-solve timing, with wall time in microseconds. Wait time is a subset
// of stage time. Dispatch, scheduling and resume delays are outside it.
enum class SearchStage : uint8_t {
    Start, BroadPhase, Intent, Rollout, Expand, Terminal, Spots, Fixed, Reach, Flood, Finish, Count
};
struct SolveStats {
    int stageUs[static_cast<int>(SearchStage::Count)]{};
    int waitUs = 0, workers = 0, dispatchUs = 0, fallbackUs = 0;
    int scheduleUs = -1, resumeUs = -1, previousJobUs = -1;
    int plannerCpuUs = -1;
    uint64_t plannerCycles = 0;
    SearchStage interrupted = SearchStage::Start;
    bool keepReserve = false;
    int floodPaths = 0, floodClean = 0, floodFree = 0, reachTried = 0, reachClean = 0, reachFree = 0, reachAxial = 0;   // rel-66: paths judged / without a hit; free: clean ones only the margin-free pass found
    bool timedOut = false, busy = false, intentOnly = false, stale = false;
};

struct CoreInput {
    Vec2  player{};
    Vec2  safeAnchor{};         // prior frame position when its identity is still credible
    bool  hasSafeAnchor = false;
    float speed = 0.f;         // tiles per ms (0 = cannot move)
    // Same-tick estimated unit-tile speed (tiles/ms) across terrain; 0 means
    // unavailable or immobile. This models, but does not measure, recovery.
    float steadySpeed = 0.f;
    // Missing SPD can shorten commanded steps without shortening the
    // natural walk. These readings never increase the replacement speed.
    float keySpeedScale = 1.f;
    struct KeyStep {
        Vec2 dir{};
        float speed = 0.f, idleMs = 0.f;
        float updateMs = 0.f; // previous update duration, for origin validation only
    } previousKey{};
    Vec2  intent{};            // unit WASD direction, zero when idle
    bool  hasIntent = false;
    float hp = 0.f, maxHp = 0.f;
    Vec2  prevDir{};           // last executed heading (unit) — anti-jitter
    bool  hasPrevDir = false;
    Vec2  prevPlan[kSegments]{};   // last plan's headings — warm start (zero = stand)
    float prevPlanPhaseMs = 0.f;   // R11f: how long that plan has already been followed (CoreOutput::commitPhaseMs)
    int   prevPlanLegs[kSegments]{};   // rel-41: that plan's leg lengths in grid steps (all 0: the usual ones)
    int   firstLegSteps = 0;       // rel-41: length of the first leg in grid steps (0: a tenth of the look-ahead)
    bool  keyAssert = false;       // R9: the player-update hook undoes the held-key step (no key-step hedge needed)
    bool  hasPrevPlan = false;
    bool  prevOverride = false;    // last update overrode held WASD (hand-back hysteresis)
    int   beamWidth = 0;           // 0 = kBeamWidth; the host lowers it when a solve runs over budget
    float updateMs = 0.f;          // how long this plan's move runs before the next plan (0 = unknown)
    float gapMs = 0.f;             // rel-42: time since the last update as measured (updateMs is cut at 100); the shots move on by it in this update
    Settings settings{};
    const Snapshot* snap = nullptr;
    const Grid* grid = nullptr;
    uint8_t trialId = 0;  // session trial, immutable across worker dispatch
    // A zero time point keeps the deterministic, exhaustive host API.
    std::chrono::steady_clock::time_point deadline{};
};

struct CoreOutput {
#ifdef REALM_SPREAD_PREVIEW
    std::chrono::steady_clock::time_point spreadUntil{};
#endif
    SolveStats stats{};
    bool budgetLimited = false;
    Decision decision = Decision::Idle;
    bool  move = false;        // issue a MoveTo this update
    bool  holdAtOrigin = false; // cancel this frame's manual step at a safe floor boundary
    bool  cornerLine = false;     // R11k: keys held towards a corner between two damaging squares: line up on it and cross
    Vec2  dir{};               // first segment's heading, length = speed fraction (zero = stand)
    Plan  best{};
    Plan  intentPlan{};        // the straight-WASD plan, for the overlay
    int   evaluated = 0;       // segment simulations this update (rel-30: only those after the last mid-solve count, see AccountSolve; kept because the beam rule reads it)
    int   evaluatedAll = 0;    // rel-30: all segment simulations this update (recorded)
    uint8_t widened = 0;       // rel-19: 1 the full-width search was run after a narrowed one predicted a hit; 2 and its plan was taken; rel-41: +4 the plan came from the search with the short first leg
    uint8_t planKept = 0;      // rel-30 (diagnostic): 0 a newly chosen plan, 1 last update's plan kept against a better-scored one (plan commit), 2 kept and continued in time
    int   relevantShots = 0;
    float earliestThreatMs = 1e9f;
    // R11f plan retime: the plan being followed and for how long. The host feeds these back as
    // prevPlan / prevPlanPhaseMs; the kept plan is then continued in time instead of restarted.
    bool  commitValid = false;
    Vec2  commitPlan[kSegments]{};
    float commitPhaseMs = 0.f;
    int   commitLegs[kSegments]{};   // rel-41: goes back as prevPlanLegs
    bool  earlyTurn = false;         // rel-41: the plan came from the search with the short first leg
};

inline Vec2 HeadingDir(int idx)
{
    if (idx < 0) return {};
    const float a = kTwoPi * static_cast<float>(idx) / static_cast<float>(kDirCount);
    return { std::cos(a), std::sin(a) };
}

} // namespace ComplexAD
