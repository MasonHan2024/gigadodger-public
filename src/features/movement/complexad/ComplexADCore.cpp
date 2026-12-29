#include "ComplexADCore.h"
#include "ComplexADTrials.h"
#include "ComplexADSpacing.h"
#include "ComplexADOwnBox.h"   // rel-67
#ifdef REALM_SPREAD_PREVIEW
#include "SpreadPosition.h"
#endif
#include "KogboldBeams.h"
#include "ComplexADStandOn.h"
#include "ComplexADBeam.h"
#include "ComplexADGroundRule.h"
#include "ComplexADFollow.h"   // rel-33: the follow tier, the lantern radius
// The only type constant referenced by this solver from the larger threat model.
namespace ComplexAD::Weak { inline constexpr int kCoreType = 0x7fe3; }

#include "features/movement/nav/Collision.h"
#include "features/movement/sensors/TileOccupancy.h"
#include "features/combat/autoaim/core/ShotLineRaster.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <climits>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <cstdlib>
#include <mutex>
#include <thread>
#include <system_error>
#include <memory>
#include <cstddef>
#include <semaphore>
#include <type_traits>
#if (defined(_M_X64) || defined(__SSE2__)) && !defined(COMPLEXAD_PORTABLE)
#define COMPLEXAD_SSE2
#include <emmintrin.h>
#endif
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif
#include <vector>

namespace ComplexAD { namespace Core {
namespace {

using Movement::TileOccupancy::kTileBlocked;
using Movement::TileOccupancy::kTileDamaging;
using Movement::TileOccupancy::kTileFullOcc;
using Movement::TileOccupancy::kTileKnown;
using Movement::TileOccupancy::kTileSink;

// ── Cost weights ─────────────────────────────────────────────────────────────
// Scale: a hit costs >= ~800 (DamageCost). The soft terms are bounded so that
// even in the densest fire their sum over a whole plan stays below one hit: in
// a spiral the lanes, grazes and near misses of dozens of shots used to add up
// past a hit, and "walk through one bullet" won over a clean way out.
// "per100" weights are charged per 100 ms of plan time so a finer step does not
// change the balance.
// WV_TUNE (offline replay only): a knob is read once from the environment
// variable WV_<name>. Without it the macro is the plain constexpr.
#ifdef WV_TUNE
inline float WvEnv(const char* n, float d) { char k[64]; std::snprintf(k, sizeof k, "WV_%s", n); const char* v = std::getenv(k); return v ? static_cast<float>(std::atof(v)) : d; }
#define WV_KNOB(name, value) static const float name = WvEnv(#name, value)
#else
#define WV_KNOB(name, value) constexpr float name = value
#endif
constexpr float kNearBandTiles     = 0.55f;  // clearance from the game's exact hit box below this costs
WV_KNOB(kNearPer100, 7.f);
// Inside the comfort pad the shot still misses, but the model/timing error
// budget is gone. Steep but finite: threading the one gap in a closing wall of
// bullets is a graze, and must stay far cheaper than the hit of backing away.
WV_KNOB(kGrazePer100, 25.f);
WV_KNOB(kOwnPlacePer100, 25.f);   // rel-67: per 100 ms inside an own place, fading with Discount; a plan that stands in one for 2 s: 220
constexpr float kLaneWidthTiles    = 0.75f;  // cross-track reach of a shot's lane beyond its half
constexpr float kLaneReachTiles    = 3.0f;   // lanes of shots farther than this (plus our travel) are ignored
WV_KNOB(kLanePer100, 5.f);
constexpr float kLaneCrowdFrac     = 0.25f;  // extra share for each additional lane we stand in...
constexpr float kLaneCrowdCap      = 3.f;    // ...counted up to this many extra lanes
// Close quarters with a shooter: inside the distance its shot covers in the
// reaction time there is no dodging the next volley (a nova released on the
// enemy itself kills before it can be seen). Every nearby shooter adds a share.
// Sized after in-game feedback: at 320 ms (up to 6 tiles + lunge) the player
// would not go near any shooter at all.
constexpr float kPressurePer100    = 6.f;
constexpr float kPressureReactMs   = 220.f;
constexpr float kPressureMaxTiles  = 3.5f;
// A shooter that moves fast carries its next shots with it: spawners that orbit
// a boss at 12+ tiles/s fire short-lived shots from wherever they are a moment
// later. Its own travel over one reaction time widens the pressure, up to this.
constexpr float kPressureMoverTiles = 1.5f;
constexpr float kCautionPer100     = 4.f;    // per tile inside an enemy's caution radius
constexpr float kPressureCrowdFrac = 0.35f;
constexpr float kPressureCrowdCap  = 3.f;
// Penalize close approaches where the time to react to a new shot would be too short.
constexpr float kAmbushReactMs     = 450.f;
constexpr float kAmbushShotHalf    = 0.5f;   // the shot's own box, from its centre
constexpr float kAmbushPerSec      = 0.8f;
// Retain a separate close-range penalty when general enemy avoidance is disabled.
constexpr float kPointBlankTiles   = 1.5f;
constexpr float kPointBlankHardTiles = 0.75f;
#ifdef AIM_OFFLINE_TEST
// "1" = all R11f switches, "s" = spawn-hit radius only, "t" = turn cost only, "r" = plan re-timing only, "w" = calm walls by proximity only, "x" = wall charges off only.
inline char R11fDefaultsMode() { static const char m = [] { const char* e = std::getenv("QA_NEW_DEFAULTS"); return e ? e[0] : '\0'; }(); return m; }
inline bool R11fDefaults(char which = '1') { const char m = R11fDefaultsMode(); return m == '1' || (m != '\0' && m == which); }
#else
constexpr bool R11fDefaults(char = '1') { return false; }
constexpr char R11fDefaultsMode() { return '\0'; }
#endif
// Score future intersections with a possible spawn area along the route.
WV_KNOB(kSpawnReactMs, 100.f);
WV_KNOB(kSpawnHitConst, 0.f);   // replay comparison only: a fixed radius in tiles (0 = per shooter)
constexpr float kSpawnHitMinTiles = 0.75f, kSpawnHitMaxTiles = 2.5f, kSpawnShotHalf = 0.5f;
inline bool SpawnHitOn(const Snapshot& s) { return s.spawnHitOn || R11fDefaultsMode() == 's'; }   // off in the R11f defaults (QA_NEW_DEFAULTS=1), see Sensors
inline float SpawnHitTiles(const Enemy& e)
{
    if (e.pointBlankCost <= 0.f) return 0.f;
    if (kSpawnHitConst > 0.f) return kSpawnHitConst;
    return std::clamp(e.shotSpeed * kSpawnReactMs + kSpawnShotHalf, kSpawnHitMinTiles, kSpawnHitMaxTiles);
}
// Plant allowance (see "Plant" in the search finish). Danger units are the
// same as the cost model's (one hit ~800+). Non-const so host replays can
// sweep it; calibrated on recorded fights (r5 tests/plant_replay.cpp): 334
// planner-controlled fight frames, compared on total cost (goals included),
// stood still 17% / 32% / 38% / 44% at 0 / 30 / 60 / 120 (reference clips:
// 23-78%), and the standing plans carried less near-miss cost (3.8) than
// the moves they replaced (5.4).
// OFF in R5 (0 skips the block): unrestricted it broke 11 goal/ground suite
// tests; restricted to goal-free scenes it moved 17% -> 20% and still broke
// "stay put on key release". Needs to be folded into the cost model instead.
inline float g_plantSlack = 0.f;
// Combine a base cost with damage relative to current HP and a lethal-hit penalty.
constexpr float kThreatRefFrac     = 0.1f;
constexpr float kThreatMinMul      = 0.15f;
constexpr float kThreatMaxMul      = 1.5f;
constexpr float kHitBaseCost       = 800.f;   // bench (38 episodes): 1200/2000 and 400/4000 took more for the same time in reach
constexpr float kHitFracCost       = 3000.f;
constexpr float kHitLethalCost     = 8000.f;
// The part of a hit that takes the HP below kHitLowLine of the max costs
// kHitLowCost per max HP on top: a hit's share of the current HP alone made
// 150 at 900 of 1000 and 150 at 300 of 1000 nearly the same next to the time
// out of reach, and the player low on HP closed in as it did at full HP.
constexpr float kHitLowLine        = 0.4f;
constexpr float kHitLowCost        = 4000.f;
constexpr float kKeepoutCost       = 1200.f; // inside an enemy keep-out (self blast / nova / point-blank)
constexpr float kContactCost       = 900.f;  // walking into an enemy's body
constexpr float kInsidePer100      = 60.f;   // per tile of depth, while inside a zone / keep-out
constexpr float kEnemyLeadCapMs    = 500.f;  // velocity extrapolation cap
// Bound the extrapolation distance for moving targets.
constexpr float kTargetLeadCapTiles = 1.5f;
constexpr float kEnemyUncertCap    = 1.5f;   // tiles
constexpr float kEnemyLungeCapMs   = 250.f;
constexpr float kTargetFireRingTiles = 0.5f;   // of the target's firing band no lunge allowance reaches
constexpr float kEnemyUncertFrac   = 0.45f;  // fraction of the worst-case lunge we budget for
// Enemy positions arrive about a server tick late: a lunge may already be under
// way when the plan starts, so the uncertainty disc does not start at zero.
constexpr float kEnemyLatencyMs    = 200.f;
constexpr float kEnemyDisplayLagMs = 200.f;
constexpr float kEnemyLagCapTiles  = 4.f;     // a teleport's velocity spike is not a capsule
// Cap the out-of-range penalty so it cannot grow indefinitely with distance.
WV_KNOB(kRangePer100, 2.2f);
WV_KNOB(kRangeFarSlope, 0.6f);   // per tile beyond 2 tiles off the band
constexpr float kRangeFarCap       = 12.f;   // tiles off the band where the pull stops growing
WV_KNOB(kOutOfRangePer100, 20.f);   // bench (61 + 10 + 6 episodes): 12 / 20 / 30 took 3444 / 3248 / 3566 in reach 52 / 56 / 59%; MV 486 / 563 / 797
WV_KNOB(kOutOfRangeCap, 3.f);    // tiles beyond reach
constexpr float kRangeEndPerTile   = 12.f;
constexpr float kRangeDenseShots   = 150.f;
// Score time outside weapon range and the final shortfall separately.
WV_KNOB(kReachTier,         1.f);    // replay knob: 0 = off
WV_KNOB(kReachOutPer100,    6.f);    // per 100 ms of the plan with the target out of reach: up to 120
WV_KNOB(kReachEndMax,       200.f);  // the plan's end beyond reach: kReachEndMax * off / (off + kReachEndHalf), off in quarter tiles,
WV_KNOB(kReachEndHalf,      2.f);    // so it still has a slope 10 tiles out (a capped charge has none)
WV_KNOB(kNearBoostCap,      3.f);    // replay knob: the dense-fire near-miss boost cap
WV_KNOB(kHitDiscMs,         1e9f);   // replay knob: hits after this ...
WV_KNOB(kHitDiscW,          1.f);    // ... weighted by this
WV_KNOB(kGuardMul,           1.f);    // replay knob: scale of the point-blank guard charge (measurement only)  // the pull halves at this many relevant shots
constexpr float kLosPer100         = 3.5f;
WV_KNOB(kWallNearPer100, 6.f);
constexpr float kFrontierPer100    = 1.6f;
// Quicksand: every second in it takes about 1 tile/s off the player's speed
// (Tomb, sample: 4.4 on entry, 0.74 after 3.6 s, back to full the
// moment the player steps off). Standing in it costs like a pocket, and the
// mover gives it the sunk speed.
constexpr float kSinkPer100        = 4.f;   // per 100 ms on ground never visited (enemies spawn there)
// Staying with a group of players: they know the patterns, the healers are
// there. Per 100 ms, grows with the distance outside the group's radius.
constexpr float kCrowdPer100       = 4.f;
constexpr float kCrowdLinkTiles    = 4.5f;   // players closer than this (chained) are one group
constexpr float kCrowdKeepFrac     = 0.75f;  // keep the previous group unless another scores 1/0.75 better
constexpr float kAnchorPer100      = 16.f;   // escorted object (MV lanterns): four times the crowd's pull
constexpr float kAnchorInsideFrac  = 0.5f;   // ... and this share of it inside the light, toward its centre
constexpr float kEscortOuter = 3.5f;       // assumed outer light, not a collision radius
// Account for the distance from the chosen follow anchor.
constexpr float kLanternDiscTiles    = 3.0f;   // R10e lantern term: half a tile inside the 3.5 light (see EvalPlace)
constexpr float kEscortFollowOuter   = 3.0f;   // widest escort in dense fire (light 3.5)
constexpr float kAnchorAimMs         = 600.f;  // aim where the lantern will be (it walks 1.5-3 tiles/s)
constexpr float kAnchorLeadCapMs     = 2000.f; // its walk along a plan
constexpr float kAnchorUrgencyMs     = 1200.f; // out this long: double the way back
constexpr float kAnchorUrgencyMax    = 3.f;
inline std::atomic<float> g_anchorOutMs{ 0.f };   // time out of the escort, kept across updates (Solve)
constexpr float kAnchorWithTargetFrac = 0.125f; // ... and with a target to hurt: the 8 x 0.25 lean it always had there
constexpr float kGroupWithTargetFrac = 0.25f; // crowd / anchor pull while the range band is active
constexpr float kLightAvoidTiles   = 4.0f;
constexpr float kLightAvoidPer100  = 8.f;
constexpr float kLightAvoidEdge    = 0.4f;   // tiles of depth charged at the edge
constexpr float kLightAvoidCap     = 2.5f;   // ... and the deepest charged
constexpr float kAirPer100         = 30.f;   // at full urgency, per 100 ms, at 6+ tiles from the vent
constexpr float kReefReturnPer100  = 5.f;    // per tile outside the vent or the reserve band
constexpr float kReefRefillPer100  = 20.f;   // per tile for the last tile while refilling
constexpr float kHolePer100        = 30.f;   // under the next wall's hole: full pull from 4 tiles off
// Convert estimated time without air into a health cost.
constexpr float kAirEmptyMs        = 5000.f;  // weight 0 -> 1 is 55 -> 10 on the bar: about 5 s at the Reef's 9 a second
constexpr float kAirHurtFracPerMs  = 0.00012f; // of max HP per ms once the bar is empty (about 100 a second of 830)
constexpr float kAirDetour         = 1.3f;    // the walk is longer than the straight line
constexpr float kAirDeadlineFracCap = 4.f;    // of the current HP; past this the slope stops
// Off the vent with the bar empty costs this at the least, whatever the HP: a
// second of it is about one ordinary hit. Below it a hit taken "later" (HitWeight)
// was cheaper than going now, at every update.
constexpr float kAirRunFloorPerMs  = 1.0f;
// With the deadline running the inferred costs give way: pressure, caution,
// the lunge allowance around a keep-out, a rusher's inferred keep-out, room to
// retreat, walls. They are guesses about shots not yet fired; no air is not.
// Observed shots, zones and proven blasts stay hits.
constexpr float kAirSoftFloor      = 0.2f;    // what is left of those costs at full urgency
constexpr float kAirUrgentLo       = 0.35f;   // goal weight where the fade starts (the bar at 39)...
constexpr float kAirUrgentHi       = 0.8f;    // ...and where it is complete (the bar at 19)
// An enemy sitting in a passage the player holds WASD through: its body or
// keep-out reaches both walls, so there is no way round it and the planner's
// only answer is to stop the player for good (a boss room's entrance with
// something standing in it). Such a disc is a guess about a shot not yet
// fired; it does not take the keys away. One that moves faster than this, or
// is in a dash phase, is not sitting.
constexpr float kSitTpMs           = 0.0015f; // tiles per ms
constexpr float kPassGapTiles      = 1.0f;    // free floor beside the disc narrower than this is no way round
constexpr float kLowHpFrac         = 0.55f;  // below this share of max HP the range pull fades
constexpr float kLowHpFloor        = 0.25f;  // ... down to kLowHpRangeMin here
constexpr float kLowHpRangeMin     = 0.15f;
constexpr float kHoleBackPer100    = 4.f;    // per tile given way to oncoming rows (15 held the player at the rows' source, in the thick of them)
constexpr float kChargeTpMs        = 0.006f; // a keep-out enemy this fast, heading at the player...
constexpr float kChargeNearTiles   = 10.f;   // ...from this close, turns the range and crowd pulls off
constexpr float kChargeCos         = 0.5f;
constexpr float kDashPhaseNearTiles = 14.f;  // a dash phase this close weakens the pulls between passes
constexpr float kDashPhaseFade     = 0.3f;   // to this fraction
// Estimate the space that a pursuer can close over the planning horizon.
constexpr float kPursuerMinTpMs    = 0.0025f;
constexpr float kPursuerSpeedFrac  = 1.3f;   // of the player's speed, at most
constexpr float kPursuerCos        = 0.7f;
constexpr float kPursuerLeadCapMs  = 1200.f;
constexpr float kPursuerStopTiles  = 0.5f;   // it walks up to the player, not through
// Pursuers close by, summed over the whole pack: worst-plus-a-share made six
// at half a tile cost about what two did, every plan was as bad as standing,
// and the player stood in the pack. Within a 4.7-tile weapon's reach of them.
constexpr float kPursuitPer100     = 15.f;
constexpr float kPursuitTiles      = 2.5f;
// Two pursuers within their pressure radius: the range and crowd pulls drop
// to this share. The boss the band held the player at walked inside its pack.
constexpr int   kPackPressing      = 2;
constexpr float kPackFade          = 0.3f;
WV_KNOB(kHitSlackTiles, 0.1f);
// This distance grades penetration and breaks ties between already safe
// plans. It does not enlarge a shot in the default exact mode.
WV_KNOB(kExactSlackTiles, 0.1f);
constexpr float kExactSlackMin = 0.02f;
inline float ShotSlack(const Snapshot& s)
{
    if (!s.exactShots) return kHitSlackTiles;   // explicit legacy margins
    return s.slackMin ? kExactSlackMin : s.shotPadOld || s.shotSlackOld ? kExactSlackTiles : 0.f;
}
static float g_hitSlack = kHitSlackTiles;   // set per solve (InitCtx), under g_solveMutex
inline float HitSlack() { return g_hitSlack; }
// Held keys move the player one more step after every command: the game's
// input handler calls the same MoveTo after the planner's. Across 1669 R5
// frames with keys held the player stood 1.02 key steps past the issued
// target along the key and 0.00 across it; it was corrected only on the next
// update. 18 of 21 Moonlight hits the planner had scored as misses (bullet
// 0.55-0.80 tiles away one frame before) were taken with keys held, the real
// position 0.2-0.5 tiles off the plan toward the key. A plan that overrides
// the keys is also hit-tested at that shifted spot over this window.
// KeyCommand sends the command one key step short, so the shifted spot is
// tested only where that is impossible (InitCtx): this share of the step over
// this window. Measured (tests/run-ksvariants.py): compensation alone cut real
// contacts on the frames before recorded hits 22 -> 10 with no extra predicted
// hits on 1100 MV frames; a guard everywhere added 70-144 predicted-hit plans.
#ifndef KS_TEST_MS
#define KS_TEST_MS 100.f
#endif
#ifndef KS_TEST_FRAC
#define KS_TEST_FRAC 1.f
#endif
constexpr float kKeyStepTestMs     = KS_TEST_MS;
constexpr float kKeyStepTestFrac   = KS_TEST_FRAC;
WV_KNOB(kIntentPer100, 6.f);
constexpr float kMovePer100        = 0.12f;  // tiny bias: equal plans prefer standing
WV_KNOB(kSmoothFirst, 2.0f);
WV_KNOB(kCommitOff, 0.f);   // replay knob (measurement only): 1 = no plan commitment
WV_KNOB(kSmoothBetween, 0.5f);
// Cost of changing direction between legs of a plan.
WV_KNOB(kSmoothBetweenLow, 0.01f);
inline float BetweenWeight(const Snapshot& s) { return (s.smoothBetweenLow || R11fDefaults('t')) ? kSmoothBetweenLow : kSmoothBetween; }
constexpr float kHazardPerStep     = 30.f;
constexpr float kTerminalHitWeight = 0.6f;
constexpr float kTerminalSoftWeight = 0.5f;
constexpr int   kTailDirs = 8;             // ways out tried past the plan's end, besides standing
constexpr float kTailCleanCost = 0.5f;     // a way out this cheap needs no other
// No input and no hit coming: a move has to beat standing still by this much.
// Without it a small soft-cost difference (a target a step off its ring, an
// enemy at the edge of pressure range) kept the player wandering.
constexpr float kHoldSlack         = 8.f;
// Repeatedly choosing a wait-then-go plan can prevent the first move indefinitely.
constexpr float kGoNowFrac         = 1.3f;
constexpr float kGoNowSlack        = 15.f;
constexpr float kIntentTrustMs     = 700.f;
constexpr float kIntentHandBackMs  = 900.f;
// Do not exempt small predicted hits: repeated weak shots can otherwise pass
// the hand-back check on successive updates.
constexpr int   kMaxSameFirst      = 6;      // beam diversity: plans sharing one first heading
constexpr float kHalfSpeed         = 0.5f;   // the partial-speed option

inline float Per100(float w) { return w * (kStepMs / 100.f); }

// Soft costs are discounted with time: the far future is uncertain and the
// planner gets to re-plan long before it arrives.
inline float Discount(float tMs) { return 1.f / (1.f + tMs / 600.f); }

// Hit weight: anything within 500 ms is as good as certain; later hits are
// still hits, only slightly cheaper. A steep decay made "back away and take the
// hit later" look cheaper than threading a gap now.
inline float HitWeight(float tMs, float horizonMs)
{
    if (tMs <= 500.f) return 1.f;
    const float f = std::clamp((tMs - 500.f) / std::max(200.f, horizonMs - 500.f), 0.f, 1.f);
    return 1.f - 0.25f * f;
}

// A plan under construction. Kept small: thousands are copied per solve.
using Clock = std::chrono::steady_clock;
inline int Micros(Clock::time_point start)
{
    return static_cast<int>(std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - start).count());
}
inline bool Expired(const CoreInput& in)
{
    return in.deadline != Clock::time_point{} && Clock::now() >= in.deadline;
}

struct StageTimer {
    SolveStats& stats;
    std::atomic<SearchStage>* active;
    const CoreInput& in;
    bool past = false;
    SearchStage current = SearchStage::Start;
    Clock::time_point start = Clock::now();

    void Next(SearchStage next)
    {
        const auto now = Clock::now();
        if (!past && in.deadline != Clock::time_point{} && now >= in.deadline) {
            stats.interrupted = current;
            past = true;
        }
        stats.stageUs[static_cast<int>(current)] += static_cast<int>(
            std::chrono::duration_cast<std::chrono::microseconds>(now - start).count());
        start = now;
        current = next;
        if (active) active->store(next, std::memory_order_relaxed);
    }
    ~StageTimer() { Next(SearchStage::Finish); }
};


struct Node {
    Vec2  pos{};
    int   step = 0;
    int   depth = 0;
    Vec2  dir[kSegments]{};
    bool  warmRoute = false;       // R11f: this node is the kept plan continued step by step
    CostBreakdown c{};
    int   hitCount = 0;
    float ownPlace = 0.f;      // rel-67: charged so far for time inside own places (never above OwnPlaceCap)
    float firstHitMs = 1e9f;
    float firstBlockMs = 1e9f; // first hit that may take WASD away (all but a sitter in a passage, see kSitTpMs)
    float airPhi = 0.f;        // the air deadline's cost already charged for where the plan stands (AirDeadline)
    float soonDamage = 0.f;    // fraction of current HP the hits within kIntentHandBackMs take
    float firstGroundMs = 1e9f; // known timed/static damaging tile on this plan
    float minMargin = 1e9f;
    uint64_t zoneHit = 0;
    uint64_t enemyHit = 0;
    uint64_t proxyBodyHit = 0;
    uint64_t spawnHit = 0;    // shooters whose spawn-hit radius this plan already counted (SpawnHitTiles)
    // A long-lived shot counts once even after a dense volley. Index by
    // snapshot slot: game IDs can be reused, and a list truncated at 24
    // charged every later shot again on each subsequent step.
    uint64_t hitBits[(kMaxProjectiles + 63) / 64]{};
    uint64_t gradeBits[2][(kMaxProjectiles + 63) / 64]{};   // rel-39: how deep that contact got so far (Contact grade 0..3)
    float heldUntilMs = 0.f;   // rel-43: a hit that paralyses holds the player where it lands until then
    bool  startedOnHazard = false;
    bool  followLifted = false;   // rel-33: this plan is hit or charged by the ground with the follow tier on (Follow::kLift added once)
    bool  ignoreHazard = false;   // the WASD plan: the player may choose damaging ground
    GroundRule::Timers ground;    // R11k: squares that charged this plan within the last 500 ms
};

// ── Broad phase ──────────────────────────────────────────────────────────────
// A time bucket contains at most 1024 boxes. Compare four boxes together,
// combine all buckets in the requested interval, then visit each shot once.
// Keeping snapshot order also makes the accumulation order independent of
// which spatial cell the shot first touched.
struct Hot {
    float reach, nearReach, truthHalf, pad, speed, hitCost;
    int16_t first, last;
    bool harmless, beam;
};

struct BroadPhase {
    Hot hot[kMaxProjectiles]{};
    Beam::Shape beams[kMaxProjectiles];
#if defined(COMPLEXAD_SSE2)
    struct Four { __m128 x0, y0, x1, y1; };
    static_assert(kMaxProjectiles % 4 == 0 && sizeof(Box) == 4*sizeof(float));
    Four boxes[kBuckets][kMaxProjectiles/4];
#endif

    void Build(const Snapshot& s, Vec2)
    {
        const int n = s.projectileCount;
        for (int i = 0; i < n; ++i) {
            const Projectile& p = s.projectiles[i];
            hot[i] = Hot{ p.reach, p.nearReach, p.truthHalf, std::max(0.f,p.half-p.truthHalf),
                          p.beam ? 0.f : p.speed, p.hitCost, static_cast<int16_t>(p.firstStep),
                          static_cast<int16_t>(p.lastStep), p.harmless, p.beam };
            if (p.beam) beams[i] = Beam::Shape(Mul(p.beamDir,p.beamLen));
        }
#if defined(COMPLEXAD_SSE2)
        for (int b = 0; b < kBuckets; ++b) {
            for (int i = 0; i < n; i += 4) {
                Four& q = boxes[b][i/4];
                std::memcpy(&q, &s.shotBounds[b][i], sizeof(q));
                _MM_TRANSPOSE4_PS(q.x0, q.y0, q.x1, q.y1);
            }
        }
#endif
    }
};


constexpr float kRetreatPer100      = 10.f;
constexpr float kRetreatDepthTiles  = 4.f;
constexpr float kRetreatThreatTiles = 12.f;
constexpr float kRetreatSampleTiles = 0.5f;
constexpr int   kRetreatSpan        = 12;   // cells either side of the player
constexpr int   kRetreatSide        = 2 * kRetreatSpan + 1;
constexpr int   kRetreatDirs        = 12;
constexpr float kRetreatBlockPad    = 0.3f; // on top of an enemy's disc

inline bool Wallish(uint8_t f);

struct RetreatField {
    bool  valid = false;
    bool  avoidHazard = true;
    int   tx0 = 0, ty0 = 0;
    const Grid* g = nullptr;
    int   shooterCount = 0;
    Vec2  shooter[kMaxEnemies]{};
    int   blockerCount = 0;
    Vec2  blocker[kMaxEnemies]{};
    float blockerR2[kMaxEnemies]{};
    mutable std::atomic<uint8_t> lack[kRetreatSide * kRetreatSide]{};   // 0xFF = not yet; else 0..200
};
RetreatField g_retreat;

// Lack of room to retreat at `p`, 0..1 (0 = open, or no shooter around).
float RetreatLack(const RetreatField& f, Vec2 p)
{
    const int tx = static_cast<int>(std::floor(p.x)), ty = static_cast<int>(std::floor(p.y));
    const int cx = tx - f.tx0, cy = ty - f.ty0;
    if (cx < 0 || cy < 0 || cx >= kRetreatSide || cy >= kRetreatSide) return 0.f;
    std::atomic<uint8_t>& cell = f.lack[cy * kRetreatSide + cx];
    const uint8_t have = cell.load(std::memory_order_relaxed);
    if (have != 0xFF) return static_cast<float>(have) / 200.f;

    const Vec2 c{ static_cast<float>(tx) + 0.5f, static_cast<float>(ty) + 0.5f };
    Vec2 t{};
    float sum = 0.f;
    for (int i = 0; i < f.shooterCount; ++i) {
        const Vec2 r = Sub(f.shooter[i], c);
        const float d = Len(r);
        if (d < 0.1f || d > kRetreatThreatTiles) continue;
        const float w = 1.f - d / kRetreatThreatTiles;
        t = Add(t, Mul(r, w / d));
        sum += w;
    }
    float out = 0.f;
    if (sum > 0.f) {
        const float tl = Len(t);
        // Surrounded evenly: every heading counts alike.
        const bool directed = tl > 0.2f;
        const Vec2 tn = directed ? Mul(t, 1.f / tl) : Vec2{};
        const Grid& g = *f.g;
        float num = 0.f, den = 0.f;
        for (int k = 0; k < kRetreatDirs; ++k) {
            const float a = kTwoPi * static_cast<float>(k) / static_cast<float>(kRetreatDirs);
            const Vec2 u{ std::cos(a), std::sin(a) };
            float w = 1.f;
            if (directed) {
                const float away = std::max(0.f, -Dot(u, tn));
                w = 0.1f + 0.9f * away * away;
            }
            float run = 0.f;
            for (float s = kRetreatSampleTiles; s <= kRetreatDepthTiles + 1e-3f; s += kRetreatSampleTiles) {
                const Vec2 q = Add(c, Mul(u, s));
                const uint8_t fl = g(static_cast<int>(std::floor(q.x)), static_cast<int>(std::floor(q.y)));
                if (Wallish(fl) || (f.avoidHazard && (fl & kTileDamaging))) break;
                bool blocked = false;
                for (int b = 0; b < f.blockerCount && !blocked; ++b) {
                    const float dq = LenSq(Sub(q, f.blocker[b]));
                    // Only when the ray closes in on the enemy: a square already
                    // inside its disc pays for that through the enemy term.
                    blocked = dq < f.blockerR2[b] && dq < LenSq(Sub(c, f.blocker[b]));
                }
                if (blocked) break;
                run = s;
            }
            num += w * (run / kRetreatDepthTiles);
            den += w;
        }
        out = std::clamp((1.f - num / den) * std::min(1.f, sum), 0.f, 1.f);
    }
    cell.store(static_cast<uint8_t>(std::lround(out * 200.f)), std::memory_order_relaxed);
    return out;
}

// The sensor distinguishes an inferred shooter radius from a catalogued
// or learned burst. A known attack and a physical body keep their own checks.
inline bool EstimatedRadius(const Enemy& e)
{
    return e.proximityProxy && !e.lunge && !e.dashing && !(e.keepoutCost > 0.f);
}

// Ignore only an inferred body and its secondary steering terms.
inline bool SkipSpacing(const Enemy& e)
{
    return e.skipOrdinarySpacing && e.narrowPressure && EstimatedRadius(e) &&
           e.objectType != Weak::kCoreType;
}

// Zero at the outer rim. At half depth the price is a quarter of
// the sustained close-range price. No fee for entering or re-entering.
inline float ProximityWeight(float distance, float inner, float outer)
{
    if (distance >= outer || !(outer > inner)) return 0.f;
    const float depth = std::clamp((outer-distance)/(outer-inner),0.f,1.f);
    return depth*depth;
}

struct GroundExit {
    Vec2 dir{};
    float distance = 1e9f;
};
GroundExit EscapeDirection(const Grid&,Vec2);
float BoundaryRoom(const Grid&,Vec2);
bool ClearStep(const Grid&,Vec2,Vec2,bool);

struct Ctx {
    GroundExit escape{};
    float reserve = 0.f;  // space needed to turn on known static ground
    const CoreInput* in = nullptr;
    const Snapshot* s = nullptr;
    const Grid* g = nullptr;
    Vec2  keyStep{};      // the game's own key step added after every command (InitCtx)
    const BroadPhase* bp = nullptr;
    const RetreatField* retreat = nullptr;
    int   segSteps[kSegments]{};
    // rel-42. The planner runs inside the client's own update, before the shots are moved. The client then moves every shot by
    // the whole gap since its last update, while a command walks the player at most 50 ms (FrameMs), and tests for contact.
    // Session 34396, update 36789: the gap was 140 ms, known on entry; the plan had the player walk 140 ms and clear a shot
    // 1.10 tiles away; commanded 50 ms, contact 17 ms later in the same update, 65 HP; update 41014 the same with 122 ms.
    // So over the first lateSteps grid steps (that gap) the walk is lateShare of the usual, and shots touch only in the last
    // of them (EvalStep): the client has no frame in between.
    int   lateSteps = 0;
    float lateShare = 1.f;
    int   horizonSteps = 0;
    int   totalSteps = 0;
    float horizonMs = 1000.f;
    float risk = 1.f;
    float baseStep = 0.f;     // tiles per grid step at full speed on plain ground
    float maxStep = 0.f;      // the same on the fastest ground in the grid
    float sinkStep = 0.f;     // tiles per grid step on sinking ground (0 = by its <Speed>)
    bool  rangeActive = false;
    bool  reachTier = false;   // the reach tier applies (target, no keys, switch on)
    bool  avoidHazard = true;
    bool  exploreActive = false;
    bool  crowdActive = false;
    bool  anchorActive = false;
    bool  lightAvoid = false;  // LanternMode::Avoid with a lantern in view (kLightAvoidTiles)
    float anchorUrgency = 1.f; // Follow: longer out of the escort, the way back weighs more
    Vec2  anchorAim{};         // Follow: where the lantern is walking to (kAnchorAimMs)
    bool  lightInside = false; // ... and the player stands in its light now
    float escortRadius = 0.f;
    float tierRadius = 0.f;    // rel-64: escortRadius, or the lantern's own (Snapshot::lanternTier)
    float healRadius = 1e9f;   // rel-64: the lantern's 2.0 when the place to stand is smaller; otherwise out of reach
    // rel-33: outside escortRadius is a tier between hits and the target-in-reach tier (ComplexADFollow.h): a followed
    // player, or the lantern under the 2.0-tile rule; never with keys held (they correct the bot as before).
    bool  followTier = false;
    bool  anchorOld = false;
    float centrePull = 1.f;
    float rangeWeight = 1.f;
    float denseFade = 1.f;    // the range / crowd pulls in dense fire
    float threatFade = 1.f;   // the part of denseFade from charges, dash phases and packs
    float reachWeight = 1.f;  // out of the weapon's reach (range weight without the density fade)
    float nearBoost = 1.f;    // the near-miss term in dense fire
    int   beamWidth = kBeamWidth;
    uint64_t pursuers = 0;    // bit i: enemy i walks at the player (see kPursuerMinTpMs)
    uint64_t sitters = 0;     // bit i: enemy i sits in a passage on the held WASD line (see kSitTpMs)
    bool  airDeadline = false; // the air goal has a deadline to price (see kAirEmptyMs)
    float airLeftMs = 0.f;    // until the bar is empty
    float airMsPerTile = 0.f; // the walk to the vent
    float airHurtPerMs = 0.f; // HP per ms once it is empty
    float airRunPerMs = 0.f;  // its cost per ms spent off the vent with the bar empty
    float softMul = 1.f;      // the inferred costs while the deadline runs (kAirSoftFloor..1)
    bool  wallRoom = false;   // the near-wall charge measures walls (setting on and no key held, or an air route); else damaging ground only
    bool  exactShots = false; // exact hit test: no near band, no dense boost, no lane for shots
};

// What ending a plan at `p` costs in air: the HP lost walking on from there to
// the vent once the bar is empty, on DamageCost's scale. 0 inside the vent's
// radius, or while the air lasts the walk.
float AirDeadline(const Ctx& ctx, Vec2 p, float* fracOut = nullptr)
{
    if (fracOut) *fracOut = 0.f;
    if (!ctx.airDeadline) return 0.f;
    const Goal& a = ctx.s->air;
    const float d = Len(Sub(p, a.pos)) - a.radius;
    if (d <= 0.f) return 0.f;
    const float over = ctx.horizonMs + d * ctx.airMsPerTile - ctx.airLeftMs;
    if (over <= 0.f) return 0.f;
    const CoreInput& in = *ctx.in;
    const float hp = in.hp > 0.f ? in.hp : in.maxHp;
    const float lost = ctx.airHurtPerMs * over;
    const float frac = lost / hp;
    if (fracOut) *fracOut = frac;
    float low = 0.f;
    if (in.maxHp >= hp) {
        const float below = std::min(hp, kHitLowLine * in.maxHp) - std::max(hp - lost, 0.f);
        if (below > 0.f) low = kHitLowCost * below / in.maxHp;
    }
    // No base cost (it is not one hit) and no step at "lethal": a ramp, so
    // every tile nearer still counts when the walk is already too long.
    return kHitFracCost * std::min(frac, kAirDeadlineFracCap) + low +
           kHitLethalCost * std::clamp((frac - 0.5f) / 0.5f, 0.f, 1.f);
}

// Shooters and blockers for this solve; cells are filled on demand.
void PrepareRetreat(Ctx& ctx, RetreatField& f = g_retreat)
{
    f.valid = false;
    ctx.retreat = nullptr;
    if (!ctx.in->settings.avoidEnemies || !ctx.g->valid) return;
    const Snapshot& s = *ctx.s;
    f.shooterCount = f.blockerCount = 0;
    for (int i = 0; i < s.enemyCount; ++i) {
        const Enemy& e = s.enemies[i];
        if (SkipSpacing(e)) continue;
        if (e.shotSpeed > 0.f) f.shooter[f.shooterCount++] = e.pos;
        // An inferred firing radius alone cannot seal the retreat map.
        const float r = EstimatedRadius(e) ? e.contact :
            std::max({e.keepout,e.contact,e.caution,PressureRadius(e)});
        if (r > 0.f) {
            f.blocker[f.blockerCount] = e.pos;
            f.blockerR2[f.blockerCount++] = (r + kRetreatBlockPad) * (r + kRetreatBlockPad);
        }
    }
    if (f.shooterCount == 0) return;
    f.g = ctx.g;
    f.avoidHazard = ctx.avoidHazard;
    f.tx0 = static_cast<int>(std::floor(ctx.in->player.x)) - kRetreatSpan;
    f.ty0 = static_cast<int>(std::floor(ctx.in->player.y)) - kRetreatSpan;
    for (auto& c : f.lack) c.store(0xFF, std::memory_order_relaxed);
    f.valid = true;
    ctx.retreat = &f;
}

// Per-worker scratch.
struct alignas(64) Work {
    int      cand[kMaxProjectiles]{};
    int      candCount = 0;
    int      evaluated = 0;
    bool     keyFree = false; // scoring the held keys themselves (no override, no added step)
};

inline bool IsMoving(Vec2 d) { return LenSq(d) > 0.0025f; }

inline float ThreatScale(const Enemy& e);
// Where the target will be `ms` from now (see kTargetLeadCapTiles).
inline Vec2 TargetLead(const Target& t, float ms)
{
    const Vec2 lead = Mul(t.vel, std::min(ms, kEnemyLeadCapMs));
    const float len = Len(lead);
    return len > kTargetLeadCapTiles ? Add(t.pos, Mul(lead, kTargetLeadCapTiles / len)) : Add(t.pos, lead);
}

// rel-33: with the follow tier on, a plan that is hit (or charged by damaging ground) ranks below every plan that is not,
// whatever the tier's levels say (Follow::kLift, once per plan).
inline void FollowLift(Node& n, const Ctx& ctx)
{
    if (ctx.followTier && !n.followLifted) { n.followLifted = true; n.c.follow += Follow::kLift; }
}

// Grade actual penetration in exact mode. The first two grades apply
// only with optional slack. Every grade still counts as contact.
constexpr float kGradeShare[4] = { 0.4f, 0.5f, 0.9f, 1.f };
inline int ContactGrade(float insideBox)   // tiles inside the client's box; negative: in the slack only
{
    return insideBox < -0.5f * HitSlack() ? 0 : insideBox < 0.f ? 1 : insideBox < kExactSlackTiles ? 2 : 3;
}

// rel-67: the most one plan is charged for the time inside own places (ComplexADOwnBox.h): nine tenths of the cheapest hit there
// is, one without damage at the lowest grade in use, at the far end of the horizon, on the way out after the plan.
inline float OwnPlaceCap()
{
    return 0.9f * kHitBaseCost * kGradeShare[HitSlack() > 0.f ? 0 : 2] * 0.75f * kTerminalHitWeight;
}

// `frac`: the hit's damage as a fraction of the current HP (DamageCost's).
void AddHit(Node& n, float cost, float tMs, const Ctx& ctx, float frac, bool sitter = false)
{
    n.c.hits += cost * HitWeight(tMs, ctx.horizonMs) * (tMs > kHitDiscMs ? kHitDiscW : 1.f);
    ++n.hitCount;
    FollowLift(n, ctx);
    n.firstHitMs = std::min(n.firstHitMs, tMs);
    if (!sitter) n.firstBlockMs = std::min(n.firstBlockMs, tMs);
    if (tMs <= kIntentHandBackMs) n.soonDamage += frac;
}

// DamageCost's fraction back from its cost (lethal counts as all of it).
inline float CostFrac(float cost)
{
    if (cost >= kHitBaseCost + kHitLethalCost) return 1.f;
    if (cost < kHitBaseCost) return 0.15f;   // not from DamageCost: unknown
    return std::clamp((cost - kHitBaseCost) / kHitFracCost, 0.f, 1.5f);
}
inline float ThreatScale(const Enemy& e)
{
    if (e.shotCost <= 0.f) return 1.f;   // not known yet: as before
    return std::clamp(CostFrac(e.shotCost) / kThreatRefFrac, kThreatMinMul, kThreatMaxMul);
}

// Keep-outs and bodies stand for an unknown blast or volley: DamageCost's default.
constexpr float kUnknownHitFrac = 0.15f;

inline float UnitSpeed(const CoreInput& in, const Grid& g)
{
    if (!(in.speed > 0.f)) return 0.f;
    if (in.steadySpeed > 0.f && std::isfinite(in.steadySpeed)) return in.steadySpeed;
    return in.speed / (g.hasSpeedMods ? SpeedMulAt(g, in.player) : 1.f);
}

inline float WalkSpeed(const CoreInput& in, const Grid& g, Vec2 p, float unit)
{
    if (g.Index(int(std::floor(p.x)), int(std::floor(p.y))) ==
        g.Index(int(std::floor(in.player.x)), int(std::floor(in.player.y)))) return in.speed;
    if (in.steadySpeed > 0.f && SinkAt(g, in.player) && SinkAt(g, p)) return in.speed;
    return unit * (g.hasSpeedMods ? SpeedMulAt(g, p) : 1.f);
}

// What a conveyor under `from` does to the player over `stride` grid steps. The
// game adds it to the player's own motion and the player cannot refuse it, so it
// is never kept off damaging ground (that is charged instead).
inline Vec2 Drift(const Ctx& ctx, Vec2 from, Vec2 p, int stride)
{
    if (!ctx.g->hasPush) return p;
    const Vec2 v = PushAt(*ctx.g, from);
    if (v.x == 0.f && v.y == 0.f) return p;
    const Vec2 next = StepMove(*ctx.g, p, Mul(v, kStepMs), false);
    if (stride == 1) return next;
    return StepMove(*ctx.g, next, Mul(PushAt(*ctx.g, next), kStepMs), false);
}

// One step of the mover: heading `dir` (length = speed fraction) for `stride`
// grid steps, scaled by the ground speed under the start point, plus the push of
// a conveyor under it.
inline Vec2 Advance(const Ctx& ctx, Vec2 p, Vec2 dir, int stride, bool avoid)
{
    // The coarse 50 ms pass must see the same belt exits and speed changes
    // as the 25 ms path shown to the player.
    if (stride == 2 && (ctx.g->hasSpeedMods || ctx.g->hasPush || ctx.sinkStep > 0.f))
        return Advance(ctx, Advance(ctx, p, dir, 1, avoid), dir, 1, avoid);
    float step = ctx.baseStep * static_cast<float>(stride);
    if (ctx.g->hasSpeedMods || ctx.sinkStep > 0.f || ctx.in->speed * kStepMs != ctx.baseStep)
        step = WalkSpeed(*ctx.in, *ctx.g, p, ctx.baseStep / kStepMs) * kStepMs * stride;
    return Drift(ctx, p, StepMove(*ctx.g, p, Mul(dir, step), avoid), stride);
}

// Model a floor escape in the search itself. At a known static exit,
// reject the outward component and keep a legal slide. Re-enable floor
// blocking immediately on reaching clear ground. The unmodified WASD
// forecast still describes the actual input, including unsafe steps.
Vec2 ReturnHeading(const Ctx& ctx, Vec2 d)
{
    const Vec2 u = ctx.escape.dir;
    return Sub(d,Mul(u,std::min(0.f,Dot(u,d))));
}

inline Vec2 RouteStep(const Ctx& ctx, Vec2 p, Vec2 d, int stride, bool avoid, bool manual)
{
    if (manual || LenSq(ctx.escape.dir)==0.f)
        return Advance(ctx,p,d,stride,avoid);
    if (stride == 2) {
        p = RouteStep(ctx,p,d,1,avoid,false);
        return RouteStep(ctx,p,d,1,avoid,false);
    }
    const bool hot = OnHazard(*ctx.g,p);
    const Vec2 q = Advance(ctx,p,hot ? ReturnHeading(ctx,d) : d,1,!hot);
    if (!ClearStep(*ctx.g,p,q,!hot)) return p;
    return q;
}

// Broad phase for one segment: projectiles whose bounds over [k0, k1] come
// within `reach` of the player's swept box.
void GatherCandidates(const Ctx& ctx, Work& w, Vec2 p, float moveReach, int k0, int k1)
{
    w.candCount = 0;
    const float reach = moveReach + kLaneWidthTiles + kLaneReachTiles;
    const float minX = p.x - reach, maxX = p.x + reach;
    const float minY = p.y - reach, maxY = p.y + reach;
    const int b0 = std::max(0, k0 / kBucketSteps);
    const int b1 = std::min(kBuckets - 1, k1 / kBucketSteps);
    const Snapshot& s = *ctx.s;
    const int n = s.projectileCount;
    if (!n || b0 > b1) return;
#if defined(COMPLEXAD_SSE2)
    const auto lx = _mm_set1_ps(minX), hx = _mm_set1_ps(maxX);
    const auto ly = _mm_set1_ps(minY), hy = _mm_set1_ps(maxY);
    const auto overlaps = [&](const BroadPhase::Four& q) {
        const auto x = _mm_and_ps(_mm_cmple_ps(q.x0,hx), _mm_cmple_ps(lx,q.x1));
        const auto y = _mm_and_ps(_mm_cmple_ps(q.y0,hy), _mm_cmple_ps(ly,q.y1));
        return _mm_and_ps(x,y);
    };
    const auto* first = ctx.bp->boxes[b0];
    const auto* last = ctx.bp->boxes[b1];
    for (int i = 0; i < n; i += 4) {
        auto mask = overlaps(first[i/4]);
        if (b1 != b0) mask = _mm_or_ps(mask,overlaps(last[i/4]));
        for (int b = b0+1; b < b1; ++b) mask = _mm_or_ps(mask,overlaps(ctx.bp->boxes[b][i/4]));
        unsigned bits = static_cast<unsigned>(_mm_movemask_ps(mask));
        if (i+4 > n) bits &= (1u << (n-i)) - 1u;
        static constexpr int firstBit[16] = {0,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0};
        while (bits) {
            w.cand[w.candCount++] = i + firstBit[bits];
            bits &= bits - 1;
        }
    }
#else
    for (int i = 0; i < n; ++i) {
        for (int b = b0; b <= b1; ++b) {
            const Box& q = s.shotBounds[b][i];
            if (q.minX <= maxX && q.maxX >= minX && q.minY <= maxY && q.maxY >= minY) {
                w.cand[w.candCount++] = i;
                break;
            }
        }
    }
#endif
}

// Threat evaluation for the player moving p0 -> p1 between grid steps k and k+1.
// `soft` scales the comfort terms (terminal tail uses a reduced weight);
// `hitScale` the hit costs.
void EvalStep(Node& n, const Ctx& ctx, const Work& w, Vec2 p0, Vec2 p1, int k, int stride, float hitScale, float soft, float* keepoutDepth = nullptr)
{
    const int k1 = k + stride;
    const float tMs = static_cast<float>(k1) * kStepMs;
    // Per-step soft charges scale with the step's length.
    const float disc = Discount(tMs) * soft * ctx.risk * static_cast<float>(stride);
    float worstNear = 0.f, worstGraze = 0.f;
    float worstLane = 0.f, laneSum = 0.f;
    // The lane term is smooth and the widest-reaching one, so it runs once per
    // 100 ms at the matching weight (every 4th 25 ms step, every 2nd 50 ms step).
    const bool laneStep = (k & 3) == 0;
    const float laneMul = stride > 1 ? 2.f : 4.f;
    const Snapshot& s = *ctx.s;
    const Hot* hot = ctx.bp->hot;
    const Vec2* posK1 = s.shotPos[k1];

    // rel-67: a place not to stand on or walk onto: the time spent inside, swept. In c.hits, as the time inside a blast is, so that
    // no rule that asks for a clean plan takes one that stands there; no hitCount, so it is never a hit and never "unavoidable".
    if (s.ownBoxCount)
        if (const float share = OwnBox::ShareInside(s, p0, p1); share > 0.f) {
            const float mid = (static_cast<float>(k) + 0.5f * static_cast<float>(stride)) * kStepMs;
            const float add = std::min(Per100(kOwnPlacePer100) * static_cast<float>(stride) * share * Discount(mid) * hitScale, std::max(0.f, OwnPlaceCap() - n.ownPlace));
            n.ownPlace += add; n.c.hits += add;
        }
    // A speed tile or conveyor can exceed the ordinary two-step allowance.
    const bool keyShift = !w.keyFree && tMs <= kKeyStepTestMs && LenSq(ctx.keyStep) > 0.f;
    const Vec2 ks = keyShift ? Mul(ctx.keyStep, kKeyStepTestFrac) : Vec2{};
    const float extraMotion = std::max(0.f, Cheb(p1.x-p0.x,p1.y-p0.y) - 2.f*0.016f*kStepMs) + Cheb(ks.x, ks.y);

    // ── Projectiles ──────────────────────────────────────────────────────────
    for (int ci = 0; ci < w.candCount; ++ci) {
        const int i = w.cand[ci];
        const Hot& pr = hot[i];
        const Projectile& threat = s.projectiles[i];
        if (k >= pr.last) continue;
        const bool beam = pr.beam;
        // rel-42: inside the gap of a late update there is no frame. The client puts every shot straight at its place after the
        // gap and tests for contact there, so only the step the gap ends in can hit (swept, as every other step is).
        if (k1 < ctx.lateSteps && !beam) continue;
        if (k1 <= pr.first) {
            if (pr.harmless) continue;
            // Not live yet (a beam about to fire, a shot about to spawn): the
            // spot it will cover is already a bad place to be standing.
            if (threat.pulseBeam) {
                // A late crossing in a descending row can leave no way
                // off the line. Reserve room for a turn over the last
                // 400 ms. Still allow a clean early crossing.
                const float remaining = (pr.first-k1)*kStepMs;
                if (remaining < Kogbold::kReserveMs) {
                    const Vec2 origin = s.shotPos[pr.first][i];
                    const float gap = PointSegDist(p1, origin, Add(origin, Mul(threat.beamDir, threat.beamLen)))
                                    - pr.truthHalf - HitSlack();
                    const float depth = std::clamp((0.3f-gap)/0.9f, 0.f, 1.f);
                    n.c.nearMiss += Per100(100.f)*stride*soft*depth*(1.f-remaining/Kogbold::kReserveMs);
                }
            } else if (k + kBucketSteps * 2 >= pr.first && laneStep) {
                const Vec2 bf = s.shotPos[pr.first][i];
                const float m = (beam
                    ? std::sqrt(ctx.bp->beams[i].DistanceSq(Sub(p1, bf)))
                    : Cheb(bf.x - p1.x, bf.y - p1.y)) - pr.truthHalf;
                if (m < kNearBandTiles) {   // a shot or beam not live yet: its own mechanism, kept in the exact mode
                    const float v = 1.f - std::max(0.f, m) / kNearBandTiles;
                    worstNear = std::max(worstNear, v * v);
                }
            }
            continue;
        }
        // Most shots are fully live and outside the scoring radius. Avoid
        // touching their cold data or computing partial times on that path.
        const int sampleEnd = std::min(k1, static_cast<int>(pr.last));
        const Vec2 b1 = sampleEnd == k1 ? posK1[i] : s.shotPos[sampleEnd][i];
        float u = 1.f;
        Vec2 playerEnd = p1;
        if (k1 >= pr.last) {
            const float end = static_cast<float>(pr.last - 1) + s.projectiles[i].finalStepFraction;
            u = std::clamp((end - k) / stride, 0.f, 1.f);
            if (u <= 0.f) continue;
            if (u < 1.f) playerEnd = Add(p0, Mul(Sub(p1, p0), u));
        }
        const float rx1 = b1.x - playerEnd.x, ry1 = b1.y - playerEnd.y;
        const float c1 = Cheb(rx1, ry1);
        if (c1 > (laneStep ? pr.reach : pr.nearReach) + extraMotion) continue;
        const int sampleStart = std::max(k, static_cast<int>(pr.first));
        const Vec2 playerStart = sampleStart == k ? p0 : Add(p0, Mul(Sub(p1, p0), 0.5f));
        const bool split = sampleStart + 1 < sampleEnd;
        float dist;
        if (beam) {
            // Test relative motion, including the interior of a 50 ms stride.
            const Beam::Shape& shape = ctx.bp->beams[i];
            const Vec2 a = Sub(playerStart, s.shotPos[sampleStart][i]);
            const Vec2 b{ -rx1, -ry1 };
            if (split) {
                const Vec2 mid = Sub(Add(p0, Mul(Sub(p1, p0), 0.5f)), s.shotPos[sampleStart + 1][i]);
                dist = std::sqrt(std::min(shape.SweepSq(a, mid), shape.SweepSq(mid, b)));
            } else {
                dist = std::sqrt(shape.SweepSq(a, b));
            }
            if (threat.pulseBeam) {
                const float radius = pr.truthHalf + HitSlack();
                const float endDist = std::sqrt(shape.DistanceSq(b));
                if (endDist <= radius && radius > 0.f) {
                    const float startU = std::clamp(static_cast<float>(sampleStart-k)/stride, 0.f, 1.f);
                    const float ms = std::max(0.f, u-startU)*stride*kStepMs;
                    const float depth = (radius-endDist)/radius;
                    n.c.hits += hitScale*pr.hitCost*(ms/Kogbold::kPulseMs)*(0.75f+0.5f*depth);
                }
            }
            // At the start of a frame the player can already be inside the
            // planning pad but outside the true radius. Allow a step straight
            // out of that pad. Never excuse a sweep through the actual beam.
            if (!threat.pulseBeam && k == 0 && dist > pr.truthHalf && dist < pr.truthHalf + HitSlack() &&
                shape.DistanceSq(a) <= dist * dist + 1e-5f)
                dist = std::sqrt(shape.DistanceSq(b));
        } else {
            const Vec2 b0 = s.shotPos[sampleStart][i];
            const float rx0 = b0.x - playerStart.x, ry0 = b0.y - playerStart.y;
            const float c0 = Cheb(rx0, ry0);
            // A midpoint replaces the long chord entirely. Previously
            // its exact minimum was calculated and overwritten on every split.
            const float bound = pr.truthHalf + HitSlack() + std::max(pr.pad, kNearBandTiles);
            if (!split) {
                const float lo = std::min(c0, c1);
                dist = lo - Cheb(rx1 - rx0, ry1 - ry0) < bound
                    ? MinChebOnSegment(rx0, ry0, rx1, ry1) : lo;
            } else {
                // A 50 ms chord can miss a turn in the already sampled 25 ms
                // trajectory. Evaluate both relative-motion segments.
                const int mid = sampleStart + 1;
                const float midU = static_cast<float>(mid - k) / static_cast<float>(stride);
                const Vec2 playerMid = Add(p0, Mul(Sub(p1, p0), midU));
                const Vec2 shotMid = s.shotPos[mid][i];
                const float mx = shotMid.x - playerMid.x, my = shotMid.y - playerMid.y;
                const float cm = Cheb(mx, my);
                const float lo = std::min(c0, cm), hi = std::min(cm, c1);
                const float first = (lo - Cheb(mx-rx0, my-ry0) < bound)
                    ? MinChebOnSegment(rx0, ry0, mx, my) : lo;
                const float second = (hi - Cheb(rx1-mx, ry1-my) < bound)
                    ? MinChebOnSegment(mx, my, rx1, ry1) : hi;
                dist = std::min(first, second);
            }
            // The key step lands after the command: test the shifted spot and
            // the middle of the shift (a box sweeps it within the frame).
            if (keyShift && dist < bound + Cheb(ks.x, ks.y)) {
                const float hx = ks.x * .5f, hy = ks.y * .5f;
                dist = std::min({ dist,
                    MinChebOnSegment(rx0 - ks.x, ry0 - ks.y, rx1 - ks.x, ry1 - ks.y),
                    MinChebOnSegment(rx0 - hx, ry0 - hy, rx1 - hx, ry1 - hy) });
            }
        }
        // Clearance from the game's own hit box less any opted-in slack. Zero or less is
        // a hit, inside the pad a graze, inside the band a near miss.
        const float margin = dist - pr.truthHalf - HitSlack();
        n.minMargin = std::min(n.minMargin, margin);
        if (margin <= 0.f) {
            // A shot that hit is gone: count it once. Checked only here — a
            // per-candidate check cost more than everything else in a plan that
            // had already taken a few hits in dense fire.
            uint64_t& word = n.hitBits[i >> 6];
            const uint64_t bit = 1ull << (i & 63);
            const bool graded = !s.contactFlat && !threat.pulseBeam;
            const int grade = graded ? ContactGrade(pr.truthHalf - dist) : 3;
            uint64_t& g0 = n.gradeBits[0][i >> 6]; uint64_t& g1 = n.gradeBits[1][i >> 6];
            if (graded && (word & bit) && !pr.harmless) {   // the same contact, deeper than it was
                const int had = (g0 & bit ? 1 : 0) | (g1 & bit ? 2 : 0);
                if (grade > had) {
                    n.c.hits += pr.hitCost * hitScale * (kGradeShare[grade] - kGradeShare[had]) * HitWeight((k + stride*u)*kStepMs, ctx.horizonMs);
                    g0 = (g0 & ~bit) | (grade & 1 ? bit : 0); g1 = (g1 & ~bit) | (grade & 2 ? bit : 0);
                }
            }
            if (!(word & bit)) {
                word |= bit;
                if (graded) { if (grade & 1) g0 |= bit; if (grade & 2) g1 |= bit; }
                if (pr.harmless) n.c.nearMiss += pr.hitCost * hitScale;   // no hit: no "unavoidable", no hand-over
                else {
                    // Report the start of the clipped interval for a
                    // swept pulse. A 50 ms stride can start on ignition.
                    const float at = threat.pulseBeam ? static_cast<float>(sampleStart) : k + stride*u;
                    AddHit(n, pr.hitCost * hitScale * kGradeShare[grade], at*kStepMs, ctx, CostFrac(pr.hitCost));
                    // rel-43: held here from now on: what the shots and zones already known do to this spot meanwhile is
                    // charged by the same tests as everything else (SimSegment, TailFrom, TailPath).
                    if (!s.paralyseFree && threat.paralyseMs > 0.f) n.heldUntilMs = std::max(n.heldUntilMs, at*kStepMs + threat.paralyseMs);
                }
            }
            continue;
        }
        if (pr.harmless) continue;   // nothing to keep a margin from
        if (margin < pr.pad) worstGraze = std::max(worstGraze, 1.f - margin / pr.pad);
        if (margin < kNearBandTiles && !ctx.exactShots) {
            const float v = 1.f - margin / kNearBandTiles;
            worstNear = std::max(worstNear, v * v);
        }
        // Lane: standing in front of a moving shot, inside its path. Flat across
        // the whole look-ahead on purpose — a lane cost that fades with distance
        // rewards running AHEAD of the shot (backing down its lane). A sidestep
        // leaves the lane in ~200 ms; backing away stays in it until the shot
        // catches up.
        if (laneStep && pr.speed > 1e-5f && !ctx.exactShots) {
            const Vec2 u = s.shotHeading[sampleEnd][i];
            const float along = -(u.x * rx1 + u.y * ry1);
            const float cross = std::fabs(u.x * ry1 - u.y * rx1);
            const float width = pr.truthHalf + pr.pad + kLaneWidthTiles;
            // The lane runs to the end of the shot's life, not a fixed window:
            // a window rewards outrunning its edge, i.e. backing down the lane.
            const float lifeAhead = pr.speed * kStepMs * static_cast<float>(pr.last - k1);
            if (along > 0.f && cross < width && along < lifeAhead) {
                const float l = 1.f - cross / width;
                worstLane = std::max(worstLane, l);
                laneSum += l;
            }
        }
    }

    // ── Zones (AOE landings, novas, persistent fields) ──────────────────────
    const float zonePad = ZonePad::Comfort(ctx.in->settings.comfortTiles, s.aoePadOld);
    const float zoneBand = ZonePad::Band(s.aoePadOld);
    for (int i = 0; i < s.zoneCount; ++i) {
        const Zone& z = s.zones[i];
        const float t0 = static_cast<float>(k) * kStepMs;
        if (tMs < z.tStartMs - 300.f || t0 > z.tEndMs) continue;
        const float d = Len(Sub(p1, ZoneAt(z, tMs))) - z.r - zonePad;
        const bool live = tMs >= z.tStartMs - kStepMs;   // one step of timing slack
        // Clip the player segment to the zone's active interval before testing
        // the swept circle. Keep the existing one-step early timing slack.
        const float from = std::max(t0, z.tStartMs - kStepMs);
        const float to = std::min(tMs, z.tEndMs);
        const float radius = z.r + zonePad;
        float contactMs = tMs;
        bool contact = false;
        if (radius > 0.f && from <= to) {
            const float duration = tMs - t0;
            const Vec2 delta = Sub(p1, p0);
            const Vec2 a = Add(p0, Mul(delta, (from - t0) / duration));
            const Vec2 b = Add(p0, Mul(delta, (to - t0) / duration));
            // Relative motion over the clipped interval catches a crossing
            // even when neither endpoint lies in the moving disc.
            const Vec2 v = Sub(Sub(b, a), Mul(z.velocityPerMs, to - from));
            const Vec2 rel = Sub(a, ZoneAt(z, from));
            const float aa = LenSq(v), cc = LenSq(rel) - radius * radius;
            if (cc < 0.f) { contact = true; contactMs = from; }
            else if (aa > 1e-12f) {
                const float bb = Dot(rel, v);
                const float discZone = bb * bb - aa * cc;
                if (discZone > 0.f) {
                    const float enter = (-bb - std::sqrt(discZone)) / aa;
                    const float exit = (-bb + std::sqrt(discZone)) / aa;
                    if (enter < 1.f && exit > 0.f) {
                        contact = true;
                        contactMs = from + std::max(0.f, enter) * (to - from);
                    }
                }
            }
        }
        if (contact) {
            if (i < 64 && !(n.zoneHit & (1ull << i))) {
                n.zoneHit |= (1ull << i);
                AddHit(n, z.hitCost * hitScale, contactMs, ctx, CostFrac(z.hitCost));
            }
            // Every step spent inside also costs, scaled by depth: a persistent
            // field (or a blast the player is already in) must have a gradient
            // toward its nearest edge, not one flat penalty for every plan.
            if (d < 0.f && tMs <= z.tEndMs)
                n.c.hits += Per100(kInsidePer100) * static_cast<float>(stride) * std::min(-d, 2.f) * hitScale;
            continue;
        }
        if (tMs > z.tEndMs) continue;
        // R11h: nothing outside the zone's own edge (the band used to reach 0.6 tiles out). Inside a zone that
        // is not live at this step the charge is as before.
        if (zoneBand > 0.f ? d < zoneBand : d < 0.f) {
            const float v = zoneBand > 0.f ? 1.f - std::max(0.f, d) / zoneBand : 1.f;
            worstNear = std::max(worstNear, v * v * (live ? 1.f : 0.6f));
        }
    }

    // ── Enemies: bodies and keep-outs (hard), close quarters (soft) ─────────
    if (ctx.in->settings.avoidEnemies && (stride > 1 || (k & 1) == 0)) {
        float worstPressure = 0.f, pressureSum = 0.f, worstCaution = 0.f, cautionSum = 0.f, pursuit = 0.f, ambush = 0.f;
        float proxyInsideWorst = 0.f, proxyInsideSum = 0.f;
        const float enemyBefore = n.c.enemy;
        for (int i = 0; i < s.enemyCount; ++i) {
            const Enemy& e = s.enemies[i];
            if (SkipSpacing(e)) continue;
            const bool sitter = i < 64 && (ctx.sitters & (1ull << i));
            const float lead = std::min(tMs, kEnemyLeadCapMs);
            Vec2 c = Add(e.pos, Mul(e.vel, lead));
            Vec2 heading = e.vel;
            const bool pursuer = i < 64 && (ctx.pursuers & (1ull << i));
            if (pursuer) {
                const Vec2 to = Sub(p1, e.pos);
                const float tl = Len(to);
                if (tl > 1e-3f) {
                    const float sp = Len(e.vel);
                    const float run = std::min(sp * std::min(tMs, kPursuerLeadCapMs), std::max(0.f, tl - kPursuerStopTiles));
                    c = Add(e.pos, Mul(to, run / tl));
                    heading = Mul(to, sp / tl);
                }
            }
            const float uCap = e.lunge ? std::max(kEnemyUncertCap, e.vmax * kEnemyLungeCapMs) : kEnemyUncertCap;
            float u = std::min(e.vmax * (tMs + kEnemyLatencyMs) * kEnemyUncertFrac, uCap);
            if (e.isTarget && !e.dashing && ctx.rangeActive && s.target.bandHi > 0.f)
                u = std::min(u, std::max(0.f, s.target.bandHi - kTargetFireRingTiles - std::max(e.keepout, e.contact)));
            Vec2 ahead = Mul(e.vel, kEnemyDisplayLagMs);
            if (const float l = Len(ahead); l > kEnemyLagCapTiles) ahead = Mul(ahead, kEnemyLagCapTiles / l);
            const Vec2 straight = Add(e.pos, Mul(e.vel, lead));
            const float dStraight = PointSegDist(p1, straight, Add(straight, ahead));
            float d = dStraight;
            if (pursuer) {
                Vec2 follow = Mul(heading, kEnemyDisplayLagMs);
                if (const float l = Len(follow); l > kEnemyLagCapTiles) follow = Mul(follow, kEnemyLagCapTiles / l);
                d = PointSegDist(p1, c, Add(c, follow));
            }
            // Sweep player and linearly forecast enemy motion across this step.
            // Keeping only the endpoint misses an entire body crossing between samples.
            const float prevLead = std::min(std::max(0.f, tMs - stride * kStepMs), kEnemyLeadCapMs);
            const Vec2 bodyRelative0 = Sub(p0, Add(e.pos, Mul(e.vel, prevLead)));
            const Vec2 bodyRelative1 = Sub(p1, straight);
            const float proxyBodyDist = PointSegDist({0.f, 0.f}, bodyRelative0, bodyRelative1);
            if (EstimatedRadius(e) && e.contact > 0.f && proxyBodyDist < e.contact) {
                if (i < 64 && !(n.proxyBodyHit & (1ull << i))) {
                    n.proxyBodyHit |= (1ull << i);
                    const float bodyCost = e.shotCost > 0.f ? e.shotCost : kContactCost;
                    AddHit(n, bodyCost * hitScale, tMs, ctx,
                           e.shotCost > 0.f ? CostFrac(e.shotCost) : kUnknownHitFrac, sitter);
                }
                n.c.hits += Per100(kInsidePer100) * 2.f * std::min(e.contact - proxyBodyDist, 3.f) * hitScale * ThreatScale(e);
            }
            const float hardR = std::max(e.keepout, e.contact);
            if (EstimatedRadius(e)) {
                const float v = e.keepout > e.contact ? ProximityWeight(dStraight,e.contact,e.keepout+(e.narrowPressure ? 0.f : 0.5f*u)) : 0.f;
                const float inside = Per100(kInsidePer100)*2.f*3.f*v*hitScale*ThreatScale(e);
                proxyInsideWorst = std::max(proxyInsideWorst,inside);
                proxyInsideSum += inside;
            } else if (hardR > 0.f) {
                const float mHard = dStraight - hardR;
                const float m = mHard - (e.keepout > 0.f ? u : 0.5f * u);
                if (mHard < 0.f) {
                    if (i < 64 && !(n.enemyHit & (1ull << i))) {
                        n.enemyHit |= (1ull << i);
                        const bool ko = e.keepout >= e.contact;
                        // A body or a rusher keep-out stands for its next shot from close by:
                        // what its type's shots were seen to cost, when known.
                        const float known = e.shotCost > 0.f ? e.shotCost : 0.f;
                        const float cost = ko && e.keepoutCost > 0.f ? e.keepoutCost
                                         : (known > 0.f ? known : (ko ? kKeepoutCost : kContactCost));
                        AddHit(n, cost * hitScale, tMs, ctx, ko && e.keepoutCost > 0.f ? CostFrac(e.keepoutCost)
                                                                                     : (known > 0.f ? CostFrac(known) : kUnknownHitFrac), sitter);
                    }
                    const float inside = Per100(kInsidePer100) * 2.f * std::min(-mHard, 3.f) * hitScale * ThreatScale(e);
                    // The entry was charged as a hit; the depth is a slope out
                    // of it, and gives way to the air deadline: the Reef's
                    // vents lie inside the keep-outs of what swarms round them,
                    // and with the depth at full price every plan waited at
                    // the keep-out's edge "to enter later" until the HP was gone.
                    {
                        n.c.hits += inside * ctx.softMul;
                        // Separate the depth slope of a charged, non-dashing
                        // radius, including display lead. Entries stay charged.
                        if (keepoutDepth && e.keepout > e.contact && !e.dashing &&
                            !e.lunge &&
                            proxyBodyDist >= e.contact)
                            *keepoutDepth += inside * ctx.softMul;
                    }
                } else if (m < 0.f) {
                    if (!(e.reefSpawn && s.reefAir != ReefAir::Off))
                        n.c.enemy += Per100(kInsidePer100) * 2.f * std::min(-m, 3.f) * Discount(tMs) * soft * ThreatScale(e);
                } else if (m < 1.f) {
                    worstNear = std::max(worstNear, (1.f - m) * (1.f - m) * 0.7f);
                }
            }
            // No change to contact, blast, chase or ambush costs.
            const float threat = ThreatScale(e) * (e.weakPressure ? 0.25f : 1.f);
            if (e.caution > 0.f) {
                // Reef minions already have the ring in their caution. Count
                // its uncertain extension once, with bounded crowd pressure.
                const float extra = e.narrowPressure && EstimatedRadius(e) ? 0.f :
                    e.reefSpawn && s.reefAir != ReefAir::Off ? u : 0.5f * u;
                const float m = d - e.caution - extra;
                if (m < 0.f) {
                    const float v = std::min(-m, 2.f) * threat;
                    worstCaution = std::max(worstCaution, v);
                    cautionSum += v;
                }
            }
            const float pursuitTiles = e.narrowPressure && EstimatedRadius(e) ? 1.2f : kPursuitTiles;
            if (pursuer && d < pursuitTiles) {
                const float v = 1.f - d / pursuitTiles;
                pursuit += v * v;
            }
            if (e.shotSpeed <= 0.f) continue;   // cannot shoot: only its body and keep-out matter
            if (e.ambushCost > 0.f) {
                const float leftMs = std::max(0.f, dStraight - kAmbushShotHalf) / e.shotSpeed;
                if (leftMs < kAmbushReactMs) {
                    const float v = 1.f - leftMs / kAmbushReactMs;
                    ambush = std::max(ambush, v * v * e.ambushCost);
                }
            }
            const float react = PressureRadius(e) + (e.narrowPressure && EstimatedRadius(e) ? 0.f : 0.5f * u);
            if (d < react) {
                const float v = 1.f - d / react;
                worstPressure = std::max(worstPressure, v * v * threat);
                pressureSum += v * v * threat;
            }
        }
        n.c.enemy += 0.1f * (proxyInsideWorst + 0.35f * std::min(proxyInsideWorst * 3.f, std::max(0.f, proxyInsideSum - proxyInsideWorst)));
        const float pressure = worstPressure +
            kPressureCrowdFrac * std::min(kPressureCrowdCap, std::max(0.f, pressureSum - worstPressure));
        n.c.enemy += Per100(kPressurePer100) * (stride > 1 ? 1.f : 2.f) * pressure * disc;
        const float caution = worstCaution +
            kPressureCrowdFrac * std::min(kPressureCrowdCap, std::max(0.f, cautionSum - worstCaution));
        n.c.enemy += Per100(kCautionPer100) * 2.f * caution * Discount(tMs) * soft;
        n.c.enemy += Per100(kPursuitPer100) * 2.f * pursuit * Discount(tMs) * soft;
        // Sampled every 50 ms at a 25 ms stride, every stride otherwise.
        n.c.enemy += ambush * kAmbushPerSec * kStepMs * static_cast<float>(stride > 1 ? stride : 2) / 1000.f * soft;
        // All of it inferred (hits went to c.hits): it gives way to the air deadline.
        if (ctx.softMul < 1.f) n.c.enemy = enemyBefore + (n.c.enemy - enemyBefore) * ctx.softMul;
    } else if (stride > 1 || (k & 1) == 0) {
        // ── Point-blank guard (entity avoidance off; see kPointBlankTiles) ──
        float guard = 0.f;
        for (int i = 0; i < s.enemyCount; ++i) {
            const Enemy& e = s.enemies[i];
            if (e.pointBlankCost <= 0.f) continue;   // a hard hitter that is firing (Sensors)
            if (i < 64 && (ctx.sitters & (1ull << i))) continue;
            const Vec2 c = Add(e.pos, Mul(e.vel, std::min(tMs, kEnemyLeadCapMs)));
            Vec2 ahead = Mul(e.vel, kEnemyDisplayLagMs);
            if (const float l = Len(ahead); l > kEnemyLagCapTiles) ahead = Mul(ahead, kEnemyLagCapTiles / l);
            const float d = PointSegDist(p1, c, Add(c, ahead));
            const float spawn = SpawnHitOn(s) ? SpawnHitTiles(e) : 0.f;
            if (spawn > 0.f && tMs >= kSpawnReactMs && i < 64 && !(n.spawnHit & (1ull << i)) && d < spawn) {
                n.spawnHit |= 1ull << i;
                AddHit(n, e.pointBlankCost * hitScale, tMs, ctx, CostFrac(e.pointBlankCost));
            }
            const float radius = std::max(kPointBlankTiles, spawn) + e.pointBlankPad;
            if (d >= radius) continue;
            const float v = 1.f - d / radius;
            guard = std::max(guard, v * v * e.pointBlankCost);
        }
        float add = guard * kGuardMul * kAmbushPerSec * kStepMs * static_cast<float>(stride > 1 ? stride : 2) / 1000.f * soft;
        if (ctx.softMul < 1.f) add *= ctx.softMul;
        n.c.enemy += add;
    }

    if ((s.shooterCount || s.spin.has) && tMs <= 650.f)
        n.c.enemy += Spacing::Cost(s,p0,p1,tMs)*disc*ctx.softMul;
    n.c.nearMiss += Per100(kNearPer100) * worstNear * disc * ctx.nearBoost + Per100(kGrazePer100) * worstGraze * disc;
    const float lane = worstLane + kLaneCrowdFrac * std::min(kLaneCrowdCap, std::max(0.f, laneSum - worstLane));
    n.c.lane += Per100(kLanePer100) * laneMul * lane * disc;

    // ── Damaging ground (a timed vent only while it is on) ──────────────────
    if (ctx.g->groundRule) {
        // R11k: one hit for every damaging square a frame can land on whose own 500 ms timer has run out,
        // and one more for each further 500 ms on the same square (ComplexADGroundRule.h).
        const CoreInput& gin = *ctx.in;
        GroundRule::Step(*ctx.g, n.ground, p0, p1, static_cast<float>(k) * kStepMs, tMs, [&](int tx, int ty, float t) {
            n.c.ground += DamageCost(GroundRule::Damage(*ctx.g, tx, ty), true, 0.f, gin.hp > 0.f ? gin.hp : gin.maxHp, gin.maxHp) * hitScale;
            n.firstGroundMs = std::min(n.firstGroundMs, t);
            FollowLift(n, ctx);
        });
    } else if (HazardAt(*ctx.g, p1, tMs)) {
        n.c.ground += kHazardPerStep * static_cast<float>(stride) * hitScale;
        n.firstGroundMs = std::min(n.firstGroundMs, tMs);
        FollowLift(n, ctx);
    }
}

inline bool Wallish(uint8_t f)
{
    return !(f & kTileKnown) || (f & (kTileBlocked | kTileFullOcc));
}

inline bool FloorEdge(uint8_t f)
{
    return Wallish(f) || (f & kTileDamaging);
}

// Exact distance from `p` to the nearest wall or damaging square (unknown
// squares count: they are off the map), capped at kWallNearTiles.
float WallDistance(const Grid& g, Vec2 p, bool damagingOnly = false)
{
    const int x0 = static_cast<int>(std::floor(p.x - kWallNearTiles));
    const int x1 = static_cast<int>(std::floor(p.x + kWallNearTiles));
    const int y0 = static_cast<int>(std::floor(p.y - kWallNearTiles));
    const int y1 = static_cast<int>(std::floor(p.y + kWallNearTiles));
    float best2 = kWallNearTiles * kWallNearTiles;
    for (int ty = y0; ty <= y1; ++ty) {
        const float dy = std::max({ static_cast<float>(ty) - p.y, 0.f, p.y - static_cast<float>(ty + 1) });
        if (dy * dy >= best2) continue;
        for (int tx = x0; tx <= x1; ++tx) {
            if (damagingOnly ? !(g(tx, ty) & kTileDamaging) : !FloorEdge(g(tx, ty))) continue;
            const float dx = std::max({ static_cast<float>(tx) - p.x, 0.f, p.x - static_cast<float>(tx + 1) });
            best2 = std::min(best2, dx * dx + dy * dy);
        }
    }
    return std::sqrt(best2);
}

// Where the player is at one point in time (charged per `ms`): firing range and
// line of sight to the target, room to dodge, walls, unexplored ground, goals.
void EvalPlace(Node& n, const Ctx& ctx, Vec2 p, float tMs, float ms)
{
    const float scale = ms / 100.f;
    const Snapshot& s = *ctx.s;
    if (ctx.rangeActive) {
        const Target& t = s.target;
        const Vec2 tp = TargetLead(t, tMs);
        const float d = Len(Sub(p, tp));
        float err;
        if (t.bandHi > 0.f) err = d < t.bandLo ? t.bandLo - d : (d > t.bandHi ? d - t.bandHi : 0.f);
        else                err = std::max(0.f, std::fabs(d - t.preferDist) - t.tolerance);
        // Quadratic near the band, linear far out: a far target must still pull
        // (a capped cost has no gradient, and the search then cannot tell
        // "toward it" from "stand").
        float cost = kRangePer100 * (err <= 2.f ? err * err : 4.f + kRangeFarSlope * (std::min(err, kRangeFarCap) - 2.f)) * scale;
        const float reach = t.maxRange - 0.25f;
        n.c.range += cost * ctx.rangeWeight;
        // Out of the weapon's reach the target takes nothing: not faded in
        // dense fire as the band's shaping is, only by a charge, a dash phase
        // or low HP (ctx.reachWeight).
        if (d > reach) n.c.range += kOutOfRangePer100 * std::min(d - reach + 0.5f, kOutOfRangeCap) * scale * ctx.reachWeight;
        if (ctx.reachTier && d > reach) n.c.range += kReachOutPer100 * scale * ctx.reachWeight;
        if (!t.shotPassesCover && ctx.g->valid && d > 0.5f && !LineOfSight(*ctx.g, p, tp))
            n.c.los += kLosPer100 * scale;
    }

    const float spaceBefore = n.c.space, wallsBefore = n.c.walls;
    if (ctx.retreat) {
        const float lack = RetreatLack(*ctx.retreat, p);
        if (lack > 0.f) n.c.space += kRetreatPer100 * lack * Discount(tMs) * scale;
    }

    const Grid& g = *ctx.g;
    if (g.annotated) {
        const int i = g.Index(static_cast<int>(std::floor(p.x)), static_cast<int>(std::floor(p.y)));
        if (i >= 0) {
            const float disc = Discount(tMs) * scale;
            if (g.aux[i] & kAuxNearWall) {   // the one wall rule; the edge of damaging ground always counts
                const float d = WallDistance(g, p, !ctx.wallRoom);
                if (d < kWallNearTiles) {
                    const float v = 1.f - d / kWallNearTiles;
                    n.c.walls += kWallNearPer100 * v * v * scale * (0.5f + 0.5f * Discount(tMs));
                }
            }
            if (g.flags[i] & kTileSink) n.c.space += kSinkPer100 * disc;
            if (ctx.exploreActive && !(g.aux[i] & kAuxVisited) && (g.flags[i] & kTileKnown))
                n.c.space += kFrontierPer100 * disc;
        }
    }
    if (ctx.softMul < 1.f) {
        n.c.space = spaceBefore + (n.c.space - spaceBefore) * ctx.softMul;
        n.c.walls = wallsBefore + (n.c.walls - wallsBefore) * ctx.softMul;
    }
    // rel-54: a place knives were launched from (Dammah). Soft positioning only: no invented shot, collision or forbidden lane, so
    // crossing stays possible. An observed place, not an inferred cost: the air deadline's softMul does not fade it.
    if (s.launch.count && s.launch.Contains(p))
        n.c.space += kGrazePer100 * Discount(tMs) * scale;

    if (s.hole.has && s.hole.weight > 0.f && (s.hole.untilMs <= 0.f || tMs <= s.hole.untilMs)) {
        const float d = (LenSq(s.hole.axis) > 0.f ? std::fabs(Dot(Sub(p, s.hole.pos), s.hole.axis))
                                                  : Len(Sub(p, s.hole.pos))) - s.hole.radius;
        if (d > 0.f) n.c.goal += kHolePer100 * s.hole.weight * std::min(d, 4.f) / 4.f * scale;
    }
    if (s.hole.has && s.hole.weight > 0.f && LenSq(s.hole.push) > 0.f) {
        const float back = Dot(Sub(p, ctx.in->player), s.hole.push);
        if (back > 0.f) n.c.goal += kHoleBackPer100 * s.hole.weight * std::min(back, 4.f) * scale;
    }
    if (s.air.has && s.air.weight > 0.f) {
        const float d = Len(Sub(p, s.air.pos)) - s.air.radius;
        // A tile lost at the rim costs as much time as one near the vent.
        // Keep a return route open before the oxygen alarm, and keep moving
        // when a detour or an early dodge takes us outside that band.
        if (s.reefAir != ReefAir::Off && d > 0.f) {
            const bool refill = s.reefAir == ReefAir::Refill;
            n.c.goal += kReefReturnPer100 * std::min(d, refill ? 14.f : 5.f) * scale;
            // Being just outside never refills the bar. Price this time
            // throughout the path, even if its last step lands on the vent.
            if (refill) n.c.goal += kReefRefillPer100 * std::min(d, 1.f) * scale;
        }
        if (d > 0.f) n.c.goal += kAirPer100 * s.air.weight * (std::min(d, 6.f) / 6.f + 0.05f * std::clamp(d - 6.f, 0.f, 30.f)) * scale;
        // Off the vent with the bar empty: the HP it takes, as it is taken. A
        // plan that waits and then walks ends in the same place as one that
        // walks now; without this the wait was free and was planned again
        // every update.
        if (d > 0.f && ctx.airDeadline && tMs > ctx.airLeftMs) n.c.goal += ctx.airRunPerMs * ms;
    }
    // With a target to fire at, the group is a lean, not a destination: its
    // pull outweighed the range band and held the player off the target.
    const float groupFade = ctx.rangeActive ? kGroupWithTargetFrac : 1.f;
    if (ctx.anchorActive) {
        const Vec2 at = ctx.anchorOld ? Add(s.anchor.pos, Mul(s.anchor.vel, std::min(tMs, kAnchorLeadCapMs))) : s.anchor.pos;
        const float dist = Len(Sub(p, at));
        const float outside = std::clamp(dist - ctx.escortRadius, 0.f, 16.f);
        const float inside = 0.f;   // R10d: no pull toward the centre inside the light (see escortRadius)
        const float fade = ctx.rangeActive ? ctx.centrePull * kAnchorWithTargetFrac : 1.f;
        (void)outside; (void)inside; (void)fade;
        n.c.goal += kAnchorPer100 * s.anchor.weight * std::clamp(dist - (ctx.anchorOld ? kLanternDiscTiles : ctx.escortRadius), 0.f, 16.f) / 3.f * scale;
        // The tier: one level per 100 ms of the plan outside the radius.
        // rel-64: a second one while the lantern's Healing does not reach (2.0). With one place of half a tile to be at, every plan that
        // could not get there within its 2 s cost the same, and one that waits first was as good as one that walks now.
        if (ctx.followTier && dist > ctx.tierRadius) n.c.follow += Follow::kUnit * (ms / 100.f) * (dist > ctx.healRadius ? 2.f : 1.f);
    } else if (ctx.crowdActive) {
        const float d = Len(Sub(p, s.crowd.pos)) - s.crowd.radius;
        if (d > 0.f) n.c.goal += kCrowdPer100 * s.crowd.weight * std::min(d, 16.f) / 3.f * scale * ctx.denseFade * groupFade;
    }
    if (ctx.lightAvoid) {
        // Where the lantern will be at this point of the plan, not where it
        // is: it walks at up to ~3 tiles/s and a still player is lit by a
        // lantern walking onto them. Not faded in dense fire (a hit still
        // outweighs it) and not discounted: being lit late is still being lit.
        const Vec2 at = Add(s.anchor.pos, Mul(s.anchor.vel, tMs));
        const float depth = kLightAvoidTiles - Len(Sub(p, at));
        if (depth > 0.f)
            n.c.goal += kLightAvoidPer100 * s.anchor.weight * (kLightAvoidEdge + std::min(depth, kLightAvoidCap)) * scale;
    }
}

// The walk at step k of a plan: none while a hit holds the player (rel-43); shorter over the gap of a late update (rel-42,
// Ctx::lateSteps).
inline Vec2 Walkable(const Node& n, const Ctx& ctx, Vec2 d)
{
    if (n.step * kStepMs < n.heldUntilMs) return {};
    return n.step < ctx.lateSteps ? Mul(d, ctx.lateShare) : d;
}

// Simulate one segment (heading `dir`, length = speed fraction, zero = stand).
// `stepDirs` (optional): a heading per step, for a path that turns inside the
// segment (Core::FindReach); `dir` then only stands for it in the costs.
void SimSegment(Node& n, const Ctx& ctx, Work& w, Vec2 dir, int steps, bool coarse = false, const Vec2* stepDirs = nullptr)
{
    ++w.evaluated;
    const float mag = std::sqrt(LenSq(dir));
    const bool moving = mag > 0.05f && ctx.baseStep > 0.f;
    const float moveReach = ((moving || stepDirs) ? ctx.maxStep * (stepDirs ? 1.5f : mag) * kBucketSteps : 0.f) +
                            ctx.g->maxPush * kStepMs * kBucketSteps;
    GatherCandidates(ctx, w, n.pos, moveReach, n.step, n.step + std::min(steps, kBucketSteps));

    const float segMs = static_cast<float>(steps) * kStepMs;
    // The first 300 ms run at the grid's 25 ms; later segments at 50 ms. CCD
    // stays exact for linear relative motion inside a step, and those segments
    // are re-planned many times before they are ever executed.
    const int stride = (!stepDirs && (n.depth >= 2 || coarse) && (steps % 2) == 0 && (n.step % 2) == 0) ? 2 : 1;
    const bool avoid = ctx.avoidHazard && !n.startedOnHazard && !n.ignoreHazard;
    for (int s = 0; s < steps; s += stride) {
        // Re-gather every bucket from where the player is now: a candidate list
        // for the whole segment would hold every shot the segment's box could
        // ever touch.
        if (s > 0 && (s % kBucketSteps) == 0)
            GatherCandidates(ctx, w, n.pos, moveReach, n.step, std::min(n.step + kBucketSteps, n.step + steps - s));
        const Vec2 p0 = n.pos;
        const Vec2 d = Walkable(n, ctx, stepDirs ? stepDirs[s] : dir);
        const bool mv = (stepDirs || n.heldUntilMs > 0.f) ? (LenSq(d) > 0.0025f && ctx.baseStep > 0.f) : moving;
        const Vec2 p1 = mv ? RouteStep(ctx,p0,d,stride,avoid,n.ignoreHazard) : Drift(ctx, p0, p0, stride);
        EvalStep(n, ctx, w, p0, p1, n.step, stride, 1.f, 1.f);
        // Price a lost turn in the first 200 ms, before beam pruning.
        // A blocked heading which goes nowhere must pay for the position
        // actually reached. Keep threat contacts and floor time separate.
        if (!n.ignoreHazard && n.step<8) {
            if (ctx.reserve>0.f) {
                const float lack = std::max(0.f,1.f-BoundaryRoom(*ctx.g,p1)/ctx.reserve);
                n.c.space += kHazardPerStep*stride*lack*lack;
            } else if (LenSq(ctx.escape.dir)>0.f && OnHazard(*ctx.g,p1)) {
                const float gain = Dot(Sub(p1,p0),ctx.escape.dir);
                const float budget = std::max(1e-5f,ctx.baseStep*stride);
                n.c.space += kHazardPerStep*stride*(1.f-std::clamp(gain/budget,0.f,1.f));
            }
        }
        n.pos = p1;
        n.step += stride;
        if ((n.step & 3) == 0) EvalPlace(n, ctx, n.pos, n.step * kStepMs, 4.f * kStepMs);
    }

    // Where the plan leaves the player, against the target's band: progress
    // toward a far target counts by where it ends, not by the time spent on
    // the way, so a weave that ends 7 tiles closer beats standing, and a
    // step toward a wall of shots and back earns nothing.
    if (ctx.rangeActive && n.depth == kSegments - 1 && ctx.s->target.bandHi > 0.f) {
        const float off = Len(Sub(n.pos, ctx.s->target.pos)) - ctx.s->target.bandHi;
        if (off > 0.f) n.c.range += kRangeEndPerTile * std::min(off, kRangeFarCap) * ctx.rangeWeight;
    }
    if (ctx.reachTier && n.depth == kSegments - 1) {
        const float off = Len(Sub(n.pos, ctx.s->target.pos)) - (ctx.s->target.maxRange - 0.25f);
        if (off > 0.f) { const float q = std::ceil(off * 4.f) * 0.25f; n.c.range += kReachEndMax * q / (q + kReachEndHalf) * ctx.reachWeight; }
    }
    // rel-33, the follow tier: how far outside the radius the plan ends (quarter tiles, then whole tiles).
    if (ctx.followTier && n.depth == kSegments - 1)
        n.c.follow += Follow::kUnit * static_cast<float>(Follow::EndLevels(Len(Sub(n.pos, ctx.s->anchor.pos)) - ctx.tierRadius));

    // Air: what it costs to be here when the plan ends (replaces what the
    // previous segment's end was charged, so the beam ranks by it at every depth).
    if (ctx.airDeadline) {
        const float phi = AirDeadline(ctx, n.pos);
        n.c.goal += phi - n.airPhi;
        n.airPhi = phi;
    }

    // WASD intent: deviation from the held direction (and from its full
    // speed), front-loaded.
    const CoreInput& in = *ctx.in;
    const Vec2 unit = moving ? Mul(dir, 1.f / mag) : Vec2{};
    if (in.hasIntent) {
        static constexpr float kSegW[kSegments] = { 1.0f, 0.8f, 0.5f, 0.3f };
        const float dev = moving ? 0.5f * (1.f - Dot(unit, in.intent)) + 0.25f * (1.f - std::min(mag, 1.f)) : 0.65f;
        const float wgt = in.settings.respectIntent ? kIntentPer100 : kIntentPer100 * 0.3f;
        n.c.intent += wgt * dev * kSegW[n.depth] * (segMs / 100.f);
    }

    // Smoothness: changing the executed heading, and zig-zag between segments.
    if (n.depth == 0) {
        if (in.hasPrevDir) {
            const Vec2 pd = Normalize(in.prevDir);
            const float d = moving ? 0.5f * (1.f - Dot(unit, pd)) : 0.3f;
            if (!ctx.s->smoothFirstOff) n.c.smooth += kSmoothFirst * d;
        } else if (moving && !ctx.s->smoothFirstOff) {
            n.c.smooth += kSmoothFirst * 0.15f;
        }
    } else {
        const Vec2 prev = n.dir[n.depth - 1];
        const bool prevMoving = IsMoving(prev);
        if (ctx.s->smoothBetweenOff) {}
        else if (moving && prevMoving) n.c.smooth += BetweenWeight(*ctx.s) * 0.5f * (1.f - Dot(unit, Normalize(prev)));
        else if (moving != prevMoving) n.c.smooth += BetweenWeight(*ctx.s) * 0.25f;
    }
    if (moving && ctx.s->holdR11a) n.c.smooth += kMovePer100 * mag * (segMs / 100.f);   // MOVEBIAS: merged into StandTies otherwise

    n.dir[n.depth] = moving ? dir : Vec2{};
    ++n.depth;
}

inline float ThreatCost(const CostBreakdown& c)
{
    return c.hits + c.nearMiss + c.lane + c.enemy + c.ground;
}

Node TailFrom(const Node& n, const Ctx& ctx, Work& w, Vec2 dir, int steps, float ceiling = 1e30f)
{
    Node c = n;
    const bool moving = IsMoving(dir) && ctx.baseStep > 0.f;
    const float moveReach = (moving ? ctx.maxStep * kBucketSteps : 0.f) + ctx.g->maxPush * kStepMs * kBucketSteps;
    const bool avoid = ctx.avoidHazard && !c.startedOnHazard && !c.ignoreHazard;
    GatherCandidates(ctx, w, c.pos, moveReach, c.step, c.step + std::min(steps, kBucketSteps));
    const int stride = (steps % 2 == 0 && c.step % 2 == 0) ? 2 : 1;
    for (int s = 0; s < steps; s += stride) {
        if (s > 0 && (s % kBucketSteps) == 0)
            GatherCandidates(ctx, w, c.pos, moveReach, c.step, std::min(c.step + kBucketSteps, c.step + steps - s));
        const bool held = c.step * kStepMs < c.heldUntilMs;   // rel-43
        const Vec2 p1 = moving && !held ? RouteStep(ctx,c.pos,dir,stride,avoid,c.ignoreHazard) : Drift(ctx, c.pos, c.pos, stride);   // standing on a conveyor still moves
        EvalStep(c, ctx, w, c.pos, p1, c.step, stride, kTerminalHitWeight, kTerminalSoftWeight);
        c.pos = p1;
        c.step += stride;
        // All damage and pressure terms in a tail are nonnegative. A
        // pruned challenger is discarded, never used as a complete plan.
        if ((s & 3) == 0 && ThreatCost(c.c) >= ceiling) break;
    }
    return c;
}

// A tail along a path that turns every step (Core::FindReach's continuation).
Node TailPath(const Node& n, const Ctx& ctx, Work& w, const Vec2* dirs, int steps)
{
    Node c = n;
    const float moveReach = ctx.maxStep * 1.5f * kBucketSteps + ctx.g->maxPush * kStepMs * kBucketSteps;
    const bool avoid = ctx.avoidHazard && !c.startedOnHazard && !c.ignoreHazard;
    GatherCandidates(ctx, w, c.pos, moveReach, c.step, c.step + std::min(steps, kBucketSteps));
    for (int s = 0; s < steps; ++s) {
        if (s > 0 && (s % kBucketSteps) == 0)
            GatherCandidates(ctx, w, c.pos, moveReach, c.step, std::min(c.step + kBucketSteps, c.step + steps - s));
        const bool mv = LenSq(dirs[s]) > 0.0025f && ctx.baseStep > 0.f && c.step * kStepMs >= c.heldUntilMs;
        const Vec2 p1 = mv ? RouteStep(ctx,c.pos,dirs[s],1,avoid,c.ignoreHazard) : Drift(ctx, c.pos, c.pos, 1);
        EvalStep(c, ctx, w, c.pos, p1, c.step, 1, kTerminalHitWeight, kTerminalSoftWeight);
        c.pos = p1;
        ++c.step;
    }
    return c;
}

// `pathDirs` (optional): a path known to lead on, tried as the first way out.
void SimTerminal(Node& n, const Ctx& ctx, Work& w, const Vec2* pathDirs = nullptr, int pathSteps = 0)
{
    const int steps = std::min(TerminalSteps(), ctx.totalSteps - n.step);
    if (steps <= 0) return;
    const float before = ThreatCost(n.c);
    Node best;
    if (pathDirs && pathSteps > 0) {
        // Along the path as far as it goes, then standing.
        const int ps = std::min(pathSteps, steps);
        best = TailPath(n, ctx, w, pathDirs, ps);
        if (ps < steps) best = TailFrom(best, ctx, w, {}, steps - ps);
    } else {
        best = TailFrom(n, ctx, w, {}, steps);
    }
    float bestCost = ThreatCost(best.c) - before;
    if (pathDirs && pathSteps > 0) {
        const Node c = TailFrom(n, ctx, w, {}, steps, ThreatCost(best.c));
        const float cost = ThreatCost(c.c) - before;
        if (cost < bestCost) { bestCost = cost; best = c; }
    }
    for (int i = 0; i < kTailDirs && bestCost > kTailCleanCost; ++i) {
        if (Expired(*ctx.in)) break;
        const Node c = TailFrom(n, ctx, w, HeadingDir(i * (kDirCount / kTailDirs)), steps, ThreatCost(best.c));
        const float cost = ThreatCost(c.c) - before;
        if (cost < bestCost) { bestCost = cost; best = c; }
    }
    // The way out's hits count as the plan's (Unavoidable, the hand-back to
    // WASD); its costs go to the tail; the plan still ends where it ends.
    const CostBreakdown keep = n.c;
    const Vec2 end = n.pos;
    const int endStep = n.step;
    const bool lifted = n.followLifted;
    n = best;
    n.c = keep;
    n.c.terminal += bestCost;
    if (n.followLifted && !lifted) n.c.follow += Follow::kLift;   // rel-33: hit only on the way out: still a plan that is hit
    n.pos = end;
    n.step = endStep;
}

inline float Total(const CostBreakdown& c)
{
    return c.hits + c.nearMiss + c.lane + c.enemy + c.ground + c.range + c.los + c.walls + c.space +
           c.goal + c.intent + c.smooth + c.terminal + c.follow;
}
// rel-33: the total without the follow tier's levels (for rules that compare totals by a fraction, not a difference).
inline float Rest(const CostBreakdown& c) { return c.total - c.follow; }

// Standing still is not safe: the vent underfoot switches on within the plan, or
// a conveyor carries the player onto damaging ground.
bool GroundAhead(const Ctx& ctx)
{
    const Grid& g = *ctx.g;
    if (!ctx.avoidHazard || (!g.hasTimedHazard && !g.hasPush)) return false;
    Vec2 p = ctx.in->player;
    for (int k = 1; k <= ctx.totalSteps; ++k) {
        p = Drift(ctx, p, p, 1);
        if (HazardAt(g, p, static_cast<float>(k) * kStepMs)) return true;
    }
    return false;
}

Node MakeRoot(const Ctx& ctx)
{
    Node r{};
    r.pos = ctx.in->player;
    r.startedOnHazard = OnHazard(*ctx.g, r.pos);
    if (ctx.g->groundRule) r.ground.Seed(*ctx.g);
    return r;
}

// Evaluate a full fixed plan (the intent plan, the warm start, spot seeds).
Node RunFixed(const Ctx& ctx, Work& w, const Vec2 dirs[kSegments], bool ignoreHazard = false)
{
    Node n = MakeRoot(ctx);
    n.ignoreHazard = ignoreHazard;
    for (int sgi = 0; sgi < kSegments; ++sgi) SimSegment(n, ctx, w, dirs[sgi], ctx.segSteps[sgi]);
    SimTerminal(n, ctx, w);
    n.c.total = Total(n.c);
    return n;
}

Node RunReach(const Ctx& ctx, Work& w, const struct ReachPlan& rp);

void ToPlan(const Node& n, const Ctx& ctx, Plan& out, const Vec2* steps = nullptr)
{
    out = Plan{};
    out.valid = true;
    for (int i = 0; i < kSegments; ++i) out.dir[i] = n.dir[i];
    out.cost = n.c;
    out.cost.total = Total(n.c);
    out.hitCount = n.hitCount;
    out.firstHitMs = n.firstHitMs;
    out.minMargin = n.minMargin;
    // Path for the overlay: replay the headings through the same mover.
    Vec2 p = ctx.in->player;
    const bool avoid = ctx.avoidHazard && !OnHazard(*ctx.g, p) && !n.ignoreHazard;
    out.path[out.pathCount++] = p;
    for (int sgi = 0; sgi < kSegments; ++sgi) {
        for (int s = 0; s < ctx.segSteps[sgi] && out.pathCount < kMaxPathPoints; ++s) {
            // A curved reach/flood route cannot be reconstructed by applying
            // its average heading to every step. Use the path actually judged.
            const Vec2 d = steps ? steps[out.pathCount - 1] : n.dir[sgi];
            p = IsMoving(d) ? RouteStep(ctx,p,d,1,avoid,n.ignoreHazard) : Drift(ctx, p, p, 1);
            out.path[out.pathCount++] = p;
        }
    }
}

bool SameDir(Vec2 a, Vec2 b)
{
    const bool am = IsMoving(a), bm = IsMoving(b);
    if (am != bm) return false;
    return !am || LenSq(Sub(a, b)) < 0.006f;   // ~4.5 degrees at full speed; half vs full differ
}

// ── Worker pool ──────────────────────────────────────────────────────────────
// Each search level is a batch of independent segment simulations over shared
// read-only data, so it splits across threads with no locking in the hot path.
// The caller works too. No busy spinning while an unrelated game thread
// is trying to run, and no barrier waiting for idle worker acknowledgements.
// How many cores a solve may use (the calling game thread counts as one). The
// planner scales with cores but competes with the game: a field as dense as an
// O1 death can lag the game, so the player picks the count; 0 = auto.
std::atomic<int> g_cores{ 0 };

int HardwareCores()
{
    static const int count = std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
    return count;
}

class WorkerPool {
public:
    static constexpr int kMaxThreads = 63;   // workers; with the caller, 64 cores

    template <class F>
    void Run(int count, F& fn)
    {
        if (count <= 0) return;
        if (count == 1 || g_cores.load(std::memory_order_relaxed) == 1) {
            if (threadCount_ && g_cores.load(std::memory_order_relaxed) == 1) Stop();
            for (int i = 0; i < count; ++i) fn(i, 0);
            return;
        }
        Start();
        if (!threadCount_) {
            for (int i = 0; i < count; ++i) fn(i, 0);
            return;
        }

        // Only claimed jobs hold a reference to the batch. A sleeping worker
        // can miss entire generations without keeping the caller waiting.
        {
            std::lock_guard<std::mutex> lock(m_);
            fn_ = &fn;
            call_ = [](void* f, int i, int w) { (*static_cast<F*>(f))(i, w); };
            count_ = count;
            remaining_.store(count, std::memory_order_relaxed);
            available_.store(count, std::memory_order_release);
        }
        // Two full-horizon checks can cost more than a whole expansion
        // level. Let a worker take the second one, and leave other workers
        // asleep when the batch has fewer jobs than threads.
        if (count > threadCount_) cvWork_.notify_all();
        else for (int i = 1; i < count; ++i) cvWork_.notify_one();
        Drain(0);
        if (remaining_.load(std::memory_order_acquire) != 0) {
            const auto start = Clock::now();
            std::unique_lock<std::mutex> lock(m_);
            cvDone_.wait(lock, [&] { return remaining_.load(std::memory_order_acquire) == 0; });
            waitUs_ += Micros(start);
        }
    }

    void Stop()
    {
        {
            std::lock_guard<std::mutex> lock(m_);
            available_.store(-1, std::memory_order_release);
        }
        cvWork_.notify_all();
        for (int t = 0; t < threadCount_; ++t) if (threads_[t].joinable()) threads_[t].join();
        threadCount_ = 0;
        available_.store(0, std::memory_order_release);
    }

    int Threads() const { return threadCount_; }
    int WaitUs() const { return waitUs_; }
    int TakeWaitUs() { const int n = waitUs_; waitUs_ = 0; return n; }

    // On process teardown Windows may already have stopped the threads.
    ~WorkerPool()
    {
        for (int t = 0; t < threadCount_; ++t) if (threads_[t].joinable()) threads_[t].detach();
    }

private:
    void Start()
    {
        const int n = std::min(ResolveCores(g_cores.load(std::memory_order_relaxed)) - 1, kMaxThreads);
        if (n == threadCount_) return;
        if (threadCount_) Stop();
        for (int t = 0; t < n; ++t) {
            try {
                threads_[t] = std::thread([this, t] { Loop(t + 1); });
                ++threadCount_;
            } catch (const std::system_error&) {
                // Keep working on the available threads under resource pressure.
                break;
            }
        }
    }

    void Drain(int worker)
    {
        int left = available_.load(std::memory_order_relaxed);
        while (left > 0) {
            // Read the closure only after a successful acquire. Even a late
            // worker claiming the same number in a later round sees new data.
            if (!available_.compare_exchange_weak(left, left - 1, std::memory_order_acquire,
                                                   std::memory_order_relaxed)) continue;
            call_(fn_, count_ - left, worker);
            if (remaining_.fetch_sub(1, std::memory_order_acq_rel) == 1) {
                if (worker) {
                    std::lock_guard<std::mutex> lock(m_);
                    cvDone_.notify_one();
                }
                return;
            }
            left = available_.load(std::memory_order_relaxed);
        }
    }

    void Loop(int worker)
    {
        for (;;) {
            {
                std::unique_lock<std::mutex> lock(m_);
                cvWork_.wait(lock, [&] { return available_.load(std::memory_order_acquire) != 0; });
                if (available_.load(std::memory_order_acquire) < 0) return;
            }
            Drain(worker);
        }
    }

    std::thread threads_[kMaxThreads];
    std::atomic<int> threadCount_{0};
    int count_ = 0, waitUs_ = 0;
    std::mutex m_;
    std::condition_variable cvWork_, cvDone_;
    std::atomic<int> available_{0}, remaining_{0};
    void (*call_)(void*, int, int) = nullptr;
    void* fn_ = nullptr;
};

WorkerPool g_pool;
std::mutex g_solveMutex;   // Solve vs ShutdownWorkers
Work g_work[WorkerPool::kMaxThreads + 1];

// ── Safe-spot seeds ──────────────────────────────────────────────────────────
// The compass search moves in whole headings; a gap in a closing wall of bullets
// or the eye between two spiral arms can be a fraction of a tile wide. This pass
// checks a fine lattice of spots around the player ("walk straight there, then
// stand") against the exact hit boxes and seeds the best hit-free ones as full
// plans, so the beam never has to stumble on the gap by luck.
constexpr int kSpotAngles = 24;
constexpr int kSpotSeeds  = 6;
constexpr float kSpotRadii[] = { 0.25f, 0.5f, 0.8f, 1.2f, 1.7f, 2.4f, 3.2f };

struct Spot { Vec2 dir{}; float dist = 0.f; float score = 1e30f; };

constexpr int   kReachSide    = 128;     // cells across
// Past the known shot positions (the plan and its tail) the shots go on in a
// straight line: LH Marble Colossus's spiral arms live 6.2 s at 3 tiles/s,
// and in 2.4 s every way between them could already be closing.
constexpr int   kReachSteps   = 160;     // 4 s
constexpr int   kReachWords   = kReachSide / 64;
constexpr float kReachCellOfStep = 0.7f;
constexpr float kReachMarginTiles = 0.15f;   // rel-66: the padded pass only
constexpr float kReachOutOfBandTiles = 1.f;
struct ReachRow { uint64_t w[kReachWords]; };
struct ReachMap { ReachRow r[kReachSide]; };
ReachMap g_reach[kReachSteps + 1];   // Solve runs one at a time
ReachMap g_reachBlock;

inline void ReachSet(ReachMap& m, int x, int y) { m.r[y].w[x >> 6] |= 1ull << (x & 63); }
inline bool ReachGet(const ReachMap& m, int x, int y) { return (m.r[y].w[x >> 6] >> (x & 63)) & 1ull; }

// Set [lo, end) without shifting by a full word at a 64-cell boundary.
inline void ReachSpan(ReachRow& row, int lo, int end)
{
    if (lo >= end) return;
    const int first = lo >> 6, last = (end - 1) >> 6;
    const uint64_t left = ~0ull << (lo & 63);
    const uint64_t right = ~0ull >> (63 - ((end - 1) & 63));
    if (first == last) {
        row.w[first] |= left & right;
        return;
    }
    row.w[first] |= left;
    for (int i = first + 1; i < last; ++i) row.w[i] = ~0ull;
    row.w[last] |= right;
}

// Cells whose centres lie in the box [x0,x1]x[y0,y1] (tiles from the map origin).
void ReachBox(ReachMap& m, float cell, float x0, float y0, float x1, float y1)
{
    const int i0 = std::max(0, static_cast<int>(std::ceil(x0 / cell - 0.5f)));
    const int i1 = std::min(kReachSide - 1, static_cast<int>(std::floor(x1 / cell - 0.5f)));
    const int j0 = std::max(0, static_cast<int>(std::ceil(y0 / cell - 0.5f)));
    const int j1 = std::min(kReachSide - 1, static_cast<int>(std::floor(y1 / cell - 0.5f)));
    for (int j = j0; j <= j1; ++j) ReachSpan(m.r[j], i0, i1 + 1);
}

void ReachDisc(ReachMap& m, float cell, Vec2 c, float r)
{
    const int i0 = std::max(0, static_cast<int>(std::ceil((c.x - r) / cell - 0.5f)));
    const int i1 = std::min(kReachSide - 1, static_cast<int>(std::floor((c.x + r) / cell - 0.5f)));
    const int j0 = std::max(0, static_cast<int>(std::ceil((c.y - r) / cell - 0.5f)));
    const int j1 = std::min(kReachSide - 1, static_cast<int>(std::floor((c.y + r) / cell - 0.5f)));
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i) {
            const float dx = (static_cast<float>(i) + 0.5f) * cell - c.x, dy = (static_cast<float>(j) + 0.5f) * cell - c.y;
            if (dx * dx + dy * dy <= r * r) ReachSet(m, i, j);
        }
}

// Full-step cells allow axial moves only. Never propagate a diagonal
// at that spacing, including across the 64-bit word boundary.
void ReachGrow(const ReachMap& a, ReachMap& b, bool axial = false)
{
    for (int y = 0; y < kReachSide; ++y) {
        // Union vertically first, then shift once per word.
        ReachRow row = a.r[y];
        for (int k = 0; k < kReachWords; ++k) {
            if (y > 0) row.w[k] |= a.r[y - 1].w[k];
            if (y + 1 < kReachSide) row.w[k] |= a.r[y + 1].w[k];
        }
        const ReachRow& shift = axial ? a.r[y] : row;
        for (int k = 0; k < kReachWords; ++k) {
            const uint64_t v = shift.w[k];
            const uint64_t left = k > 0 ? shift.w[k - 1] >> 63 : 0;
            const uint64_t right = k + 1 < kReachWords ? shift.w[k + 1] << 63 : 0;
            b.r[y].w[k] = row.w[k] | (v << 1) | left | (v >> 1) | right;
        }
    }
}

struct ReachPlan {
    bool has = false;
    bool axial = false; // shared masks use full-step cells and four neighbours
    int  steps = 0;
    Vec2 step[kReachSteps]{};   // per-step heading (|v| <= ~1, 0 = stand)
    Vec2 seg[kSegments]{};      // each segment's mean heading
};

// Score and dispatch the same command, including routes that turn
// during the next update.
Vec2 Command(const Node& plan, const ReachPlan* steps, const CoreInput& in)
{
    if (!steps) return plan.dir[0];
    const float dt = in.updateMs > 0.f ? in.updateMs : 50.f;
    const int n = std::clamp(static_cast<int>(std::lround(dt/kStepMs)), 1, std::min(8, steps->steps));
    Vec2 sum{};
    for (int k = 0; k < n; ++k) sum = Add(sum, steps->step[k]);
    return Mul(sum, 1.f/static_cast<float>(n));
}

// Fast proof for an entirely open region. The extra tile on each side
// includes the legacy player box and every full-occupancy neighbour.
// Unknown flags, map boundaries or any special tile take the exact path.
bool PlainFloor(const Grid& g, Vec2 origin, float span)
{
    if (!g.valid) return true;
    const int x0 = static_cast<int>(std::floor(origin.x)) - 1;
    const int y0 = static_cast<int>(std::floor(origin.y)) - 1;
    const int x1 = static_cast<int>(std::floor(origin.x+span)) + 1;
    const int y1 = static_cast<int>(std::floor(origin.y+span)) + 1;
    if (g.Index(x0,y0) < 0 || g.Index(x1,y1) < 0) return false;
    for (int y=y0; y<=y1; ++y) {
        const auto* row = g.flags + g.Index(x0,y);
        for (int x=0; x<=x1-x0; ++x) if (row[x] != kTileKnown) return false;
    }
    return true;
}

// Both time grids used to mark every damaging cell as a wall, even
// when the first clear cell lay several steps from the current player.
// Permit only the local return corridor. RouteStep checks every proposal
// again, forbids outward progress and seals the edge once clear.
bool BlockedForRoute(const Ctx& ctx, Vec2 q)
{
    const Grid& g = *ctx.g;
    if (!g.valid) return false;
    const uint8_t flags = g(int(std::floor(q.x)),int(std::floor(q.y)));
    if (Wallish(flags) || !Standable(g,q,false)) return true;
    if (!(flags & kTileDamaging)) return false;
    if (LenSq(ctx.escape.dir)==0.f) return true;
    const Vec2 rel = Sub(q,ctx.in->player);
    const Vec2 normal = ctx.escape.dir;
    const float along = Dot(rel,normal);
    return along < -1e-4f || along > ctx.escape.distance+1e-4f ||
           std::fabs(rel.x*normal.y-rel.y*normal.x) > 0.5f;
}

bool FindReach(const Ctx& ctx, ReachPlan& out, bool includeBodies = false, bool axial = false, bool padded = false)
{
    out.has = false;
    out.axial = axial;
    const CoreInput& in = *ctx.in;
    const Snapshot& s = *ctx.s;
    const bool wantIntent = in.hasIntent && LenSq(in.intent) > 0.01f && s.reefAir != ReefAir::Refill;
    if (ctx.baseStep <= 0.f || (!includeBodies && s.projectileCount == 0)) return false;
    const int known = std::min(ctx.totalSteps, kMaxSteps);   // steps with shot positions
    if (known < ctx.horizonSteps || known < 2) return false;
    const int S = kReachSteps;
    // A minimum-sized cell can require a diagonal faster than the
    // available walk speed. Match the search grid to the legal step.
    const float cell = axial ? ctx.baseStep : std::min(ctx.baseStep*kReachCellOfStep,0.3f);
    if (!(cell >= 0.01f)) return false;
    // Each cell represents one player position, tested against the actual geometry; RunReach sweeps the resulting path in time.
    // padded: the player is anywhere in its cell, and 0.15 more, as in release 13b (rel-66).
    const float pad = padded ? 0.5f * cell + kReachMarginTiles : 0.f, shotPad = padded ? pad : HitSlack();
    const float span = kReachSide * cell;
    const Vec2 o{ in.player.x - 0.5f * span, in.player.y - 0.5f * span };
    const auto centre = [&](int i, int j) { return Vec2{ o.x + (static_cast<float>(i) + 0.5f) * cell, o.y + (static_cast<float>(j) + 0.5f) * cell }; };
    const int pi = kReachSide / 2, pj = kReachSide / 2;
    const Vec2 off = Sub(in.player, centre(pi, pj));   // the player's offset inside its cell

    std::memset(&g_reachBlock, 0, sizeof(g_reachBlock));
    if (!PlainFloor(*ctx.g, Add(o,off), span)) {
        for (int j = 0; j < kReachSide; ++j)
            for (int i = 0; i < kReachSide; ++i) {
                const Vec2 c = Add(centre(i, j), off);
                // Where the mover itself would refuse to stand (the player's box
                // against walls): a path hugging a wall closer than that drifted
                // off its cells and into the shots.
                if (BlockedForRoute(ctx,c))
                    ReachSet(g_reachBlock, i, j);
            }
    }
    std::memset(&g_reach[0], 0, sizeof(ReachMap));
    ReachSet(g_reach[0], pi, pj);
    const Vec2 org = Add(o, off);   // cell centres + off = where the player would be

    static Beam::Cache<kReachSide> laser;
    laser.Reset(s.projectileCount);
    constexpr int kSlices = 32;
    alignas(64) static ReachMap slices[kSlices];
    const bool parallel = s.projectileCount >= 96 && g_pool.Threads() &&
        std::none_of(s.projectiles, s.projectiles + s.projectileCount,
                     [](const Projectile& p) { return p.beam; });
    int first = 1;
    auto draw = [&](int job, int) {
        const int k = first + job;
        if (Expired(in)) return;
        ReachMap& hit = slices[job];
        hit = g_reachBlock;
        for (int i = 0; i < s.projectileCount; ++i) {
            const Projectile& p = s.projectiles[i];
            if (p.harmless || k < p.firstStep || (k > p.lastStep && p.lastStep < known)) continue;
            Vec2 a, b;
            if (k <= known) { a = s.shotPos[std::max(p.firstStep, k - 1)][i]; b = s.shotPos[k][i]; }
            else {
                const Vec2 v = Sub(s.shotPos[known][i], s.shotPos[std::max(p.firstStep, known - 1)][i]);
                a = Add(s.shotPos[known][i], Mul(v, static_cast<float>(k - 1 - known)));
                b = Add(a, v);
            }
            if (p.beam) {
                const auto& rows = laser.Get(i, Sub(b, org), p, p.truthHalf + shotPad, cell);
                for (int y = rows.first; y < rows.end; ++y) {
                    const auto span = rows.span[y];
                    ReachSpan(hit.r[y], span.lo, span.end);
                }
                continue;
            }
            // Swept from the previous sample: a fast shot crosses a cell between two.
            const float h = p.truthHalf + shotPad;
            const float x0 = std::min(a.x, b.x) - h - org.x, x1 = std::max(a.x, b.x) + h - org.x;
            const float y0 = std::min(a.y, b.y) - h - org.y, y1 = std::max(a.y, b.y) + h - org.y;
            if (x1 < 0.f || y1 < 0.f || x0 > span || y0 > span) continue;
            ReachBox(hit, cell, x0, y0, x1, y1);
        }
        const float tMs = static_cast<float>(k) * kStepMs;
        for (int z = 0; z < s.zoneCount; ++z) {
            const Zone& zn = s.zones[z];
            if (tMs >= zn.tStartMs && tMs <= zn.tEndMs) ReachDisc(hit, cell, Sub(ZoneAt(zn, tMs), org), zn.r + pad);
        }
        if (in.settings.avoidEnemies)
            for (int e = 0; e < s.enemyCount; ++e) {
                const Enemy& en = s.enemies[e];
                if (SkipSpacing(en)) continue;
                const float r = EstimatedRadius(en) ? en.contact : std::max(en.keepout, en.contact);
                if (r > 0.f) ReachDisc(hit, cell, Sub(Add(en.pos, Mul(en.vel, std::min(tMs, kEnemyLeadCapMs))), org), r + pad);
            }
    };
    int last = 0;
    bool blocked = false;
    while (first <= S && !blocked) {
        if (Expired(in)) return false;
        const int count = parallel && first > 1 ? std::min(S + 1 - first, kSlices) : 1;
        if (count == 1) draw(0, 0);
        else g_pool.Run(count, draw);
        if (Expired(in)) return false;   // never use a partially drawn mask
        for (int job = 0; job < count; ++job) {
            const int k = first + job;
            const ReachMap& hit = slices[job];
            ReachMap& cur = g_reach[k];
            ReachGrow(g_reach[k - 1], cur, axial);
            bool any = false;
            for (int y = 0; y < kReachSide; ++y)
                for (int w = 0; w < kReachWords; ++w) {
                    cur.r[y].w[w] &= ~hit.r[y].w[w];
                    any = any || cur.r[y].w[w] != 0;
                }
            if (!any) { blocked = true; break; }
            last = k;
        }
        first += count;
    }
    if (last < ctx.horizonSteps) return false;   // no hit-free way through the plan: the beam's judgement stands

    // The end cell: the target band (or the WASD direction), then the
    // shortest walk.
    float bestScore = 1e30f; int bi = -1, bj = -1;
    const float tEnd = static_cast<float>(last) * kStepMs;
    const Target& t = s.target;
    const Vec2 tp = TargetLead(t, tEnd);
    const Vec2 wish = wantIntent ? Normalize(in.intent) : Vec2{};
    const bool outsideEscort = ctx.anchorActive && Len(Sub(in.player, s.anchor.pos)) > ctx.escortRadius;
    for (int j = 0; j < kReachSide; ++j)
        for (int w = 0; w < kReachWords; ++w) {
            const uint64_t bits = g_reach[last].r[j].w[w];
            if (!bits) continue;
            for (int bit = 0; bit < 64; ++bit) {
                if (!((bits >> bit) & 1ull)) continue;
                const int i = w * 64 + bit;
                const Vec2 c = Add(centre(i, j), off);
                // The shortest reachable point can be the starting hot
                // cell. A reach proposal must end off the strip.
                if (LenSq(ctx.escape.dir)>0.f && OnHazard(*ctx.g,c)) continue;
                float score = 0.05f * Len(Sub(c, in.player));
                if (wantIntent) score -= Dot(Sub(c, in.player), wish);
                else if (s.reefAir == ReefAir::Refill || (ctx.airDeadline && ctx.softMul < 1.f)) {
                    score += std::max(0.f, Len(Sub(c, s.air.pos)) - s.air.radius);
                } else if (outsideEscort) {
                    score += std::max(0.f, Len(Sub(c, s.anchor.pos)) - ctx.escortRadius);
                } else if (ctx.lightInside) {
                    // Where the lantern will be when the plan ends (EvalPlace).
                    const Vec2 at = Add(s.anchor.pos, Mul(s.anchor.vel, tEnd));
                    score += std::max(0.f, kLightAvoidTiles - Len(Sub(c, at)));
                } else if (ctx.rangeActive) {
                    const float d = Len(Sub(c, tp));
                    const float lo = t.bandHi > 0.f ? t.bandLo : t.preferDist - t.tolerance;
                    const float hi = t.bandHi > 0.f ? t.bandHi : t.preferDist + t.tolerance;
                    score += d < lo ? lo - d : (d > hi ? d - hi : 0.f);
                }
                if (score < bestScore) { bestScore = score; bi = i; bj = j; }
            }
        }
    if (bi < 0) return false;

    // Back through time: stay put when that was possible, so the moves come
    // as early as they can.
    static int pathI[kReachSteps + 1], pathJ[kReachSteps + 1];
    pathI[last] = bi; pathJ[last] = bj;
    for (int k = last - 1; k >= 0; --k) {
        const int ci = pathI[k + 1], cj = pathJ[k + 1];
        int ni = -1, nj = -1;
        if (ReachGet(g_reach[k], ci, cj)) { ni = ci; nj = cj; }
        for (int dj = -1; dj <= 1 && ni < 0; ++dj)
            for (int di = -1; di <= 1 && ni < 0; ++di) {
                if (axial && di && dj) continue;
                const int ii = ci + di, jj = cj + dj;
                if (ii >= 0 && jj >= 0 && ii < kReachSide && jj < kReachSide && ReachGet(g_reach[k], ii, jj)) { ni = ii; nj = jj; }
            }
        if (ni < 0) return false;
        pathI[k] = ni; pathJ[k] = nj;
    }
    out.steps = last;   // the plan's steps, then the way on as far as the flood went
    for (int k = 0; k < out.steps; ++k)
        out.step[k] = Mul(Vec2{ static_cast<float>(pathI[k + 1] - pathI[k]), static_cast<float>(pathJ[k + 1] - pathJ[k]) }, cell / ctx.baseStep);
    int at = 0;
    for (int sg = 0; sg < kSegments; ++sg) {
        Vec2 sum{};
        for (int k = 0; k < ctx.segSteps[sg] && at + k < out.steps; ++k) sum = Add(sum, out.step[at + k]);
        out.seg[sg] = Mul(sum, 1.f / static_cast<float>(ctx.segSteps[sg]));
        at += ctx.segSteps[sg];
    }
    out.has = true;
    return true;
}

Node RunReach(const Ctx& ctx, Work& w, const ReachPlan& rp)
{
    Node n = MakeRoot(ctx);
    int at = 0;
    for (int sgi = 0; sgi < kSegments; ++sgi) {
        SimSegment(n, ctx, w, rp.seg[sgi], ctx.segSteps[sgi], false, rp.step + at);
        at += ctx.segSteps[sgi];
    }
    SimTerminal(n, ctx, w, rp.step + ctx.horizonSteps, std::max(0, rp.steps - ctx.horizonSteps));
    n.c.total = Total(n.c);
    return n;
}

constexpr int   kFloodSide       = 96;     // cells across
constexpr int   kFloodStride     = 2;      // grid steps per flood step (50 ms)
constexpr int   kFloodSteps      = 64;     // 3.2 s; past the known positions shots go straight on
constexpr float kFloodCellOfStep = 0.7f;   // of one flood step's walk: a diagonal cell is still one step
constexpr float kFloodUnit       = 8.f;    // cost per stored unit
constexpr uint16_t kFloodWall    = 0xFFFF;
constexpr float kFloodNearUnits  = 0.3f;   // per tile from the player: the shorter way among equals
constexpr float kFloodBandUnits  = 20.f;   // per tile out of the target's band (~160 cost, as the range term)
constexpr float kFloodWishUnits  = 20.f;   // per tile along WASD
constexpr int   kFloodPlans      = 4;
constexpr int   kFloodCells      = kFloodSide * kFloodSide;
uint16_t g_flood[kFloodSteps + 1][kFloodCells];
uint16_t g_floodTmp[kFloodCells];
uint8_t  g_floodWall[kFloodCells];

constexpr int   kFloodExWindow  = 8;       // steps (200 ms) per window of the extrapolation's velocity and turn
constexpr float kFloodExMaxTurn = 0.1f;    // radians per step (4 rad/s): faster is noise, or a wave's crest
Vec2  g_floodExV[kMaxProjectiles];         // per grid step
float g_floodExTurn[kMaxProjectiles];      // radians per grid step

// Travel over `n` steps of `v` turning by `turn` each step: sum of v rotated
// by m*turn, m = 1..n (a geometric series of rotations).
inline Vec2 FloodExTravel(Vec2 v, float turn, int n)
{
    if (std::fabs(turn) < 1e-4f) return Mul(v, static_cast<float>(n));
    // z (1 - z^n) / (1 - z), z = e^(i turn), times v as a complex number.
    const float zr = std::cos(turn), zi = std::sin(turn);
    const float nr = std::cos(turn * n), ni = std::sin(turn * n);
    const float ar = zr - (zr * nr - zi * ni), ai = zi - (zr * ni + zi * nr);   // z - z^(n+1)
    const float br = 1.f - zr, bi = -zi;                                        // 1 - z
    const float den = br * br + bi * bi;
    const float qr = (ar * br + ai * bi) / den, qi = (ai * br - ar * bi) / den;
    return { v.x * qr - v.y * qi, v.x * qi + v.y * qr };
}

inline uint16_t FloodUnits(float cost) { return static_cast<uint16_t>(std::clamp(cost / kFloodUnit, 1.f, 30000.f)); }

struct alignas(64) FloodLayer {
    uint16_t cost[kFloodCells];
    int lo, hi;

    void AddBox(float cell, float x0, float y0, float x1, float y1, uint16_t u)
    {
        const int i0 = std::max(lo, static_cast<int>(std::ceil(x0 / cell - 0.5f)));
        const int i1 = std::min(hi, static_cast<int>(std::floor(x1 / cell - 0.5f)));
        const int j0 = std::max(lo, static_cast<int>(std::ceil(y0 / cell - 0.5f)));
        const int j1 = std::min(hi, static_cast<int>(std::floor(y1 / cell - 0.5f)));
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                uint16_t& c = cost[j * kFloodSide + i];
                c = static_cast<uint16_t>(std::min<uint32_t>(30000u, static_cast<uint32_t>(c) + u));
            }
    }

    void AddDisc(float cell, Vec2 c, float r, uint16_t u, float softInner = -1.f)
    {
        const int i0 = std::max(lo, static_cast<int>(std::ceil((c.x - r) / cell - 0.5f)));
        const int i1 = std::min(hi, static_cast<int>(std::floor((c.x + r) / cell - 0.5f)));
        const int j0 = std::max(lo, static_cast<int>(std::ceil((c.y - r) / cell - 0.5f)));
        const int j1 = std::min(hi, static_cast<int>(std::floor((c.y + r) / cell - 0.5f)));
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                const float dx = (static_cast<float>(i) + 0.5f) * cell - c.x, dy = (static_cast<float>(j) + 0.5f) * cell - c.y;
                if (dx * dx + dy * dy > r * r) continue;
                uint16_t& v = cost[j * kFloodSide + i];
                // The flood stores integer costs. Round after applying
                // the gradient, allowing a zero-cost skim at the rim.
                const unsigned units = softInner < 0.f ? u : static_cast<unsigned>(
                    0.5f + u*ProximityWeight(std::sqrt(dx*dx+dy*dy),softInner,r));
                v = static_cast<uint16_t>(std::min<uint32_t>(30000u,static_cast<uint32_t>(v)+units));
            }
    }
};

FloodLayer g_floodLayers[16];

// The walk expands one cell in each direction. Compute horizontal
// minima, then vertical minima with saturating damage. 65535 is reserved
// for unreachable cells. Every other result is capped at 65534.
bool FloodAdvance(const uint16_t* prev, uint16_t* cur, const uint16_t* damage,
                  const uint8_t* walls, int lo, int hi)
{
    constexpr int N = kFloodSide;
    const int left = std::max(1, lo), right = std::min(N - 2, hi);
    std::fill_n(cur, kFloodCells, kFloodWall);
#if defined(COMPLEXAD_SSE2)
    const auto load = [](const uint16_t* p) { return _mm_loadu_si128(reinterpret_cast<const __m128i*>(p)); };
    const auto minimum = [](__m128i a, __m128i b) {
        return _mm_sub_epi16(a, _mm_subs_epu16(a,b));
    };
    const auto min3 = [&](const uint16_t* a, const uint16_t* b, const uint16_t* c) {
        return minimum(load(a), minimum(load(b),load(c)));
    };
    const __m128i zero = _mm_setzero_si128(), wallValue = _mm_set1_epi16(-1);
    __m128i unreachable = wallValue;
#endif
    for (int j = std::max(0, lo - 1); j <= std::min(N - 1, hi + 1); ++j) {
        const uint16_t* row = prev + j * N;
        uint16_t* tmp = g_floodTmp + j * N;
        int i = left;
#if defined(COMPLEXAD_SSE2)
        for (; i+7 <= right; i+=8) {
            const auto v = min3(row+i-1,row+i,row+i+1);
            _mm_storeu_si128(reinterpret_cast<__m128i*>(tmp+i), v);
        }
#endif
        for (; i <= right; ++i) tmp[i] = std::min(std::min(row[i-1],row[i]),row[i+1]);
        if (lo == 0) tmp[0] = std::min(row[0],row[1]);
        if (hi == N-1) tmp[N-1] = std::min(row[N-2],row[N-1]);
    }
    bool any = false;
    for (int j = lo; j <= hi; ++j) {
        const uint16_t* up = g_floodTmp + std::max(0, j-1) * N;
        const uint16_t* mid = g_floodTmp + j * N;
        const uint16_t* dn = g_floodTmp + std::min(N-1,j+1) * N;
        const uint16_t* cost = damage + j * N;
        const uint8_t* wall = walls + j * N;
        uint16_t* dest = cur + j * N;
        int i = lo;
#if defined(COMPLEXAD_SSE2)
        for (; i+7 <= hi; i+=8) {
            const auto m = min3(up+i, mid+i, dn+i);
            const auto mask = _mm_loadl_epi64(reinterpret_cast<const __m128i*>(wall+i));
            const auto blocked = _mm_or_si128(_mm_cmpeq_epi16(m,wallValue),
                                             _mm_cmpgt_epi16(_mm_unpacklo_epi8(mask,zero),zero));
            const auto v = _mm_adds_epu16(m,load(cost+i));
            const auto capped = _mm_add_epi16(v,_mm_cmpeq_epi16(v,wallValue));
            _mm_storeu_si128(reinterpret_cast<__m128i*>(dest+i),_mm_or_si128(capped,blocked));
            unreachable = _mm_and_si128(unreachable,blocked);
        }
#endif
        for (; i<=hi; ++i) {
            const uint32_t m = std::min(std::min(up[i],mid[i]),dn[i]);
            const uint32_t v = std::min<uint32_t>(m + cost[i],kFloodWall-1u);
            dest[i] = (m == kFloodWall || wall[i]) ? kFloodWall : static_cast<uint16_t>(v);
            any |= dest[i] != kFloodWall;
        }
    }
#if defined(COMPLEXAD_SSE2)
    any |= _mm_movemask_epi8(unreachable) != 0xffff;
#endif
    return any;
}

// Paths out of the flood, cheapest first by their own end score. Returns how many.
// padded: half a cell more round each shot (release 13b). The path is checked at cell centres every 50 ms and the judge sweeps it every 25 ms.
int FindFlood(const Ctx& ctx, ReachPlan out[kFloodPlans], bool padded = false)
{
    const CoreInput& in = *ctx.in;
    const Snapshot& s = *ctx.s;
    if (ctx.baseStep <= 0.f || (s.projectileCount == 0 && s.zoneCount == 0)) return 0;
    const int known = std::min(ctx.totalSteps, kMaxSteps);
    if (known < ctx.horizonSteps || known < 2) return 0;
    const float cell = std::min(ctx.baseStep*kFloodStride*kFloodCellOfStep,0.45f);
    if (!(cell >= 0.01f)) return 0;
    const float span = kFloodSide * cell;
    const Vec2 o{ in.player.x - 0.5f * span, in.player.y - 0.5f * span };
    const auto centre = [&](int i, int j) { return Vec2{ o.x + (static_cast<float>(i) + 0.5f) * cell, o.y + (static_cast<float>(j) + 0.5f) * cell }; };
    const int pi = kFloodSide / 2, pj = kFloodSide / 2;
    const Vec2 off = Sub(in.player, centre(pi, pj));
    const Vec2 org = Add(o, off);

    if (PlainFloor(*ctx.g, org, span)) {
        std::memset(g_floodWall,0,sizeof(g_floodWall));
    } else {
        for (int j = 0; j < kFloodSide; ++j)
            for (int i = 0; i < kFloodSide; ++i) {
                const Vec2 c = Add(centre(i, j), off);
                g_floodWall[j * kFloodSide + i] = BlockedForRoute(ctx,c);
            }
    }
    std::fill(g_flood[0], g_flood[0] + kFloodCells, kFloodWall);
    g_flood[0][pj * kFloodSide + pi] = 0;

    // Shots whose known path ever comes over the grid (past the known
    // positions they go straight on, so those near its edge stay in).
    static int nearShots[kMaxProjectiles];
    int nearCount = 0;
    {
        const float pastMs = static_cast<float>(std::max(0, kFloodSteps * kFloodStride - known)) * kStepMs;
        for (int i = 0; i < s.projectileCount; ++i) {
            const Projectile& p = s.projectiles[i];
            if (p.harmless) continue;
            const float m = p.truthHalf + 1.f + (p.lastStep >= known ? p.speed * pastMs : 0.f);
            const float bx0 = org.x - m, by0 = org.y - m, bx1 = org.x + span + m, by1 = org.y + span + m;
            bool in = p.beam;
            for (int b = 0; b < kBuckets && !in; ++b) {
                const Box& bx = s.shotBounds[b][i];
                in = bx.maxX >= bx.minX && bx.minX <= bx1 && bx.maxX >= bx0 && bx.minY <= by1 && bx.maxY >= by0;
            }
            if (!in) continue;
            nearShots[nearCount++] = i;
            if (p.lastStep < known || kFloodSteps * kFloodStride <= known) continue;
            // Past the known positions the shot keeps its last 200 ms mean
            // velocity, turning as much as it turned against the 200 ms
            // before: a spiral or a circling shot goes on curving, a straight
            // one straight, a wavy one along its mean line.
            Vec2& v = g_floodExV[i];
            float& turn = g_floodExTurn[i];
            turn = 0.f;
            const int w = kFloodExWindow;
            const int f = std::max(p.firstStep, 0);
            v = known - f >= w ? Mul(Sub(s.shotPos[known][i], s.shotPos[known - w][i]), 1.f / w)
                               : Sub(s.shotPos[known][i], s.shotPos[std::max(f, known - 1)][i]);
            if (known - f >= 2 * w) {
                const Vec2 va = Sub(s.shotPos[known - w][i], s.shotPos[known - 2 * w][i]);
                const Vec2 vb = Sub(s.shotPos[known][i], s.shotPos[known - w][i]);
                if (LenSq(va) > 1e-8f && LenSq(vb) > 1e-8f)
                    turn = std::clamp(std::atan2(Cross(va, vb), Dot(va, vb)) / w, -kFloodExMaxTurn, kFloodExMaxTurn);
            }
        }
    }
    static Beam::Cache<kFloodSide> laser;
    laser.Reset(s.projectileCount);
    // Each layer owns its damage and clipping range. Keep a single
    // reusable beam cache for a serial beam pass. Dense ordinary shots
    // are independent across time and benefit from short parallel batches.
    constexpr int kLayers = static_cast<int>(std::size(g_floodLayers));
    auto& layers = g_floodLayers;
    const bool parallel = nearCount >= 96 && g_pool.Threads() &&
        std::none_of(s.projectiles, s.projectiles + s.projectileCount,
                     [](const Projectile& p) { return p.beam; });
    int first = 1;
    auto draw = [&](int job, int) {
        if (Expired(in)) return;
        const int k = first + job;
        const int g1 = k * kFloodStride, g0 = g1 - kFloodStride;
        FloodLayer& layer = layers[job];
        const int lo = layer.lo = std::max(0, pi-k);
        const int hi = layer.hi = std::min(kFloodSide-1, pi+k);
        std::memset(layer.cost,0,sizeof(layer.cost));
        for (int ni = 0; ni < nearCount; ++ni) {
            const int i = nearShots[ni];
            const Projectile& p = s.projectiles[i];
            if (g1 < p.firstStep || (g1 > p.lastStep && p.lastStep < known)) continue;
            const auto at = [&](int g) {
                if (g <= known) return s.shotPos[std::max(p.firstStep, std::min(g, p.lastStep))][i];
                return Add(s.shotPos[known][i], FloodExTravel(g_floodExV[i], g_floodExTurn[i], g - known));
            };
            const uint16_t u = FloodUnits(p.hitCost);
            const Vec2 b = at(g1);
            if (p.beam) {
                const auto& rows = laser.Get(i, Sub(b, org), p, p.truthHalf + HitSlack(), cell);
                for (int y = std::max(lo, rows.first); y < std::min(hi + 1, rows.end); ++y) {
                    const auto span = rows.span[y];
                    const int end = std::min<int>(hi + 1, span.end);
                    for (int x = std::max<int>(lo, span.lo); x < end; ++x) {
                        uint16_t& v = layer.cost[y * kFloodSide + x];
                        v = static_cast<uint16_t>(std::min(30000, v + u));
                    }
                }
                continue;
            }
            // Swept over the flood step: a fast shot crosses cells between samples.
            const Vec2 a = at(std::max(g0, p.firstStep));
            const float h = p.truthHalf + HitSlack() + (padded ? 0.5f * cell : 0.f);
            const float x0 = std::min(a.x, b.x) - h - org.x, x1 = std::max(a.x, b.x) + h - org.x;
            const float y0 = std::min(a.y, b.y) - h - org.y, y1 = std::max(a.y, b.y) + h - org.y;
            layer.AddBox(cell, x0, y0, x1, y1, u);
        }
        if (LenSq(ctx.escape.dir)>0.f) {
            // Charge just the few hot cells reopened for escape. Failing
            // to charge these makes waiting on the strip the cheapest path.
            const uint16_t ground = FloodUnits(kHazardPerStep*kFloodStride);
            const float spanX = std::fabs(ctx.escape.dir.x)*ctx.escape.distance+0.6f;
            const float spanY = std::fabs(ctx.escape.dir.y)*ctx.escape.distance+0.6f;
            const int dx = int(std::ceil(spanX/cell)), dy = int(std::ceil(spanY/cell));
            for (int j=std::max(layer.lo,pj-dy); j<=std::min(layer.hi,pj+dy); ++j)
                for (int i=std::max(layer.lo,pi-dx); i<=std::min(layer.hi,pi+dx); ++i)
                    if (!g_floodWall[j*kFloodSide+i] && OnHazard(*ctx.g,Add(centre(i,j),off))) {
                        auto& v = layer.cost[j*kFloodSide+i];
                        v = static_cast<uint16_t>(std::min(30000,int(v)+int(ground)));
                    }
        }
        const float tMs = static_cast<float>(g1) * kStepMs;
        for (int z = 0; z < s.zoneCount; ++z) {
            const Zone& zn = s.zones[z];
            if (tMs >= zn.tStartMs && tMs <= zn.tEndMs) layer.AddDisc(cell, Sub(ZoneAt(zn, tMs), org), zn.r + ZonePad::Comfort(in.settings.comfortTiles, in.snap->aoePadOld), FloodUnits(zn.hitCost));
        }
        if (in.settings.avoidEnemies)
            for (int e = 0; e < s.enemyCount; ++e) {
                const Enemy& en = s.enemies[e];
                if (SkipSpacing(en)) continue;
                const float r = std::max(en.keepout, en.contact);
                if (r <= 0.f) continue;
                const Vec2 centre = Sub(Add(en.pos,Mul(en.vel,std::min(tMs,kEnemyLeadCapMs))),org);
                if (EstimatedRadius(en)) {
                    if (en.keepout > en.contact)
                        layer.AddDisc(cell,centre,en.keepout,FloodUnits(0.02f*kKeepoutCost),en.contact);
                    if (en.contact > 0.f)
                        layer.AddDisc(cell,centre,en.contact,FloodUnits(en.shotCost > 0.f ? en.shotCost : kContactCost));
                } else {
                    const float cost = en.keepout > 0.f ? (en.keepoutCost > 0.f ? en.keepoutCost : kKeepoutCost) : kContactCost;
                    layer.AddDisc(cell,centre,r,FloodUnits(cost));
                }
            }
    };
    int last = 0;
    bool blocked = false;
    while (first <= kFloodSteps && !blocked) {
        if (Expired(in)) return 0;
        const int count = parallel ? std::min(kFloodSteps + 1 - first, kLayers) : 1;
        if (count == 1) draw(0,0);
        else g_pool.Run(count, draw);
        if (Expired(in)) return 0;
        for (int job=0; job<count; ++job) {
            const int k = first + job;
            const auto& layer = layers[job];
            if (!FloodAdvance(g_flood[k-1],g_flood[k],layer.cost,g_floodWall,layer.lo,layer.hi)) {
                blocked = true;
                break;
            }
            last = k;
        }
        first += count;
    }
    if (last * kFloodStride < ctx.horizonSteps) return 0;

    // End cells: the cheapest, the cheapest at firing distance, the WASD way.
    const float tEnd = static_cast<float>(last * kFloodStride) * kStepMs;
    const Target& t = s.target;
    const Vec2 tp = TargetLead(t, tEnd);
    const bool band = ctx.rangeActive && t.has;
    const bool wish = in.hasIntent && LenSq(in.intent) > 0.01f;
    int endCell[kFloodPlans];
    int ends = 0;
    for (int kind = 0; kind < kFloodPlans; ++kind) {
        if ((kind == 1 && !band) || (kind == 2 && !wish) ||
            (kind == 3 && !(s.air.has && s.air.weight > 0.f))) continue;
        float bestScore = 1e30f; int bc = -1;
        for (int c = 0; c < kFloodCells; ++c) {
            const uint16_t d = g_flood[last][c];
            if (d == kFloodWall) continue;
            const Vec2 q = Add(centre(c % kFloodSide, c / kFloodSide), off);
            float score = static_cast<float>(d) + kFloodNearUnits * Len(Sub(q, in.player));
            if (kind == 1) {
                const float dist = Len(Sub(q, tp));
                const float lo = t.bandHi > 0.f ? t.bandLo : t.preferDist - t.tolerance;
                const float hi = t.bandHi > 0.f ? t.bandHi : t.preferDist + t.tolerance;
                score += kFloodBandUnits * (dist < lo ? lo - dist : (dist > hi ? dist - hi : 0.f));
            } else if (kind == 2) {
                score -= kFloodWishUnits * Dot(Sub(q, in.player), in.intent);
            } else if (kind == 3) {
                score += std::max(kFloodBandUnits * s.air.weight * std::max(0.f, Len(Sub(q, s.air.pos)) - s.air.radius),
                                  AirDeadline(ctx, q) / kFloodUnit);
            }
            if (score < bestScore) { bestScore = score; bc = c; }
        }
        bool dup = bc < 0;
        for (int e = 0; e < ends && !dup; ++e) dup = endCell[e] == bc;
        if (!dup) endCell[ends++] = bc;
    }

    int made = 0;
    static int pathI[kFloodSteps + 1], pathJ[kFloodSteps + 1];
    for (int e = 0; e < ends; ++e) {
        pathI[last] = endCell[e] % kFloodSide; pathJ[last] = endCell[e] / kFloodSide;
        // Back through time to the neighbour the cost came from; staying put
        // wins ties, so the moves come as late as the danger allows.
        bool ok = true;
        for (int k = last - 1; k >= 0 && ok; --k) {
            const int ci = pathI[k + 1], cj = pathJ[k + 1];
            int ni = ci, nj = cj;
            uint16_t bestD = g_flood[k][cj * kFloodSide + ci];
            for (int dj = -1; dj <= 1; ++dj)
                for (int di = -1; di <= 1; ++di) {
                    const int ii = ci + di, jj = cj + dj;
                    if (ii < 0 || jj < 0 || ii >= kFloodSide || jj >= kFloodSide) continue;
                    const uint16_t d = g_flood[k][jj * kFloodSide + ii];
                    if (d < bestD) { bestD = d; ni = ii; nj = jj; }
                }
            ok = bestD != kFloodWall;
            pathI[k] = ni; pathJ[k] = nj;
        }
        if (!ok) continue;
        ReachPlan& rp = out[made];
        rp = ReachPlan{};
        rp.steps = std::min(kReachSteps, last * kFloodStride);
        for (int g = 0; g < rp.steps; ++g) {
            const int k = g / kFloodStride;
            rp.step[g] = Mul(Vec2{ static_cast<float>(pathI[k + 1] - pathI[k]), static_cast<float>(pathJ[k + 1] - pathJ[k]) },
                             cell / (ctx.baseStep * kFloodStride));
        }
        int at = 0;
        for (int sg = 0; sg < kSegments; ++sg) {
            Vec2 sum{};
            for (int g = 0; g < ctx.segSteps[sg] && at + g < rp.steps; ++g) sum = Add(sum, rp.step[at + g]);
            rp.seg[sg] = Mul(sum, 1.f / static_cast<float>(ctx.segSteps[sg]));
            at += ctx.segSteps[sg];
        }
        rp.has = true;
        ++made;
    }
    return made;
}

int BuildSpotSeeds(const Ctx& ctx, Work& w, Vec2 out[kSpotSeeds][kSegments])
{
    const Snapshot& s = *ctx.s;
    const CoreInput& in = *ctx.in;
    if ((s.projectileCount == 0 && s.zoneCount == 0) || ctx.baseStep <= 0.f) return 0;
    const Grid& g = *ctx.g;
    const int H = ctx.horizonSteps;
    // Judged past the horizon, half the way-out tail: a spot the next volley
    // reaches soon after the plan ends is not a refuge.
    const int T = std::min(ctx.totalSteps, H + TerminalSteps() / 2);
    const float maxReach = ctx.baseStep * static_cast<float>(H) * (s.shotPadOld ? 0.75f : 1.f);

    // Shots that come anywhere near the spot lattice over [0, T], with their
    // box over the whole window.
    static Box wideBox[kMaxProjectiles];
    static int wide[kMaxProjectiles];
    static int slotOf[kMaxProjectiles];
    static uint32_t slotStamp[kMaxProjectiles];
    static uint32_t slotGen = 0;
    if (++slotGen == 0) { std::memset(slotStamp, 0, sizeof(slotStamp)); slotGen = 1; }
    int wideCount = 0;
    {
        const int bLast = std::min(kBuckets - 1, T / kBucketSteps);
        const float reachBack = maxReach + 1.f - kLaneWidthTiles - kLaneReachTiles;
        // The broad phase answers "near this box" per bucket; one query per
        // bucket over the lattice's box.
        for (int b = 0; b <= bLast; ++b) {
            GatherCandidates(ctx, w, in.player, std::max(0.f, reachBack), b * kBucketSteps, b * kBucketSteps);
            for (int ci = 0; ci < w.candCount; ++ci) {
                const int i = w.cand[ci];
                if (s.projectiles[i].harmless) continue;
                if (slotStamp[i] != slotGen) {
                    slotStamp[i] = slotGen;
                    slotOf[i] = wideCount;
                    wide[wideCount] = i;
                    wideBox[wideCount] = Box{};
                    ++wideCount;
                }
                const int slot = slotOf[i];
                const Box& bx = s.shotBounds[b][i];
                Box& u = wideBox[slot];
                u.minX = std::min(u.minX, bx.minX); u.maxX = std::max(u.maxX, bx.maxX);
                u.minY = std::min(u.minY, bx.minY); u.maxY = std::max(u.maxY, bx.maxY);
            }
        }
    }

    Spot best[kSpotSeeds];
    int bestCount = 0;
    static int local[kMaxProjectiles];
    const bool avoid = ctx.avoidHazard && !OnHazard(g, in.player);
    for (float r : kSpotRadii) {
        if (r > maxReach) break;
        const int kA = std::max(1, static_cast<int>(std::ceil(r / ctx.baseStep)));
        for (int ai = 0; ai < kSpotAngles; ++ai) {
            if (Expired(in)) return 0;
            const float a = kTwoPi * (static_cast<float>(ai) + (r > 1.f ? 0.5f : 0.f)) / static_cast<float>(kSpotAngles);
            const Vec2 u{ std::cos(a), std::sin(a) };
            const Vec2 spot = Add(in.player, Mul(u, r));
            if (!Standable(g, spot, avoid) || !Standable(g, Add(in.player, Mul(u, r * 0.5f)), avoid)) continue;

            // Shots whose whole-window box reaches this spot's line.
            int n = 0;
            const float lx0 = std::min(in.player.x, spot.x) - 0.6f, lx1 = std::max(in.player.x, spot.x) + 0.6f;
            const float ly0 = std::min(in.player.y, spot.y) - 0.6f, ly1 = std::max(in.player.y, spot.y) + 0.6f;
            for (int wi = 0; wi < wideCount; ++wi) {
                const Box& b = wideBox[wi];
                if (b.minX > lx1 || b.maxX < lx0 || b.minY > ly1 || b.maxY < ly0) continue;
                local[n++] = wide[wi];
            }

            int firstHit = INT_MAX;
            float minClear = 1.f;
            for (int k = 2; k <= T && firstHit == INT_MAX; k += 2) {
                const Vec2 q = k < kA ? Add(in.player, Mul(u, ctx.baseStep * static_cast<float>(k))) : spot;
                for (int li = 0; li < n; ++li) {
                    const int i = local[li];
                    const Projectile& pr = s.projectiles[i];
                    if (k < pr.firstStep || k > pr.lastStep) continue;
                    const Vec2 b = s.shotPos[k][i];
                    float d = pr.beam ? PointSegDist(q, b, Add(b, Mul(pr.beamDir, pr.beamLen)))
                                      : Cheb(b.x - q.x, b.y - q.y);
                    // This way-out check samples every 50 ms; with the exact test a
                    // fast shot can step over the box between samples: sweep it.
                    if (s.exactShots && !pr.beam && k - 2 >= pr.firstStep) {
                        const Vec2 q0 = (k - 2) < kA ? Add(in.player, Mul(u, ctx.baseStep * static_cast<float>(k - 2))) : spot;
                        const Vec2 b0 = s.shotPos[k - 2][i];
                        d = std::min(d, MinChebOnSegment(b0.x - q0.x, b0.y - q0.y, b.x - q.x, b.y - q.y));
                    }
                    const float m = d - pr.truthHalf - HitSlack();
                    if (m <= 0.f) { firstHit = k; break; }
                    minClear = std::min(minClear, m);
                }
                if (firstHit != INT_MAX) break;
                const float tMs = static_cast<float>(k) * kStepMs;
                for (int zi = 0; zi < s.zoneCount; ++zi) {
                    const Zone& z = s.zones[zi];
                    if (tMs < z.tStartMs - kStepMs || tMs > z.tEndMs) continue;
                    if (Len(Sub(q, ZoneAt(z, tMs))) < z.r + ZonePad::Comfort(in.settings.comfortTiles, in.snap->aoePadOld)) { firstHit = k; break; }
                }
            }
            // Hit-free first; then clearance; then room around the spot; then the shorter walk.
            float wallPen = 0.f;
            if (g.annotated) {
                const int gi = g.Index(static_cast<int>(std::floor(spot.x)), static_cast<int>(std::floor(spot.y)));
                if (gi >= 0 && (g.aux[gi] & kAuxNearWall)) wallPen = (1.f - WallDistance(g, spot, true) / kWallNearTiles) * 15.f;   // damaging ground only
            }
            if (ctx.retreat) wallPen += RetreatLack(*ctx.retreat, spot) * 15.f;
            const float score = (firstHit == INT_MAX ? 0.f : 1000.f + static_cast<float>(T - firstHit) * 10.f)
                              - std::max(0.f, minClear) * 20.f + r * 2.f + wallPen;
            if (bestCount == kSpotSeeds && score >= best[bestCount - 1].score) continue;
            int pos = bestCount < kSpotSeeds ? bestCount++ : kSpotSeeds - 1;
            while (pos > 0 && best[pos - 1].score > score) { best[pos] = best[pos - 1]; --pos; }
            best[pos] = Spot{ u, r, score };
        }
    }

    // "Walk straight to the spot, then stand": per-segment speed fractions.
    for (int si = 0; si < bestCount; ++si) {
        float remaining = best[si].dist;
        for (int seg = 0; seg < kSegments; ++seg) {
            const float travel = ctx.baseStep * static_cast<float>(ctx.segSteps[seg]);
            const float f = travel > 0.f ? std::min(1.f, remaining / travel) : 0.f;
            out[si][seg] = f > (s.shotPadOld ? 0.05f : 0.f) ? Mul(best[si].dir, f) : Vec2{};
            remaining -= travel * f;
        }
    }
    return bestCount;
}

// Scratch: single solve at a time (g_solveMutex).
constexpr int kFirstMax = 2 * kDirCount + 1 + kMaxSeeds + kDirCount/2;
constexpr int kOptMax   = kDirCount + 6;   // plus eight partial headings
constexpr int kNextMax  = std::max(kFirstMax, kBeamWidth * kOptMax);
Node g_beam[kBeamWidth];
Node g_next[kNextMax];
int  g_order[kNextMax];
struct Expand { int parent; Vec2 dir; };
Expand g_expand[kNextMax];
BroadPhase& Phase() { static BroadPhase* const bp = new BroadPhase(); return *bp; }

void SortByCost(int n)
{
    for (int i = 0; i < n; ++i) g_order[i] = i;
    std::sort(g_order, g_order + n, [](int a, int b) { return g_next[a].c.total < g_next[b].c.total; });
}

} // namespace

// ── Public helpers ───────────────────────────────────────────────────────────

// Host replays sweep the plant allowance (see g_plantSlack). Not called live.
void SetPlantSlack(float v) { g_plantSlack = v; }

bool Standable(const Grid& g, Vec2 p, bool avoidHazard)
{
    if (!g.valid) return true;   // no map: never invent walls
    if (!Finite(p)) return false;
    bool ok;
    if (g.gameRule) {
        ok = Movement::Collision::Standable(g, p.x, p.y);
    } else {
        const int tx = static_cast<int>(std::floor(p.x)), ty = static_cast<int>(std::floor(p.y));
        if ((g(tx, ty) & kTileKnown) == 0) return false;
        ok = !Movement::TileOccupancy::BoxBlocked(g, p.x, p.y) &&
             !Movement::TileOccupancy::FullOccupyBlocked(g, p.x, p.y);
    }
    if (ok && avoidHazard) ok = !OnHazard(g, p);
    return ok;
}

bool OnHazard(const Grid& g, Vec2 p)
{
    if (!g.valid || !Finite(p)) return false;
    return (g(static_cast<int>(std::floor(p.x)), static_cast<int>(std::floor(p.y))) & kTileDamaging) != 0;
}

bool HazardAt(const Grid& g, Vec2 p, float tMs)
{
    if (!g.hasTimedHazard) return OnHazard(g, p);
    if (!g.valid || !Finite(p)) return false;
    const int i = g.Index(static_cast<int>(std::floor(p.x)), static_cast<int>(std::floor(p.y)));
    return i >= 0 && tMs >= g.hazOnMs[i] && tMs < g.hazOffMs[i];
}

Vec2 PushAt(const Grid& g, Vec2 p)
{
    if (!g.hasPush || !Finite(p)) return {};
    const int i = g.Index(static_cast<int>(std::floor(p.x)), static_cast<int>(std::floor(p.y)));
    return i < 0 ? Vec2{} : Vec2{ g.pushX[i], g.pushY[i] };
}

bool SinkAt(const Grid& g, Vec2 p)
{
    return (g(static_cast<int>(std::floor(p.x)), static_cast<int>(std::floor(p.y))) & kTileSink) != 0;
}

float SpeedMulAt(const Grid& g, Vec2 p)
{
    const int i = g.Index(static_cast<int>(std::floor(p.x)), static_cast<int>(std::floor(p.y)));
    if (i < 0) return 1.f;
    const float s = g.speed[i];
    return (std::isfinite(s) && s > 0.05f) ? s : 1.f;
}

void SelectZones(Snapshot& s, Vec2 player)
{
    if (s.zoneCount <= kMaxZones) return;
    // How soon the player could stand in each, never before the zone is live.
    // The bound is the fastest the movement model allows (SPD 75 with Speedy,
    // 9.6 x 1.5 tiles/s): a slower figure called zones out of reach that a
    // boosted player walks into.
    constexpr float kWalkTpMs = 0.0144f;
    static float key[kMaxZoneStage];
    static int   idx[kMaxZoneStage];
    static Zone  keep[kMaxZones];
    int n = 0;
    for (int i = 0; i < s.zoneCount; ++i) {
        const Zone& z = s.zones[i];
        const float tReach = std::max(0.f, Len(Sub(z.c, player)) - z.r) / (kWalkTpMs + Len(z.velocityPerMs));
        if (tReach > z.tEndMs) continue;   // over before the player could get there
        // A zone the player already stands in hits unless they move: it goes
        // ahead of every zone that only matters if they walk into it, however
        // many of those start sooner.
        // Only applies under pressure on the 64 slots. Always keep inside
        // circles in the first group. Rank other unconfirmed repeats last.
        key[i] = tReach <= 0.f ? z.tStartMs - 1.0e9f : std::max(tReach, z.tStartMs) +
            (z.unconfirmedRepeat ? 200000.f : 0.f);
        idx[n++] = i;
    }
    const int m = std::min(n, kMaxZones);
    // Reachable zones are about to be dropped: the plan is made on a partial
    // picture and must say so.
    if (n > m) s.limited = true;
    std::partial_sort(idx, idx + m, idx + n, [](int a, int b) { return key[a] < key[b]; });
    for (int k = 0; k < m; ++k) keep[k] = s.zones[idx[k]];
    for (int k = 0; k < m; ++k) s.zones[k] = keep[k];
    s.zoneCount = m;
}

Vec2 StepMove(const Grid& g, Vec2 from, Vec2 delta, bool avoidHazard)
{
    // R11k: with Safe Walk the whole step counts, not only where it ends: the search's steps are longer
    // than a frame's, and the same test here serves both (FrameMove issues what the search accepted).
    const bool whole = avoidHazard && g.groundRule;
    const Vec2 full = Add(from, delta);
    if (Standable(g, full, avoidHazard) && !(whole && GroundRule::Crosses(g, from, full))) return full;
    if (whole) {   // R11k: the step heads across a corner between two damaging squares, and reaches past it
        Vec2 corner;
        if (GroundRule::CornerStep(g, from, delta, corner, nullptr, g.keysOwnWalls) && Standable(g, corner, true)) return corner;
    }
    if (delta.x != 0.f) {
        const Vec2 xs{ from.x + delta.x, from.y };
        if (Standable(g, xs, avoidHazard) && !(whole && GroundRule::Crosses(g, from, xs))) return xs;
    }
    if (delta.y != 0.f) {
        const Vec2 ys{ from.x, from.y + delta.y };
        if (Standable(g, ys, avoidHazard) && !(whole && GroundRule::Crosses(g, from, ys))) return ys;
    }
    return from;
}

Vec2 FrameMove(const Grid& g, Vec2 pos, Vec2 origin, Vec2 delta, bool avoidHazard, bool holdAtOrigin)
{
    if (holdAtOrigin && avoidHazard && g.valid && !OnHazard(g, origin) && Standable(g, origin, true)) return origin;
    const Vec2 to = StepMove(g, origin, delta, avoidHazard);
    if (LenSq(Sub(to, origin)) > 1e-10f) {
        // A point-only destination check can miss a corner or a thin floor
        // crossing between endpoints. Sample the short issued segment too.
        const Vec2 travel = Sub(to, origin);
        const int count = std::clamp(static_cast<int>(std::ceil(Len(travel) / 0.1f)), 1, 64);
        if (avoidHazard && !g.groundRule) for (int i = 1; i <= count; ++i)   // R11k: StepMove has tested the whole step
            if (OnHazard(g, Add(origin, Mul(travel, static_cast<float>(i) / count))))
                return Standable(g, origin, true) ? origin : pos;
        return to;
    }
    // Preserve game wall slides and SafeWalk-off movement. An explicitly
    // validated anchor hold was handled above; only undo an unplanned step
    // that actually crossed from known safe to known damaging ground here.
    if (avoidHazard && g.valid && !OnHazard(g, origin) && OnHazard(g, pos) &&
        Standable(g, origin, true)) return origin;
    return pos;
}

bool LineOfSight(const Grid& g, Vec2 a, Vec2 b)
{
    if (!g.valid) return false;
    return ShotPath::Line(a.x, a.y, b.x, b.y,
        [&](int x, int y) { return g(x,y); }, kTileKnown,
        Movement::TileOccupancy::kTileShotBlock) == ShotPath::Status::Clear;
}

static std::atomic<bool> g_hitLow{ false };
void SetHitLow(bool on) { g_hitLow.store(on, std::memory_order_relaxed); }

float DamageCost(float damage, bool armorPiercing, float defense, float hp, float maxHp)
{
    // Unknown damage is treated as a moderate hit, never as free. The base is
    // above the worst case of the soft terms over a plan (see the weights);
    // past it a hit costs its share of the HP (see kHitBaseCost).
    float frac = 0.15f;
    bool lethal = false;
    float low = 0.f;
    if (std::isfinite(damage) && damage > 0.f) {
        const float def = (armorPiercing || !std::isfinite(defense)) ? 0.f : std::max(0.f, defense);
        // The game floors defence reduction at a fraction of the raw damage.
        const float eff = std::max(damage - def, damage * 0.15f);
        if (std::isfinite(hp) && hp > 0.f) {
            frac = eff / hp;
            lethal = eff >= hp;
            if (g_hitLow.load(std::memory_order_relaxed) && std::isfinite(maxHp) && maxHp >= hp) {
                const float line = kHitLowLine * maxHp;
                const float below = std::min(hp, line) - std::max(hp - eff, 0.f);
                if (below > 0.f) low = kHitLowCost * below / maxHp;
            }
        }
    }
    return kHitBaseCost + kHitFracCost * std::min(frac, 1.5f) + low + (lethal ? kHitLethalCost : 0.f);
}

int HorizonSteps(float horizonMs)
{
    const float h = std::clamp(horizonMs, 300.f, kMaxHorizonMs);
    return std::max(kSegments * 2, static_cast<int>(std::lround(h / kStepMs)));
}

int TerminalSteps() { return static_cast<int>(kTerminalMs / kStepMs); }

void SegmentSteps(float horizonMs, int out[kSegments], int firstLeg)
{
    // 10 / 20 / 30 / 40 % of the horizon: fine control now, coarse later.
    static constexpr float kFrac[kSegments] = { 0.1f, 0.2f, 0.3f, 0.4f };
    const int total = HorizonSteps(horizonMs);
    int used = 0;
    for (int i = 0; i < kSegments - 1; ++i) {
        out[i] = std::max(2, static_cast<int>(std::lround(total * kFrac[i])));
        if (firstLeg > 0) out[i] = i == 0 ? firstLeg : std::max(2, static_cast<int>(std::lround(total * kFrac[i - 1])));   // rel-41: the usual first leg becomes the second
        used += out[i];
    }
    out[kSegments - 1] = std::max(2, total - used);
    // Keep the exact horizon. SimSegment uses single steps if a segment
    // cannot be split evenly. RunReach must start its tail at this same sum.
}

// R11f plan retime. The heading a plan (per-leg headings) has `ms` after its start; past its end, its last heading.
Vec2 PlanHeadingAt(const Ctx& ctx, const Vec2 plan[kSegments], float ms)
{
    float b = 0.f; int j = 0;
    const int* legs = ctx.in->prevPlanLegs[0] > 0 ? ctx.in->prevPlanLegs : ctx.segSteps;   // rel-41: the plan's own legs
    for (; j < kSegments - 1; ++j) { b += legs[j] * kStepMs; if (ms < b) break; }
    return plan[j];
}

void FinalizeProjectile(Snapshot& s, int i)
{
    Projectile& p = s.projectiles[i];
    p.firstStep = std::max(0, p.firstStep);
    p.lastStep = std::min(p.lastStep, kMaxSteps);
    // Nominal speed may understate the sampled motion on curves and jumps.
    float shotStep = p.speed * kStepMs;
    // Headings for the lane term (sampled travel direction; zero when still).
    for (int k = p.firstStep; k <= p.lastStep; ++k) {
        const int a = std::max(p.firstStep, k - 1), b = std::min(p.lastStep, k + 1);
        if (k > a) {
            const Vec2 delta = Sub(s.shotPos[k][i],s.shotPos[a][i]);
            shotStep = std::max(shotStep,Cheb(delta.x,delta.y));
        }
        s.shotHeading[k][i] = (b > a) ? Normalize(Sub(s.shotPos[b][i], s.shotPos[a][i])) : Vec2{};
    }
    // Per-step relevance radii. Player travel per step is bounded by the fastest
    // plausible movement (~16 tiles/s, Speedy on speed ground).
    constexpr float kMaxPlayerStep = 0.016f * kStepMs;
    // Sized for the 50 ms stride (two grid steps of relative motion).
    p.closeBand = std::max(p.half,p.truthHalf) + kHitSlackTiles + kNearBandTiles
                + 2.f * (shotStep + kMaxPlayerStep);
    p.nearReach = p.beam ? 1e30f : p.closeBand;
    p.reach = p.beam ? 1e30f
                     : std::max(p.closeBand, p.half + kNearBandTiles + kLaneWidthTiles + kLaneReachTiles
                                              + p.speed * kStepMs + kMaxPlayerStep);

    for (int b = 0; b < kBuckets; ++b) s.shotBounds[b][i] = Box{};
    // Include both beam endpoints, not a square of beamLen on every side.
    const Vec2 axis = p.beam ? Mul(p.beamDir, p.beamLen) : Vec2{};
    const Vec2 lo{ std::min(0.f, axis.x) - p.half, std::min(0.f, axis.y) - p.half };
    const Vec2 hi{ std::max(0.f, axis.x) + p.half, std::max(0.f, axis.y) + p.half };
    const int from = p.pulseBeam ? std::max(0, p.firstStep-static_cast<int>(Kogbold::kReserveMs/kStepMs)) : p.firstStep;
    for (int k = from; k <= p.lastStep; ++k) {
        const Vec2 q = s.shotPos[std::max(k,p.firstStep)][i];
        // A step on a bucket boundary is visible from both buckets.
        const int b0 = k / kBucketSteps;
        const int bLo = (k % kBucketSteps == 0 && b0 > 0) ? b0 - 1 : b0;
        for (int b = bLo; b <= b0; ++b) {
            Box& bx = s.shotBounds[b][i];
            bx.minX = std::min(bx.minX, q.x + lo.x);
            bx.maxX = std::max(bx.maxX, q.x + hi.x);
            bx.minY = std::min(bx.minY, q.y + lo.y);
            bx.maxY = std::max(bx.maxY, q.y + hi.y);
        }
    }
}

int FirstStepClearOfBeam(const Grid* g, const Snapshot& s, int idx, Vec2 player, float speedPerMs, bool avoidHazard, Vec2 key)
{
    const Projectile& p = s.projectiles[idx];
    const int start = std::max(0, p.firstStep);
    if (!p.beam || !Finite(player)) return p.firstStep;
    const float slack = ShotSlack(s);
    const float radius = p.truthHalf + slack;
    const Vec2 axis = Mul(p.beamDir, p.beamLen);
    const auto gap = [&](Vec2 q, int k) { const Vec2 o = s.shotPos[k][idx]; return PointSegDist(q, o, Add(o, axis)); };
    const float now = gap(player, start);
    if (!(now <= radius)) return p.firstStep;
    const float speed = speedPerMs > 0.f && std::isfinite(speedPerMs) ? speedPerMs : StandOn::kUnknownSpeedPerMs;
    // Over open ground: the player's distance to the segment grows by at most what it walks.
    int open = start;
    while (open < p.lastStep && speed * kStepMs * static_cast<float>(open) <= radius - gap(player, open)) ++open;
    if (!g || !g->valid) return open;
    // The same walk with the walls, the ground's speed and the search's compass. The nearest side may be a wall.
    const float here = g->hasSpeedMods ? SpeedMulAt(*g, player) : 1.f;
    const float unit = here > 0.f ? speed / here : speed;
    const auto walkOut = [&](Vec2 dir, int limit) {   // first step clear of it, or limit + 1
        Vec2 q = player;
        for (int k = 1; k <= limit; ++k) {
            const float v = g->hasSpeedMods ? unit * SpeedMulAt(*g, q) : speed;
            const Vec2 n = StepMove(*g, q, Mul(dir, v * kStepMs), avoidHazard);
            const Vec2 push = g->hasPush ? PushAt(*g, q) : Vec2{};
            q = LenSq(push) > 0.f ? StepMove(*g, n, Mul(push, kStepMs), false) : n;
            if (k >= start && gap(q, k) > radius) return k;
        }
        return limit + 1;
    };
    int best = p.lastStep + 1;
    for (int h = 0; h < kDirCount; ++h) best = std::min(best, walkOut(HeadingDir(h), best - 1));
    if (best > p.lastStep) return open;   // no straight way out: a turn may still find one, so it counts from the open-ground step
    if (LenSq(key) > 0.f) {
        const int limit = std::min(best + kBeamKeySteps, static_cast<int>(p.lastStep)), k = walkOut(Normalize(key), limit);
        if (k <= limit) return std::max(best, k);
    }
    return best;
}

int StandOnBeams(const Grid* g, Snapshot& s, Vec2 player, float speedPerMs, bool avoidHazard, Vec2 key)
{
    int changed = 0;
    for (int i = 0; i < s.projectileCount; ++i) {
        Projectile& p = s.projectiles[i];
        if (!p.beam || p.pulseBeam || p.firstStep != 0 || p.id < 0) continue;
        const int k = FirstStepClearOfBeam(g, s, i, player, speedPerMs, avoidHazard, key);
        if (k == p.firstStep) continue;
        p.firstStep = k;
        FinalizeProjectile(s, i);
        ++changed;
    }
    return changed;
}

int PickCrowds(const Vec2* players, int count, Vec2 me, const Vec2* prev, Goal& chosen, Goal* all, int maxAll)
{
    chosen = Goal{};
    constexpr int kMax = 64;
    const int n = std::min(count, kMax);
    if (n < 2) return 0;
    // Union-find over "closer than the link distance".
    int parent[kMax];
    for (int i = 0; i < n; ++i) parent[i] = i;
    const auto find = [&](int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; };
    for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n; ++j)
            if (LenSq(Sub(players[i], players[j])) <= kCrowdLinkTiles * kCrowdLinkTiles) parent[find(i)] = find(j);

    struct Group { Vec2 sum{}; int count = 0; float spread = 0.f; float score = 0.f; Vec2 c{}; };
    Group groups[kMax];
    int root[kMax];
    int groupCount = 0;
    int groupOf[kMax];
    for (int i = 0; i < n; ++i) {
        const int r = find(i);
        int gi = -1;
        for (int k = 0; k < groupCount; ++k) if (root[k] == r) { gi = k; break; }
        if (gi < 0) { gi = groupCount++; root[gi] = r; groups[gi] = Group{}; }
        groupOf[i] = gi;
        groups[gi].sum = Add(groups[gi].sum, players[i]);
        ++groups[gi].count;
    }
    for (int k = 0; k < groupCount; ++k) groups[k].c = Mul(groups[k].sum, 1.f / static_cast<float>(groups[k].count));
    for (int i = 0; i < n; ++i) groups[groupOf[i]].spread += Len(Sub(players[i], groups[groupOf[i]].c));

    // A lone player is not a crowd. Close, then big, wins.
    Goal found[kMax];
    float score[kMax];
    int foundCount = 0;
    for (int k = 0; k < groupCount; ++k) {
        Group& gr = groups[k];
        if (gr.count < 2) continue;
        gr.spread /= static_cast<float>(gr.count);
        Goal gl{};
        gl.has = true;
        gl.pos = gr.c;
        gl.radius = std::clamp(gr.spread + 1.f, 1.5f, 4.5f);
        gl.weight = std::min(1.f, static_cast<float>(gr.count) / 3.f);
        found[foundCount] = gl;
        // Distance dominates: walking 15 tiles through a fight to a bigger group
        // costs more than the group gives (a recording had the player turn
        // back from a pair 2 tiles away toward five players 15 tiles off).
        // sqrt(count) * exp(-d/6): ten players 8 tiles away about tie with two
        // players 3 tiles away.
        score[foundCount] = std::sqrt(static_cast<float>(gr.count)) * std::exp(-Len(Sub(gr.c, me)) / 6.f);
        ++foundCount;
    }
    if (foundCount == 0) return 0;
    // Best first.
    for (int a = 1; a < foundCount; ++a)
        for (int b = a; b > 0 && score[b] > score[b - 1]; --b) { std::swap(score[b], score[b - 1]); std::swap(found[b], found[b - 1]); }
    int pick = 0;
    if (prev) {
        // Keep following the group we were with unless another is clearly better.
        for (int k = 0; k < foundCount; ++k)
            if (LenSq(Sub(found[k].pos, *prev)) <= 3.f * 3.f && score[k] >= kCrowdKeepFrac * score[0]) { pick = k; break; }
    }
    chosen = found[pick];
    for (int k = 0; k < std::min(foundCount, maxAll); ++k) all[k] = found[k];
    return foundCount;
}

float PressureRadius(const Enemy& e)
{
    if (e.shotSpeed <= 0.f || SkipSpacing(e)) return 0.f;
    if (e.narrowPressure && EstimatedRadius(e)) return 1.2f;
    return std::clamp(e.shotSpeed * kPressureReactMs, 1.f, kPressureMaxTiles) +
           std::min(e.vmax * kPressureReactMs, kPressureMoverTiles);
}

void AnnotateGrid(Grid& g)
{
    g.annotated = false;
    g.hasSpeedMods = false;
    g.maxSpeedMul = 1.f;
    g.hasPush = false;
    g.maxPush = 0.f;
    if (!g.valid) return;
    constexpr int N = kGridSide * kGridSide;
    for (int i = 0; i < N; ++i) {
        const float sp = g.speed[i];
        if (std::isfinite(sp) && sp > 0.05f && sp != 1.f) {
            g.hasSpeedMods = true;
            g.maxSpeedMul = std::max(g.maxSpeedMul, sp);
        }
        const float px = g.pushX[i], py = g.pushY[i];
        if (!std::isfinite(px) || !std::isfinite(py)) { g.pushX[i] = g.pushY[i] = 0.f; continue; }
        if (px != 0.f || py != 0.f) {
            g.hasPush = true;
            g.maxPush = std::max(g.maxPush, std::sqrt(px * px + py * py));
        }
    }

    // Near-wall flags: a wall or damaging square (FloorEdge) within
    // ceil(kWallNearTiles) squares (Chebyshev), by a separable max filter.
    // Only flagged squares pay the exact distance lookup in the planner.
    {
        const int R = static_cast<int>(std::ceil(kWallNearTiles));
        static uint8_t row[N];
        for (int y = 0; y < kGridSide; ++y) {
            for (int x = 0; x < kGridSide; ++x) {
                uint8_t any = 0;
                for (int dx = std::max(0, x - R); dx <= std::min(kGridSide - 1, x + R) && !any; ++dx)
                    any = FloorEdge(g.flags[y * kGridSide + dx]) ? 1 : 0;
                row[y * kGridSide + x] = any;
            }
        }
        for (int y = 0; y < kGridSide; ++y) {
            for (int x = 0; x < kGridSide; ++x) {
                uint8_t any = 0;
                for (int dy = std::max(0, y - R); dy <= std::min(kGridSide - 1, y + R) && !any; ++dy)
                    any = row[dy * kGridSide + x];
                uint8_t& a = g.aux[y * kGridSide + x];
                a = static_cast<uint8_t>(any ? (a | kAuxNearWall) : (a & ~kAuxNearWall));
            }
        }
    }

    g.annotated = true;
}

namespace {
extern std::mutex g_requestMutex;
void StopTimed();
}

void ShutdownWorkers()
{
    std::lock_guard<std::mutex> request(g_requestMutex);
    StopTimed();
    std::lock_guard<std::mutex> lk(g_solveMutex);
    g_pool.Stop();
}

int WorkerThreads() { return g_pool.Threads(); }

int ResolveCores(int cores)
{
    const int hw = HardwareCores();
    // Large pools amplify scheduler jitter on small, frequent batches.
    // Keep explicit choices, including serial mode. Auto reserves game time.
    if (cores <= 0) cores = std::min(8, hw - 2);
    return std::clamp(cores, 1, hw);
}

void SetCores(int cores) { g_cores.store(std::max(0, cores), std::memory_order_relaxed); }
int  GetCores()          { return g_cores.load(std::memory_order_relaxed); }

// ── Planner ──────────────────────────────────────────────────────────────────

namespace {
// Wake even when no shots exist: vanilla WASD can otherwise step from a
// safe tile into an immediately adjacent damaging tile before planning.
bool IntentGroundSoon(const Ctx& ctx)
{
    const CoreInput& in = *ctx.in;
    if (in.settings.keysCrossGround || !in.settings.safeWalk || !in.hasIntent || !ctx.g->valid || in.speed <= 0.f) return false;
    const float window = std::clamp(in.updateMs * 2.f, 150.f, 300.f);
    Vec2 p=in.player;
    for (int k=1; k*kStepMs<=window; ++k) {
        p=Advance(ctx,p,in.intent,1,false);
        if (HazardAt(*ctx.g,p,k*kStepMs)) return true;
    }
    return false;
}

// Check the actual held direction even with no projectile threats. The short,
// time-aware prefix catches a wall or known damaging ground before the normal
// no-threat fast path can hand control back. Unknown grid data is not proof of
// safety; this function deliberately does not claim otherwise.
bool IntentObstructed(const Ctx& ctx, bool* byWallOnly = nullptr)
{
    const CoreInput& in = *ctx.in;
    if (byWallOnly) *byWallOnly = false;
    if (!in.hasIntent || !ctx.g->valid || in.speed <= 0.f || OnHazard(*ctx.g, in.player)) return false;
    const float window = std::clamp(in.updateMs * 2.f, 150.f, 300.f);
    Vec2 p = in.player;
    for (int k = 1; k * kStepMs <= window; ++k) {
        const Vec2 next = Advance(ctx, p, in.intent, 1, false);
        if (in.settings.safeWalk && !in.settings.keysCrossGround) {
            const Vec2 travel = Sub(next, p);
            const int count = std::clamp(static_cast<int>(std::ceil(Len(travel) / 0.1f)), 1, 64);
            for (int j = 1; j <= count; ++j) {
                const float fraction = static_cast<float>(j) / count;
                if (HazardAt(*ctx.g, Add(p, Mul(travel, fraction)), (k - 1.f + fraction) * kStepMs)) return true;
            }
        }
        // Slower upstream progress is not a collision. Compare against the
        // free displacement on this square, including opposing belt motion.
        const float step = WalkSpeed(in, *ctx.g, p, ctx.baseStep / kStepMs) * kStepMs;
        const float expected = step + Dot(PushAt(*ctx.g, p), in.intent) * kStepMs;
        if (expected > 1e-5f && Dot(Sub(next, p), in.intent) < expected * 0.45f) { if (byWallOnly) *byWallOnly = true; return true; }
        p = next;
    }
    return false;
}

float FrameMs(const CoreInput& in);
constexpr float kMaxGapMs = 1000.f;   // rel-42: half the usual look-ahead

void InitCtx(Ctx& ctx, const CoreInput& in)
{
    ctx.exactShots = in.snap->exactShots;
    g_hitSlack = ShotSlack(*in.snap);
    // The one wall rule (EvalPlace, kWallNearPer100): setting on and no key held. An air route (breath / warmth vent)
    // always has it: QA route_tests / route_narrow ("actual FrameTarget loop reaches a vent") wedge on a corner without.
    ctx.wallRoom = (in.settings.wallRoom && !in.hasIntent) || (in.snap->air.has && in.snap->air.weight > 0.f);
    static const Grid kNoGrid{};
    ctx.in = &in;
    ctx.s = in.snap;
    ctx.g = in.grid ? in.grid : &kNoGrid;
    ctx.horizonMs = std::clamp(in.settings.horizonMs, 300.f, kMaxHorizonMs);
    SegmentSteps(ctx.horizonMs, ctx.segSteps, in.firstLegSteps);
    if (const float gap = std::min(std::max(in.gapMs, in.updateMs), kMaxGapMs); !in.snap->lateWalkOld && gap > FrameMs(in) + 0.5f * kStepMs) {   // rel-42
        ctx.lateSteps = static_cast<int>(std::ceil(gap / kStepMs - 0.01f)); ctx.lateShare = std::min(1.f, FrameMs(in) / (ctx.lateSteps * kStepMs));
    }
    ctx.horizonSteps = HorizonSteps(ctx.horizonMs);
    ctx.totalSteps = std::min(in.snap->steps, kMaxSteps);
    ctx.risk = std::clamp(in.settings.riskAversion, 0.f, 4.f);
    ctx.avoidHazard = in.settings.safeWalk;
    if (ctx.avoidHazard && ctx.g->valid && !ctx.g->hasPush && !ctx.g->hasTimedHazard &&
        Finite(in.player) && in.speed > 0.f) {
        if (OnHazard(*ctx.g,in.player))
            ctx.escape = EscapeDirection(*ctx.g,in.player);
        else if (!in.hasIntent && in.snap->reefAir == ReefAir::Off &&
                 (in.snap->projectileCount || in.snap->zoneCount ||
                  (in.settings.avoidEnemies && in.snap->enemyCount))) {
            // Only consult nearby floor geometry when a first turn could
            // take us into the boundary. Do not steer a quiet, idle player.
            const float reserve = std::clamp(100.f*in.speed,0.25f,0.45f);
            if (WallDistance(*ctx.g,in.player,true) < reserve+in.speed*200.f)   // damaging ground only
                ctx.reserve = reserve;
        }
    }
    ctx.exploreActive = in.settings.explore && ctx.g->hasVisits && !in.snap->target.has;
    ctx.crowdActive = in.settings.crowd && in.snap->crowd.has && in.snap->crowd.weight > 0.f;
    // The escorted lantern (LanternMode). Every anchorActive use below is the
    // Follow pull. Ignore and Avoid also drop the group pull while a lantern
    // is in view: the group stands in its light, so following the group is
    // following the lantern (the pull was only ever the lantern's or the
    // crowd's, never both: see EvalPlace).
    // rel-33: a followed player (Auto Follow) is the anchor whatever the crowd setting and the lantern mode say.
    const bool followed = in.snap->anchorFollow && in.snap->anchor.has && in.snap->anchor.weight > 0.f;
    const bool lantern = !followed && in.snap->anchor.has && in.snap->anchor.weight > 0.f;
    const LanternMode lanternMode = in.settings.lanternMode;
    // The crowd setting stays the switch. The sensors now offer a known
    // lantern in and out of a fight, a learned one only in a fight (BuildAnchor).
    ctx.anchorActive = followed || (in.settings.crowd && lantern && lanternMode == LanternMode::Follow);
    ctx.anchorOld = !followed && in.snap->lanternRuleOld;
    // The tier (ComplexADFollow.h): outside the radius ranks under hits and over the target in reach. Keys held: off,
    // the soft slope alone remains, as before.
    ctx.followTier = ctx.anchorActive && !ctx.anchorOld && !in.hasIntent;
    if (lantern && lanternMode != LanternMode::Follow) ctx.crowdActive = false;
    ctx.lightAvoid = lantern && lanternMode == LanternMode::Avoid;
    ctx.lightInside = ctx.lightAvoid && Len(Sub(in.player, in.snap->anchor.pos)) < kLightAvoidTiles;
    ctx.beamWidth = in.beamWidth > 0 ? std::clamp(in.beamWidth, 4, kBeamWidth) : kBeamWidth;
    const float dense = static_cast<float>(in.snap->projectileCount) / kRangeDenseShots;
    ctx.denseFade = 1.f / (1.f + dense * dense);
    for (int i = 0; in.settings.avoidEnemies && i < in.snap->enemyCount; ++i) {
        const Enemy& e = in.snap->enemies[i];
        if (SkipSpacing(e)) continue;
        if (e.keepout <= 0.f) continue;
        const float v = Len(e.vel);
        const Vec2 r = Sub(in.player, e.pos);
        const float d = Len(r);
        const bool charging = v >= std::max(kChargeTpMs, kPursuerSpeedFrac * in.speed) && d <= kChargeNearTiles &&
                              Dot(e.vel, r) >= kChargeCos * v * d;
        const bool phase = e.dashing && d <= kDashPhaseNearTiles && (e.lunge || !e.isTarget);
        const bool running = phase && d <= kChargeNearTiles &&
                             v >= (e.lunge ? kChargeTpMs : std::max(kChargeTpMs, kPursuerSpeedFrac * in.speed));
        if (charging || running) { ctx.threatFade = 0.f; break; }
        if (phase) ctx.threatFade = std::min(ctx.threatFade, kDashPhaseFade);
    }
    ctx.pursuers = 0;
    int pressing = 0;
    for (int i = 0; in.settings.avoidEnemies && i < std::min(in.snap->enemyCount, 64); ++i) {
        const Enemy& e = in.snap->enemies[i];
        if (SkipSpacing(e)) continue;
        const float v = Len(e.vel);
        const Vec2 r = Sub(in.player, e.pos);
        const float d = Len(r);
        if (e.lunge || e.keepout > 0.f || e.shotSpeed <= 0.f || v < kPursuerMinTpMs || v > kPursuerSpeedFrac * in.speed ||
            d <= kPursuerStopTiles || Dot(e.vel, r) < kPursuerCos * v * d) continue;
        ctx.pursuers |= 1ull << i;
        if (!e.isTarget && d <= PressureRadius(e)) ++pressing;
    }
    if (pressing >= kPackPressing) ctx.threatFade *= kPackFade;
    if (in.snap->spin.has) ctx.crowdActive=false;
    ctx.denseFade *= ctx.threatFade;
    ctx.nearBoost = ctx.exactShots ? 1.f : 1.f + std::min(kNearBoostCap, dense);
    ctx.rangeWeight = std::clamp(in.snap->target.weight, 0.f, 1.f) * ctx.denseFade;
    ctx.reachWeight = std::clamp(in.snap->target.weight, 0.f, 1.f) * ctx.threatFade;
    if (in.snap->lowHpFadeOn && in.maxHp > 0.f && in.hp > 0.f) {
        const float frac = in.hp / in.maxHp;
        if (frac < kLowHpFrac) {
            const float m = std::max(kLowHpRangeMin, (frac - kLowHpFloor) / (kLowHpFrac - kLowHpFloor));
            ctx.rangeWeight *= m;
            ctx.reachWeight *= m;
        }
    }
    // Weight 0: the sensors turned the pull off (a target that cannot be hurt,
    // with an escort to stand by).
    ctx.rangeActive = !in.snap->spin.has && in.snap->target.has && in.snap->target.weight > 0.f &&
        (in.settings.rangeMode == RangeMode::Always ||
         (in.settings.rangeMode == RangeMode::Idle && !in.hasIntent));
    ctx.reachTier = ctx.rangeActive && kReachTier > 0.f && !in.hasIntent && !in.snap->reachTierOff && in.snap->target.maxRange > 0.f && in.snap->weaponReachResolved;
    if (ctx.anchorActive) {
        const Snapshot& sn = *in.snap;
        // The dense fade stays whole-screen: a near-shot count (5 tiles, 40
        // shots) left the full pull on in recorded Moonlight frames and the
        // plan threaded 0.01-0.16 tiles to the centre (moonlight_tests 4).
        // The escort's widest edge keeps half a tile inside the 3.5 light.
        const float r = sn.anchor.radius;
        ctx.centrePull = ctx.denseFade;
        // Every position inside the support radius is equally good.
        ctx.escortRadius = std::max(r, kEscortFollowOuter);
        if (sn.anchorFollow) ctx.escortRadius = Follow::Radius(r);
        else if (!ctx.anchorOld) ctx.escortRadius = sn.lanternStand;   // rel-64: 0.5 (was the healing reach itself, 2.0)
        ctx.tierRadius = !sn.anchorFollow && !ctx.anchorOld ? std::max(sn.lanternTier, sn.lanternStand) : ctx.escortRadius;
        ctx.healRadius = !sn.anchorFollow && !ctx.anchorOld && ctx.tierRadius < Follow::kLanternHealTiles ? Follow::kLanternHealTiles : 1e9f;
        // No aim ahead of the anchor under the new rule (anchor.vel is zero there, and not read).
        ctx.anchorAim = ctx.anchorOld ? Add(sn.anchor.pos, Mul(sn.anchor.vel, kAnchorAimMs)) : sn.anchor.pos;
        ctx.anchorUrgency = 1.f + std::min(g_anchorOutMs.load(std::memory_order_relaxed) / kAnchorUrgencyMs, kAnchorUrgencyMax - 1.f);
    }
    ctx.keyStep = {};
    if (in.hasIntent && in.speed > 0.f && Finite(in.intent) && LenSq(in.intent) > 0.25f)
        ctx.keyStep = Mul(Normalize(in.intent),
                          in.speed * std::max(1.f, in.keySpeedScale) * std::clamp(in.updateMs, 1.f, 50.f));
    if (in.keyAssert) ctx.keyStep = {};   // R9 KeyAssert: the step is undone after the game applies it
    // KeyCommand takes the step back where it is free. Hedge only where it
    // cannot: a wall or ground behind the player against the keys, or belts.
    if (LenSq(ctx.keyStep) > 0.f && in.grid && in.grid->valid && !in.grid->hasPush) {
        const Vec2 back = StepMove(*in.grid, in.player, Mul(ctx.keyStep, -1.f), in.settings.safeWalk);
        if (Finite(back) && LenSq(Sub(Sub(in.player, back), ctx.keyStep)) <= 1e-6f &&
            LenSq(Sub(StepMove(*in.grid, back, ctx.keyStep, false), in.player)) <= 1e-6f)
            ctx.keyStep = {};
    }
    // `in.speed` already includes the square the player stands on; the mover
    // rescales per square, so it needs plain-ground speed.
    ctx.baseStep = UnitSpeed(in, *ctx.g) * kStepMs;
    ctx.sinkStep = in.steadySpeed > 0.f && SinkAt(*ctx.g, in.player) ? in.speed * kStepMs : 0.f;
    ctx.maxStep = std::max(in.speed * kStepMs, ctx.baseStep * std::max(1.f, ctx.g->maxSpeedMul));

    // The air deadline (see kAirEmptyMs). Needs a speed and an HP to price it.
    const Goal& air = in.snap->air;
    if (air.has && air.weight > 0.f && in.speed > 0.f && in.maxHp > 0.f &&
        in.snap->reefAir != ReefAir::Reserve) {
        const float w = std::clamp(air.weight, 0.f, 1.f);
        ctx.airDeadline = true;
        ctx.airLeftMs = (1.f - w) * kAirEmptyMs;
        ctx.airMsPerTile = kAirDetour / in.speed;
        ctx.airHurtPerMs = kAirHurtFracPerMs * in.maxHp;
        {
            const float hp = in.hp > 0.f ? in.hp : in.maxHp;
            ctx.airRunPerMs = std::max(kAirRunFloorPerMs, kHitFracCost * ctx.airHurtPerMs / hp +
                              (hp <= kHitLowLine * in.maxHp ? kHitLowCost * kAirHurtFracPerMs : 0.f));
        }
        float fracHere = 0.f;
        AirDeadline(ctx, in.player, &fracHere);
        const float urgency = std::max(std::clamp((w - kAirUrgentLo) / (kAirUrgentHi - kAirUrgentLo), 0.f, 1.f),
                                       std::clamp(fracHere / 0.25f, 0.f, 1.f));
        ctx.softMul = 1.f - (1.f - kAirSoftFloor) * urgency;
    }

    // Sitters in a passage on the held line (see kSitTpMs). Also found with
    // avoidance off, where the point-blank guard leaves them out.
    if (in.hasIntent && in.settings.respectIntent && ctx.g->valid && in.speed > 0.f) {
        const Vec2 u = Normalize(in.intent);
        const Vec2 side{ -u.y, u.x };
        const float ahead = in.speed * kIntentHandBackMs;
        for (int i = 0; i < std::min(in.snap->enemyCount, 64); ++i) {
            const Enemy& e = in.snap->enemies[i];
            if (SkipSpacing(e)) continue;
            const float r = EstimatedRadius(e) ? e.contact : std::max(e.keepout, e.contact);
            if (r <= 0.f || e.dashing || LenSq(e.vel) > kSitTpMs * kSitTpMs) continue;
            const Vec2 rel = Sub(e.pos, in.player);
            const float along = Dot(rel, u);
            // On the line within the hand-back look-ahead, or the player already in it.
            const bool inside = LenSq(rel) < r * r;
            if (!inside && (along < 0.f || along > ahead + r || std::fabs(Dot(rel, side)) >= r)) continue;
            bool closed[2] = { false, false };
            for (int k = 0; k < 2; ++k) {
                const Vec2 dir = Mul(side, k ? -1.f : 1.f);
                for (float t = 0.f; t <= r + kPassGapTiles + 1e-3f && !closed[k]; t += 0.25f) {
                    const Vec2 q = Add(e.pos, Mul(dir, t));
                    const uint8_t fl = (*ctx.g)(static_cast<int>(std::floor(q.x)), static_cast<int>(std::floor(q.y)));
                    closed[k] = Wallish(fl) || (ctx.avoidHazard && (fl & kTileDamaging));
                }
            }
            if (closed[0] && closed[1]) ctx.sitters |= 1ull << i;
        }
    }
}

int SumEvaluated()
{
    int n = 0;
    for (Work& w : g_work) { n += w.evaluated; w.evaluated = 0; }
    return n;
}
} // namespace

namespace {
float FrameMs(const CoreInput& in)
{
    return std::clamp(in.updateMs, 1.f, 50.f);
}

bool CredibleOrigin(const CoreInput& in, Vec2 previous, bool havePrevious)
{
    if (!havePrevious || !in.hasIntent || !in.grid || !Finite(in.player) || !Finite(previous)) return false;
    const Grid& g = *in.grid;
    const float speed = WalkSpeed(in, g, previous, UnitSpeed(in, g));
    const float reach = (speed + Len(PushAt(g, previous))) * FrameMs(in);
    const Vec2 observed = Sub(in.player, previous);
    const float distance = Len(observed);
    if (distance <= 1.5f * reach + 0.05f) return true;

    // Missing SPD can cap a replacement below a key step the game has
    // already taken. Recover only a short, unobstructed walk at the
    // measured key speed. This never increases the commanded speed.
    // A natural step can be one game clock interval behind the call to Solve.
    // Restore the origin only, never the prior interval's movement allowance.
    const bool priorDuration = in.previousKey.updateMs >= 1.f && in.previousKey.updateMs <= 50.f &&
                               in.previousKey.updateMs > in.updateMs + 5.f;
    if (!((in.keySpeedScale > 1.f || (in.keySpeedScale == 1.f && priorDuration)) &&
          in.speed > 0.f && in.updateMs >= 1.f &&
          in.updateMs <= 50.f && distance <= .5f) || !Finite(in.intent) ||
        std::fabs(LenSq(in.intent) - 1.f) > 1e-3f ||
        !std::isfinite(speed) || std::fabs(speed - in.speed) > 1e-6f ||
        !g.valid || g.hasPush || g.hasTimedHazard || !in.snap || in.snap->kogboldBarrage ||
        in.snap->reefAir != ReefAir::Off || (in.snap->air.has && in.settings.seekAir) ||
        !Standable(g, previous, true) || !Standable(g, in.player, true) ||
        SinkAt(g, previous) || SinkAt(g, in.player)) return false;
    const float fast = in.speed * in.keySpeedScale;
    const float travel = fast * in.updateMs;
    if (!(fast <= .04f && travel <= .5f)) return false;
    const float tolerance = std::min(.05f, 7.f * fast);
    const bool one = in.keySpeedScale > 1.f && std::fabs(distance - travel) <= tolerance;
    const float along = Dot(observed, in.intent);
    const float cross = observed.x*in.intent.y - observed.y*in.intent.x;
    if (!(one && along > 0.f && std::fabs(cross) <= .003f)) {
        if (std::fabs(distance - std::round(distance/fast)*fast) > .00035f) return false;
        const auto& prior = in.previousKey;
        const float threshold = .994522f * distance; // six degrees
        const bool current = along >= threshold;
        const bool last = std::fabs(prior.speed-fast) <= 1e-6f &&
            std::fabs(LenSq(prior.dir)-1.f) <= 1e-3f && Dot(observed,prior.dir) >= threshold;
        if (!current && !last) return false;
        // One stationary update followed by two updates' worth of walking.
        // Reuse the origin only. Never add the missing time to the dodge.
        const bool delayed = priorDuration && prior.idleMs == 0.f && current && last &&
            std::fabs(distance - fast*prior.updateMs) <= fast*2.f &&
            std::fabs(cross) <= .003f;
        const bool accumulated = in.keySpeedScale > 1.f && current && last &&
            prior.idleMs >= 1.f && prior.idleMs <= 50.f &&
            std::fabs(distance - travel - fast*prior.idleMs) <= tolerance;
        if (!one && !delayed && !accumulated) return false;
    }
    const Vec2 expected = Mul(in.intent, travel);
    return LenSq(Sub(StepMove(g, previous, expected, true), Add(previous,expected))) < 1e-8f &&
           LenSq(Sub(StepMove(g, previous, observed, true), in.player)) < 1e-8f;
}

// Test the actual time spent in each crossed cell. A corner can clip a vent
// between two clear samples, or a stationary cell can heat up mid-frame.
bool HotSegment(const Grid& g, Vec2 a, Vec2 b, float t0, float t1)
{
    const Vec2 d = Sub(b, a);
    int x = int(std::floor(a.x)), y = int(std::floor(a.y));
    const int sx = d.x < 0 ? -1 : 1, sy = d.y < 0 ? -1 : 1;
    float enter = 0.f;
    for (;;) {
        const int i = g.Index(x, y);
        const float tx = d.x ? (x + (sx > 0) - a.x) / d.x : 2.f;
        const float ty = d.y ? (y + (sy > 0) - a.y) / d.y : 2.f;
        const float leave = std::min({1.f, tx, ty});
        if (i >= 0 && (leave > enter || enter == 0.f)) {
            if (g.flags[i] & kTileDamaging) return true;
            if (g.hasTimedHazard && g.hazOnMs[i] <= t0 + (t1-t0)*leave &&
                g.hazOffMs[i] > t0 + (t1-t0)*enter) return true;
        }
        // The game's next diagonal step can differ slightly from our estimate.
        // At an almost simultaneous x/y crossing the point-only walk below
        // skips one or both side cells, despite a tiny position or timing
        // difference entering them. Buffer only a narrow 0.01-tile corner
        // neighbourhood; this is an uncertainty margin, not a hitbox claim.
        if (d.x != 0.f && d.y != 0.f) {
            const float first = std::min(tx, ty), last = std::max(tx, ty);
            const float len = Len(d);
            if (first > 1e-6f && first <= 1.f &&
                (last-first)*len <= 0.01f && last <= 1.f + 0.01f/len) {
                const float begin = t0 + (t1-t0)*std::clamp(first,0.f,1.f);
                const float end = t0 + (t1-t0)*std::clamp(last,0.f,1.f);
                const auto hot = [&](int cx, int cy) {
                    const int j = g.Index(cx,cy);
                    return j >= 0 && ((g.flags[j] & kTileDamaging) ||
                        (g.hasTimedHazard && g.hazOnMs[j] <= end && g.hazOffMs[j] > begin));
                };
                if (hot(x+sx,y) || hot(x,y+sy)) return true;
            }
        }
        if (leave >= 1.f) return OnHazard(g, b) || HazardAt(g, b, t1);
        if (tx <= ty) x += sx;
        if (ty <= tx) y += sy;
        enter = leave;
    }
}

// Distance to the first known, walkable, non-damaging square along an
// unobstructed cardinal ray. Do not infer an exit through a wall or fog.
GroundExit NearbyExit(const Grid& g, Vec2 p)
{
    GroundExit best;
    for (Vec2 u : { Vec2{1,0}, Vec2{-1,0}, Vec2{0,1}, Vec2{0,-1} }) {
        const float a = u.x ? p.x : p.y;
        const float part = a - std::floor(a);
        const float edge = (u.x+u.y > 0.f) ? 1.f-part : part;
        for (int i = 0; i < 4 && edge+i < best.distance; ++i) {
            const Vec2 q = Add(p, Mul(u, edge+i+0.05f));
            if (!Standable(g, q, false)) break;
            if (!OnHazard(g, q)) { best = {u, edge+i}; break; }
        }
    }
    return best;
}

// A known hit on every heading must not disable floor protection. Only
// accept a subset of the same modeled contacts and no earlier first hit.
bool NoNewContact(const Node& n, const Node& base, float depthDelta, int steps)
{
    // Trade at most one frame of floor cost against increased depth
    // inside a keep-out we already overlap, never against another hit.
    const float slack = std::clamp(depthDelta,0.f,kHazardPerStep*steps);
    if (n.hitCount > base.hitCount || n.firstHitMs < base.firstHitMs ||
        n.soonDamage > base.soonDamage || n.c.hits > base.c.hits + slack + 1e-4f ||
        (n.zoneHit & ~base.zoneHit) ||
        (n.enemyHit & ~base.enemyHit) || (n.proxyBodyHit & ~base.proxyBodyHit)) return false;
    for (size_t i=0; i<std::size(n.hitBits); ++i)
        if (n.hitBits[i] & ~base.hitBits[i]) return false;
    return true;
}

// The hit bits include HitSlack(). A correction can cross the
// unpadded box of an ordinary shot already charged inside that slack.
// Compare each 25 ms piece, clipping the last one to the actual update.
bool PreservesShotBoxes(const Snapshot& snap, Vec2 start, Vec2 target, Vec2 q, float dt)
{
    if (!(dt > 0.f) || !std::isfinite(dt)) return false;
    for (int i = 0; i < snap.projectileCount; ++i) {
        const Projectile& shot = snap.projectiles[i];
        if (shot.harmless) continue;
        const int end = std::min({2, shot.lastStep, snap.steps});
        for (int k = std::max(0, shot.firstStep); k < end && k*kStepMs < dt; ++k) {
            const float span = std::min(kStepMs, dt-k*kStepMs);
            const Vec2 a = snap.shotPos[k][i];
            const Vec2 b = Add(a,Mul(Sub(snap.shotPos[k+1][i],a),span/kStepMs));
            const auto crosses = [&](Vec2 dest) {
                const Vec2 delta = Sub(dest,start);
                const Vec2 u = Sub(a,Add(start,Mul(delta,k*kStepMs/dt)));
                const Vec2 v = Sub(b,Add(start,Mul(delta,(k*kStepMs+span)/dt)));
                if (shot.beam) {
                    const Beam::Shape shape(Mul(shot.beamDir,shot.beamLen));
                    return shape.SweepSq(Mul(u,-1.f),Mul(v,-1.f)) <= shot.truthHalf*shot.truthHalf;
                }
                return MinChebOnSegment(u.x,u.y,v.x,v.y) <= shot.truthHalf;
            };
            if (crosses(q) && !crosses(target)) return false;
        }
    }
    return true;
}

bool PreservesBodies(const Snapshot& snap, Vec2 player, Vec2 target, Vec2 q, float dt)
{
    // A lead estimate can include a radius the actual move never enters.
    // Check the unextended moving radius over the command interval too.
    for (int i=0; i<snap.enemyCount; ++i) {
        const Enemy& e = snap.enemies[i];
        if (SkipSpacing(e)) continue;
        if (e.contact <= 0.f && e.keepout <= 0.f) continue;
        const Vec2 rel = Sub(player,e.pos);
        const Vec2 center = Add(e.pos,Mul(e.vel,dt));
        const float before = PointSegDist({},rel,Sub(target,center));
        const float after = PointSegDist({},rel,Sub(q,center));
        if (after < std::min(e.contact,before) ||
            (!EstimatedRadius(e) && before >= e.keepout && after < e.keepout)) return false;
    }
    return true;
}

// For a corner outside two perpendicular edges there may be no clear
// cardinal ray. Check a short diagonal too, without cutting through a wall.
GroundExit EscapeDirection(const Grid& g, Vec2 p)
{
    GroundExit best = NearbyExit(g,p);
    if (LenSq(best.dir) > 0.f) return best;
    for (float x : {-1.f,1.f}) for (float y : {-1.f,1.f}) {
        const Vec2 u = {x*0.70710678f,y*0.70710678f};
        for (int i=1; i<=40 && 0.1f*i < best.distance; ++i) {
            const Vec2 q = Add(p,Mul(u,0.1f*i));
            if (!Standable(g,q,false)) break;
            const Vec2 last = Sub(q,Mul(u,0.1f));
            if (!Standable(g,{last.x,q.y},false) || !Standable(g,{q.x,last.y},false)) break;
            if (!OnHazard(g,q)) { best = {u,0.1f*i}; break; }
        }
    }
    return best;
}

// All corrections are made within a single game update. Test both
// intermediate slides too, including where the two edges meet.
bool ClearStep(const Grid& g, Vec2 a, Vec2 b, bool safe)
{
    if (!Standable(g,b,safe) || (safe && HotSegment(g,a,b,0,0))) return false;
    const Vec2 d = Sub(b,a);
    const int count = std::clamp(int(std::ceil(Len(d)*10.f)),1,32);
    for (int i=1; i<count; ++i)
        if (!Standable(g,Add(a,Mul(d,float(i)/count)),safe)) return false;
    if (std::floor(a.x)!=std::floor(b.x) && std::floor(a.y)!=std::floor(b.y))
        return Standable(g,{a.x,b.y},safe) && Standable(g,{b.x,a.y},safe);
    return true;
}

// Preserve the game's completed step. A replacement is measured from
// origin but the progress test is always relative to the actual player.
// With an identified exit, veto a regressing command even on lock contention.
// A veto only keeps the observed position, it cannot issue a new step.
Vec2 GuardEscape(const CoreInput& in, Vec2 origin, Vec2 target, float travel, float dt)
{
    const Grid& g = *in.grid;
    if (!OnHazard(g,target) || !(travel > 0.f) || !std::isfinite(travel) ||
        !std::isfinite(dt)) return target;
    if (!OnHazard(g,in.player))
        return Standable(g,in.player,true) ? in.player : target;
    const GroundExit exit = EscapeDirection(g,in.player);
    if (LenSq(exit.dir) == 0.f) return target;
    const auto progress = [&](Vec2 q) { return Dot(Sub(q,in.player),exit.dir); };
    const auto improves = [&](Vec2 q) {
        return !OnHazard(g,q) || EscapeDirection(g,q).distance <= exit.distance+1e-4f;
    };
    const bool exposed = !PreservesShotBoxes(*in.snap,in.player,in.player,target,dt);
    if (!exposed && progress(target)>1e-5f && improves(target)) return target;
    const Vec2 fallback = !exposed && progress(target)>=-1e-5f && improves(target) ? target : in.player;
    const int steps = dt > kStepMs ? 2 : 1;
    if (in.snap->steps < steps) return fallback;
    std::unique_lock<std::mutex> lock(g_solveMutex,std::try_to_lock);
    if (!lock) return fallback;
    Ctx ctx{};
    InitCtx(ctx,in);
    auto& bp = Phase();
    bp.Build(*in.snap,in.player);
    ctx.bp = &bp;
    GatherCandidates(ctx,g_work[0],in.player,Len(Sub(origin,in.player))+travel,0,steps);
    const auto evaluate = [&](Vec2 end, float& depth) {
        Node n = MakeRoot(ctx);
        EvalStep(n,ctx,g_work[0],in.player,end,0,steps,1.f,1.f,&depth);
        return n;
    };
    float baseDepth = 0.f;
    const Node base = evaluate(target,baseDepth);
    Vec2 best = fallback;
    // Try short and oblique returns when the direct step is blocked.
    // Retain a checked tangent when staying would add an immediate hit.
    float gain = -1e-5f;
    bool checked = false;
    const auto consider = [&](Vec2 q) {
        const float d = progress(q);
        if (d < -1e-5f || (checked && d <= gain+1e-5f) ||
            !ClearStep(g,in.player,q,false) || !improves(q)) return;
        float depth = 0.f;
        const Node n = evaluate(q,depth);
        if (!NoNewContact(n,base,depth-baseDepth,steps) ||
            (in.settings.avoidEnemies && !PreservesBodies(*in.snap,in.player,target,q,dt)) ||
            !PreservesShotBoxes(*in.snap,in.player,target,q,dt) ||
            (exposed && !PreservesShotBoxes(*in.snap,in.player,in.player,q,dt))) return;
        checked = true;
        best = q;
        gain = d;
    };
    consider(fallback);
    const float remaining = travel+progress(origin);
    if (remaining <= 1e-5f) return best;
    const Vec2 side{-exit.dir.y,exit.dir.x};
    for (float scale : {1.f,0.5f,0.25f}) {
        if (progress(origin)+scale*travel <= gain+1e-5f) break;
        consider(Add(origin,Mul(exit.dir,scale*travel)));
        for (int k=1; k<=4; ++k) {
            const Vec2 u = HeadingDir(k);
            const float forward = k==4 ? 0.f : u.x;
            if (checked && progress(origin)+forward*scale*travel <= gain+1e-5f) break;
            for (float sign : {-1.f,1.f})
                consider(Add(origin,Mul(Add(Mul(exit.dir,forward),Mul(side,sign*u.y)),scale*travel)));
        }
    }
    return best;
}



struct EdgeWindow {
    const CoreInput& in;
    const Grid& g;
    float unit, ms;
    Vec2 appliedKeys{};

    bool unsafe(Vec2 start, Vec2 keys, float stride) const
    {
        Vec2 p = start;
        for (float t = 0; t < ms; t += stride) {
            const float dt = std::min(stride, ms-t);
            const Vec2 walk = Mul(keys, WalkSpeed(in, g, p, unit) * dt);
            const Vec2 push = Mul(PushAt(g, p), dt);
            const Vec2 walked = StepMove(g, p, walk, false);
            const Vec2 next = StepMove(g, walked, push, false);
            if (HotSegment(g, p, next, t, t+dt)) return true;
            // Also protect the intermediate position if the game applies
            // input and conveyor motion as separate collision steps.
            if (LenSq(push) > 0.f && LenSq(walk) > 0.f &&
                (HotSegment(g, p, walked, t, t+dt) || HotSegment(g, walked, next, t, t+dt)))
                return true;
            p = next;
        }
        return false;
    }
    bool unsafe(Vec2 p) const
    {
        const Vec2 keys = in.hasIntent ? in.intent : Vec2{};
        if (unsafe(p, keys, ms)) return true;
        if (LenSq(appliedKeys) > 0.f && unsafe(p, appliedKeys, ms)) return true;
        // Check the single long game update AND shorter ticks across a seam.
        if ((g.hasPush || g.hasSpeedMods || g.hasTimedHazard || in.steadySpeed > 0.f) &&
            unsafe(p, keys, kStepMs)) return true;
        return in.hasIntent && LenSq(PushAt(g,p)) > 0.f && unsafe(p, {}, ms);
    }
};
// Space left to the nearest known static damaging square (walls do not count: R11k release 5). Avoid
// interpreting an unstreamed cell as an imminent trap.
float BoundaryRoom(const Grid& g, Vec2 p)
{
    const int x = int(std::floor(p.x)), y = int(std::floor(p.y));
    float d2 = 1.f;
    for (int j=y-1; j<=y+1; ++j) for (int i=x-1; i<=x+1; ++i) {
        const uint8_t f = g(i,j);
        if (!(f & kTileKnown) || !(f & kTileDamaging)) continue;
        const float dx = p.x-std::clamp(p.x,float(i),float(i+1));
        const float dy = p.y-std::clamp(p.y,float(j),float(j+1));
        d2 = std::min(d2,dx*dx+dy*dy);
    }
    return std::sqrt(d2);
}

// A dodge can end on the last sliver of safe ground, or be clipped to
// zero before the next wave. Check the space left for the following turn
// even with all keys up. Never wake an idle, stale or cancelled solve.
Vec2 GuardBoundary(const CoreInput& in, const CoreOutput& out, Vec2 origin, Vec2 target,
                   float travel, float dt, const EdgeWindow& window)
{
    const Grid& g = *in.grid;
    const Snapshot& s = *in.snap;
    const bool dodge = out.decision == Decision::Dodge || out.decision == Decision::Unavoidable;
    const bool held = out.decision == Decision::Hold && out.best.valid && !in.hasIntent;
    if ((!dodge && !held && out.decision != Decision::Reposition) ||
        (!out.move && !out.best.valid) || out.stats.stale || out.holdAtOrigin ||
        !std::isfinite(travel) || !(travel > 0.f) || !std::isfinite(dt) ||
        !Standable(g,in.player,true) || !Standable(g,origin,true) || !Standable(g,target,true))
        return target;

    const float reserve = std::clamp(100.f*travel/dt,0.25f,0.45f);
    const float room = BoundaryRoom(g,target);
    if (room >= reserve) return target;
    const float here = BoundaryRoom(g,in.player);
    if (room > here+1e-4f) return target;  // already getting out
    // Avoid steering a quiet player away from a wall. A validated hold
    // can still be a trap when the current firing lane closes shortly.
    const bool inwardNeeded = room < here-1e-4f;
    const bool imminent = out.best.valid && out.best.firstHitMs <= 200.f;
    if (!inwardNeeded && !imminent && !s.projectileCount && !s.zoneCount && (!in.settings.avoidEnemies || !s.enemyCount))
        return target;

    const int steps = dt>kStepMs ? 2 : 1;
    const int end = std::min(s.steps,steps+4);  // another 100 ms to turn
    if (s.steps < steps) return target;
    std::unique_lock<std::mutex> lock(g_solveMutex,std::try_to_lock);
    if (!lock) return target;
    Ctx ctx{};
    InitCtx(ctx,in);
    auto& bp = Phase();
    bp.Build(s,in.player);
    ctx.bp = &bp;
    Work& w = g_work[0];
    GatherCandidates(ctx,w,in.player,Len(Sub(origin,in.player))+travel+4.f*ctx.maxStep,0,end);
    struct Check { Node n{}; float depth=0.f; };
    const auto assess = [&](Vec2 q) {
        Check a{MakeRoot(ctx)};
        EvalStep(a.n,ctx,w,in.player,q,0,steps,1.f,1.f,&a.depth);
        return a;
    };
    const Check base = assess(target);
    // Compare against the committed path when available. A reconstruction
    // with just a logged heading can only compare against staying at target.
    const auto continuation = [&](Check a, Vec2 p, Vec2 dir, bool original) {
        for (int k=steps; k<end; ++k) {
            Vec2 q = p;
            if (original) {
                if (out.best.pathCount>k+1)
                    q = StepMove(g,p,Sub(out.best.path[k+1],out.best.path[k]),true);
            } else {
                q = Advance(ctx,p,dir,1,true);
                if (!ClearStep(g,p,q,true) || BoundaryRoom(g,q)+1e-4f < std::min(reserve,BoundaryRoom(g,p))) {
                    a.n.hitCount = INT_MAX;
                    break;
                }
            }
            EvalStep(a.n,ctx,w,p,q,k,1,1.f,1.f,&a.depth);
            p = q;
        }
        return a;
    };
    const Check ahead = continuation(base,target,{},true);
    const bool clipped = dodge && IsMoving(out.dir) &&
        LenSq(Sub(target,Add(origin,Mul(out.dir,travel)))) > 1e-6f;
    if (!inwardNeeded && !imminent && !clipped && ahead.n.hitCount==0 &&
        !(ahead.n.c.enemy>0.f && room<travel)) return target;

    // If the held walk outran the correction budget, a room requirement
    // based on its endpoint may be unreachable. Preserve the starting
    // clearance and score only the reserve needed for another turn.
    const bool veto = out.intentPlan.valid && out.intentPlan.hitCount;
    const bool bounded = in.hasIntent && in.hasSafeAnchor && veto &&
        in.keySpeedScale > 1.f && !clipped && !imminent && !ahead.n.hitCount &&
        LenSq(Sub(in.player,origin)) > travel*travel + 1e-6f;
    const float required = std::min(reserve,bounded ? std::min(here,BoundaryRoom(g,origin)) : here);
    Vec2 best = target;
    const bool stuck = LenSq(Sub(target,in.player)) < 1e-8f && ahead.n.hitCount > 0;
    int bestHits = ahead.n.hitCount;
    float bestRoom = room, bestChange = 1e9f;
    const auto consider = [&](Vec2 q) {
        const float available = BoundaryRoom(g,q);
        const float space = bounded ? std::min(reserve,available) : available;
        const float change = stuck ? -LenSq(Sub(q,target)) : LenSq(Sub(q,target));
        if ((!stuck && space <= room+1e-4f) || space+1e-4f < required ||
            (bestHits == 0 && space+1e-4f < bestRoom) ||
            !ClearStep(g,origin,q,true) || !ClearStep(g,in.player,q,true) ||
            (in.hasIntent && window.unsafe(q))) return;
        const Check a = assess(q);
        if (a.n.hitCount>bestHits || (a.n.hitCount==bestHits &&
                (space+1e-4f<bestRoom || (space<=bestRoom+1e-4f && change>=bestChange))) ||
            !NoNewContact(a.n,base.n,a.depth-base.depth,steps) ||
            (in.settings.avoidEnemies && !PreservesBodies(s,in.player,target,q,dt)) ||
            !PreservesShotBoxes(s,in.player,target,q,dt)) return;
        // Test a turn now, coasting to a stop, or continuing clear of the
        // boundary. Do not choose a clean first step into a closing lane.
        const Vec2 dir = Normalize(Sub(q,origin));
        for (Vec2 d : {Vec2{},dir,Vec2{-dir.y,dir.x},Vec2{dir.y,-dir.x}}) {
            const Check next = continuation(a,q,d,false);
            if (!NoNewContact(next.n,ahead.n,next.depth-ahead.depth,end)) continue;
            // If every inward lane is closed, a tangential dodge is
            // preferable to standing still only if it averts a contact.
            if (space <= room+1e-4f && next.n.hitCount >= ahead.n.hitCount) continue;
            if (next.n.hitCount > bestHits || (next.n.hitCount == bestHits &&
                (space+1e-4f < bestRoom || (space <= bestRoom+1e-4f && change >= bestChange)))) continue;
            bestHits = next.n.hitCount;
            best = q;
            bestRoom = space;
            bestChange = change;
            if (bestHits == a.n.hitCount) return;
        }
    };
    for (float fraction : {1.f,0.5f,0.25f}) {
        if (bestHits == 0 && BoundaryRoom(g,origin)+travel*fraction+1e-4f < bestRoom) break;
        for (int j=0; j<kDirCount; ++j)
            consider(Add(origin,Mul(HeadingDir(j),travel*fraction)));
    }
    // Do not undo a checked dodge by restoring the held-key position.
    if (inwardNeeded && !veto) consider(in.player);
    return best;
}


}

void RefreshAnchor(CoreInput& in, Vec2 previous, bool havePrevious)
{
    in.hasSafeAnchor = in.grid && in.grid->valid && CredibleOrigin(in, previous, havePrevious) &&
                       Standable(*in.grid, previous, true);
    if (in.hasSafeAnchor) in.safeAnchor = previous;
}

// The command actually sent for `target`. With keys held and the planner in
// control, the game's input handler calls the same MoveTo after ours and adds
// one key step (1669 R5 frames: 1.02 key steps along the key, 0.00 across;
// 32 of 33 unregistered hits with keys held). Send the target one key step
// short, so the game's own step lands the player on the plan. Not when that
// step would be cut by a wall or ground, nor on belts: there the plain target
// is sent and the planner's key-shift hit test still covers it.
Vec2 KeyCommand(const CoreInput& in, const CoreOutput& out, Vec2 target)
{
    if (!in.hasIntent || out.decision == Decision::Intent || !in.grid || !in.grid->valid ||
        in.grid->hasPush || !(in.speed > 0.f) || !Finite(target) || !Finite(in.intent) || LenSq(in.intent) < .25f)
        return target;
    const Grid& g = *in.grid;
    const Vec2 ks = Mul(Normalize(in.intent), in.speed * std::max(1.f, in.keySpeedScale) * FrameMs(in));
    const Vec2 back = StepMove(g, target, Mul(ks, -1.f), in.settings.safeWalk);
    if (!Finite(back) || LenSq(Sub(Sub(target, back), ks)) > 1e-6f) return target;
    const Vec2 fwd = StepMove(g, back, ks, false);
    if (LenSq(Sub(fwd, target)) > 1e-6f) return target;
    return back;
}

namespace { FrameDiag g_frameDiag; }
FrameDiag LastFrameDiag() { return g_frameDiag; }
// rel-30: StepMove's own tests again, to say which one refused (diagnostic; called only when the target is the start).
static uint8_t StepWhy(const Grid& g, Vec2 from, Vec2 delta, bool avoidHazard)
{
    const bool whole = avoidHazard && g.groundRule;
    uint8_t w = 0;
    const Vec2 full = Add(from, delta);
    if (!Standable(g, full, avoidHazard)) w |= 1;
    else if (whole && GroundRule::Crosses(g, from, full)) w |= 2;
    if (delta.x != 0.f) { const Vec2 xs{ from.x + delta.x, from.y }; if (!Standable(g, xs, avoidHazard)) w |= 4; else if (whole && GroundRule::Crosses(g, from, xs)) w |= 8; }
    if (delta.y != 0.f) { const Vec2 ys{ from.x, from.y + delta.y }; if (!Standable(g, ys, avoidHazard)) w |= 16; else if (whole && GroundRule::Crosses(g, from, ys)) w |= 32; }
    if (LenSq(Sub(StepMove(g, from, delta, avoidHazard), from)) <= 1e-10f) w |= 128;
    return w;
}
Vec2 FrameTarget(const CoreInput& in, const CoreOutput& out, Vec2 previous, bool havePrevious, bool* redirected)
{
    if (redirected) *redirected = false;
    g_frameDiag = FrameDiag{};
    if (in.settings.keysCrossGround && in.hasIntent && out.decision == Decision::Intent) return in.player;
    if (!in.grid || !in.snap || !(in.speed > 0.f) || !Finite(in.player)) { g_frameDiag.branch = 1; return in.player; }
    const Grid& g = *in.grid;
    const bool replace = CredibleOrigin(in, previous, havePrevious);
    const Vec2 origin = replace ? previous : in.player;
    g_frameDiag.replace = replace; g_frameDiag.noMove = !out.move;
    const float dt = FrameMs(in);
    const float unit = UnitSpeed(in, g);
    const float travel = WalkSpeed(in, g, origin, unit) * dt;
    // Only replacing an already-taken step discards the game's belt push.
    // With keys up the observed position already contains this displacement.
    const Vec2 drift = replace ? Mul(PushAt(g, origin), dt) : Vec2{};
    const bool avoid = in.settings.safeWalk && !OnHazard(g, origin);
    Vec2 target = in.player;
    bool cornerMove = false;
    if (out.move && out.cornerLine && avoid && g.cornerCross && LenSq(drift) == 0.f) {
        // R11k: straight to the point just short of the corner, then across it; every position is inside a safe square.
        Vec2 corner;
        if (GroundRule::CornerStep(g, origin, Mul(out.dir, travel), corner, nullptr, true) && Standable(g, corner, true)) { g_frameDiag.branch = 2; return corner; }
        g_frameDiag.branch = 3;
        return Standable(g, origin, true) ? origin : in.player;
    }
    if (out.move) {
        const Vec2 delta = Mul(out.dir, travel);
        if (LenSq(drift) > 0.f) {
            const Vec2 walk = StepMove(g, origin, delta, avoid);
            target = StepMove(g, walk, drift, false);
        } else {
            target = FrameMove(g, in.player, origin, delta, avoid, out.holdAtOrigin);
            Vec2 corner;   // R11k: lining up on, or stepping across, a corner between two damaging squares
            cornerMove = avoid && g.groundRule && !out.holdAtOrigin && GroundRule::CornerStep(g, origin, delta, corner, nullptr, g.keysOwnWalls) &&
                         LenSq(Sub(corner, target)) < 1e-12f;
        }
        // rel-30 (diagnostic): a direction was chosen and the target is where the player stands: which test refused the step
        if (LenSq(delta) > 0.f && LenSq(Sub(target, in.player)) <= 1e-10f)
            g_frameDiag.step = static_cast<uint8_t>(StepWhy(g, origin, delta, avoid) |
                (out.holdAtOrigin && avoid && g.valid && !OnHazard(g, origin) && Standable(g, origin, true) ? 64 : 0));
    }
    const auto guarded = [&](Vec2 q) {
        if (redirected) *redirected = LenSq(Sub(q,target)) > 1e-8f;
        return q;
    };
    // R11k: a corner hop is issued exactly as StepMove placed it. The edge guards below keep a margin from
    // damaging squares and would move it; the hop's own conditions (no keys held, no belt) are in the grid.
    if (cornerMove) { g_frameDiag.branch = 4; return target; }
    if (in.settings.safeWalk && g.valid && !g.hasPush && !g.hasTimedHazard &&
        !out.stats.stale && Finite(target) && OnHazard(g, origin) &&
        (out.move || (out.decision == Decision::HazardEscape && out.best.valid))) {
        g_frameDiag.branch = 5;
        return guarded(GuardEscape(in, origin, target, travel, dt));
    }
    if (!avoid || !g.valid || !Finite(target)) { g_frameDiag.branch = 6; return target; }
    const bool forced = LenSq(PushAt(g,target)) > 0.f || LenSq(drift) > 0.f;
    if (!in.hasIntent && !forced && !g.hasTimedHazard && g.hasPush) { g_frameDiag.branch = 7; return target; }
    const bool quiet = !in.snap->projectileCount && !in.snap->zoneCount;
    const bool veto = out.intentPlan.valid && out.intentPlan.hitCount;
    const bool advance = quiet && !veto && in.hasIntent && (out.holdAtOrigin || out.decision == Decision::Hold);
    EdgeWindow window{in, g, unit, std::clamp(2.f * in.updateMs, 50.f, 100.f)};
    // A one-update key transition can disagree with the step just applied.
    // Cover both for this update only; subtract the belt before inferring keys.
    if (replace) {
        const Vec2 walk = Sub(Sub(in.player, origin), drift);
        if (LenSq(walk) > 0.25f * travel * travel && Dot(Normalize(walk), in.intent) < 0.95f)
            window.appliedKeys = Normalize(walk);
    }
    if (!advance && !HotSegment(g, origin, target, 0, 0) && !window.unsafe(target)) {
        if (!g.hasPush && !g.hasTimedHazard) {
            g_frameDiag.branch = 8;
            const Vec2 kept = GuardBoundary(in,out,origin,target,travel,dt,window);
            if (LenSq(Sub(kept,target)) > 1e-8f) g_frameDiag.branch = 12;   // recorded: the step off the floor's edge, not the plan's heading
            return guarded(kept);
        }
        g_frameDiag.branch = 9;
        return target;
    }
    // Do not route an emergency move into a shot just to improve floor clearance.
    const bool threats = !quiet || (in.settings.avoidEnemies && in.snap->enemyCount);
    std::unique_lock<std::mutex> lock(g_solveMutex, std::defer_lock);
    Ctx ctx{};
    if (threats) {
        // A timed-out background search can still hold this mutex. Do not
        // turn its deadline into an unbounded wait in the edge guard.
        if (!lock.try_lock()) {
            // Preserve an already judged dodge when the edge refinement
            // cannot run. A busy worker must not undo a real-hit veto.
            if (out.move && out.best.valid && veto &&
                Standable(g,target,true) && !HotSegment(g,origin,target,0,dt)) { g_frameDiag.branch = 10; return target; }
            g_frameDiag.branch = 11;
            return in.player;
        }
        InitCtx(ctx, in);
        auto& bp = Phase();
        bp.Build(*in.snap, in.player);
        ctx.bp = &bp;
        GatherCandidates(ctx, g_work[0], origin, travel + Len(drift), 0, std::min(2, in.snap->steps));
    }
    const Vec2 center = StepMove(g, origin, drift, false);
    const Vec2 prefer = advance ? Add(center, Mul(in.intent, travel)) : target;
    // A hit-free correction always wins. If every option is already
    // exposed to the same contact, keep a separate fallback with a full
    // buffer against the next held input. A partial buffer cannot win here.
    const int edgeSteps = dt > kStepMs ? 2 : 1;
    const bool compareEdge = threats && out.move && in.hasIntent && !advance &&
        !g.hasPush && !g.hasTimedHazard && in.snap->steps >= edgeSteps &&
        Standable(g,target,true) && window.unsafe(target);
    float edgeDepth = 0.f;
    Node edgeBase{};
    if (compareEdge) {
        edgeBase = MakeRoot(ctx);
        EvalStep(edgeBase,ctx,g_work[0],origin,target,0,edgeSteps,1.f,1.f,&edgeDepth);
    }
    Vec2 fallback = target;
    float fallbackDist = 1e9f;
    Vec2 best = target;
    float bestDist = 1e9f;
    float bestMs = 0.f;
    const auto consider = [&](Vec2 d) {
        const Vec2 c = Add(center, d);
        const float dist = LenSq(Sub(c, prefer));
        if ((bestMs == window.ms && dist >= bestDist) || !Standable(g, c, true) ||
            HotSegment(g, origin, c, 0, 0)) return;
        // Already too close for a full buffer? Buy as much time as one legal
        // step allows rather than repeating the unsafe hold or jumping back.
        EdgeWindow probe = window;
        while (probe.unsafe(c)) {
            probe.ms -= 5.f;
            if (probe.ms < bestMs || probe.ms <= 0.f) return;
        }
        if (probe.ms == bestMs && dist >= bestDist) return;
        if (threats) {
            Node n = MakeRoot(ctx);
            const int steps = std::min(in.snap->steps, dt > kStepMs ? 2 : 1);
            if (steps <= 0) return;
            float depth = 0.f;
            EvalStep(n, ctx, g_work[0], origin, c, 0, steps, 1.f, 1.f, &depth);
            if (n.hitCount || n.c.hits > 0.f) {
                if (compareEdge && probe.ms == window.ms && dist < fallbackDist &&
                    NoNewContact(n,edgeBase,depth-edgeDepth,steps) &&
                    (!in.settings.avoidEnemies || PreservesBodies(*in.snap,origin,target,c,dt)) &&
                    PreservesShotBoxes(*in.snap,origin,target,c,dt)) {
                    fallback = c;
                    fallbackDist = dist;
                }
                return;
            }
        }
        bestMs = probe.ms;
        bestDist = dist;
        best = c;
    };
    // Limit every correction to one frame of walking. Try the requested
    // displacement and its wall slides before searching for a way to back off.
    const Vec2 requested = Sub(prefer, center);
    if (LenSq(requested) <= travel * travel + 1e-6f) {
        consider(requested);
        consider({requested.x, 0.f});
        consider({0.f, requested.y});
    }
    consider({});
    if (bestMs < window.ms || bestDist > 1e-8f) {
        for (int j = 0; j < kDirCount; ++j) {
            const Vec2 d = Mul(HeadingDir(j), travel);
            consider(d);
            consider(Mul(d, 0.5f));
        }
    }
    g_frameDiag.branch = bestMs > 0.f ? 12 : 13;
    return bestMs > 0.f ? best : guarded(fallback);
}


void Evaluate(const CoreInput& in, const Vec2 dirs[kSegments], Plan& out)
{
    out = Plan{};
    if (!in.snap) return;
    std::lock_guard<std::mutex> lk(g_solveMutex);
    Ctx ctx{};
    InitCtx(ctx, in);
    BroadPhase& bp = Phase();
    bp.Build(*in.snap, in.player);
    ctx.bp = &bp;
    PrepareRetreat(ctx);
    const Node n = RunFixed(ctx, g_work[0], dirs);
    ToPlan(n, ctx, out);
    SumEvaluated();
}

// rel-30: diagnostics only (see ComplexADCore.h). Same context and broad phase as a solve of this input; the per-worker
// counter is put back so the next solve's "evaluated" is its own.
bool DiagAlternatives(const CoreInput& source, Vec2 away, bool haveAway, Vec2 toward, bool haveToward, AltPlan out[3])
{
    for (int i = 0; i < 3; ++i) out[i] = AltPlan{};
    if (!source.snap || !source.grid || !(source.speed > 0.f) || !Finite(source.player)) return false;
    CoreInput in = source;
    in.deadline = {};   // as Core::Evaluate: three whole simulations, no time limit
    std::unique_lock<std::mutex> lk(g_solveMutex, std::try_to_lock);
    if (!lk) return false;
    const int evaluated = g_work[0].evaluated;
    Ctx ctx{};
    InitCtx(ctx, in);
    BroadPhase& bp = Phase();
    bp.Build(*in.snap, in.player);
    ctx.bp = &bp;
    PrepareRetreat(ctx);
    const Vec2 heading[3] = { Vec2{}, haveAway ? Normalize(away) : Vec2{}, haveToward ? Normalize(toward) : Vec2{} };
    const bool have[3] = { true, haveAway && Finite(heading[1]), haveToward && Finite(heading[2]) };
    for (int i = 0; i < 3; ++i) {
        if (!have[i]) continue;
        Vec2 dirs[kSegments];
        for (int k = 0; k < kSegments; ++k) dirs[k] = heading[i];
        const Node n = RunFixed(ctx, g_work[0], dirs);
        out[i].valid = true; out[i].hits = n.hitCount; out[i].firstHitMs = n.firstHitMs; out[i].minMargin = n.minMargin;
        out[i].cost = n.c; out[i].cost.total = Total(n.c);
    }
    g_work[0].evaluated = evaluated;
    return true;
}

namespace {
struct AccountSolve {
    const CoreInput& in;
    CoreOutput& out;
    ~AccountSolve()
    {
        // rel-30: SumEvaluated() empties the per-worker counters, so the "+=" taken mid-solve (the re-ranking blocks) were
        // overwritten here and such updates read "evaluated":0. The host's beam rule reads this number (ComplexAD.cpp,
        // AdaptBeam runs when it is > 0), so it is left exactly as it was; the true total goes to evaluatedAll.
        const int rest = SumEvaluated();
        out.evaluatedAll = out.evaluated + rest;
        out.evaluated = rest;
        out.stats.workers = g_pool.Threads();
        out.stats.waitUs = g_pool.TakeWaitUs();
        out.budgetLimited = Expired(in);
    }
};
bool FastKeyContext(const Ctx& ctx, CoreInput& input, Ctx& fast)
{
    const CoreInput& in = *ctx.in;
    if (!in.hasIntent || !(in.keySpeedScale > 1.f && in.speed > 0.f &&
          in.speed * in.keySpeedScale <= .04f)) return false;
    input = in;
    input.speed *= in.keySpeedScale;
    input.keySpeedScale = 1.f;
    input.steadySpeed = 0.f;
    InitCtx(fast, input);
    fast.bp = ctx.bp;
    fast.retreat = ctx.retreat;
    return true;
}

// Check for an immediate close-range threat even when general avoidance is off.
bool PointBlankOnLine(const Ctx& ctx, float trustMs)
{
    const CoreInput& in = *ctx.in;
    if (in.settings.avoidEnemies || in.speed <= 0.f) return false;
    const Vec2 u = Normalize(in.intent);
    for (int i = 0; i < ctx.s->enemyCount; ++i) {
        const Enemy& e = ctx.s->enemies[i];
        if (e.pointBlankCost <= 0.f || (i < 64 && (ctx.sitters & (1ull << i)))) continue;
        for (float t = 0.f; t <= trustMs; t += 2.f * kStepMs) {
            const Vec2 p = Add(in.player, Mul(u, in.speed * t));
            const Vec2 c = Add(e.pos, Mul(e.vel, std::min(t, kEnemyLeadCapMs)));
            const float hard = kPointBlankHardTiles + e.pointBlankPad;
            if (LenSq(Sub(p, c)) < hard * hard) return true;
        }
    }
    return false;
}

// What stops the held key is a wall only (IntentObstructed): set by EarlyChoice, read by CheckIntent in the same solve.
thread_local bool t_intentWallOnly = false;

// The corner the held keys lead across: a diagonal key takes that diagonal; one key takes the single corner ahead of
// it that links on. The sides may be damaging ground, walls or objects (not FullOccupy). Never against the key.
bool KeyCorner(const Ctx& ctx, Vec2& take)
{
    const CoreInput& in = *ctx.in;
    const Grid& g = *ctx.g;
    if (!in.hasIntent || !ctx.avoidHazard || !g.cornerCross || OnHazard(g, in.player)) return false;
    const auto link = [&](Vec2 diag) {
        Vec2 corner;
        // A probe long enough to reach across from anywhere in the square: this asks whether the corner exists, not how far
        // this frame gets. (Release 4's 0.001 probe said no exactly when the player stood lined up on the corner.)
        if (!GroundRule::CornerStep(g, in.player, Mul(diag, 2.f), corner, nullptr, true)) return false;
        const float kx = diag.x > 0.f ? std::floor(in.player.x) + 1.f : std::floor(in.player.x);
        const float ky = diag.y > 0.f ? std::floor(in.player.y) + 1.f : std::floor(in.player.y);
        const float e = GroundRule::kCornerEps;
        return Standable(g, { kx - diag.x * e, ky - diag.y * e }, true) && Standable(g, { kx + diag.x * e, ky + diag.y * e }, true);
    };
    int found = 0;
    if (std::fabs(in.intent.x) > 0.38f && std::fabs(in.intent.y) > 0.38f) {
        const Vec2 diag{ in.intent.x > 0.f ? 1.f : -1.f, in.intent.y > 0.f ? 1.f : -1.f };
        if (link(diag)) { take = diag; found = 1; }
    } else {
        const bool alongX = std::fabs(in.intent.x) >= std::fabs(in.intent.y);
        const float ahead = alongX ? (in.intent.x > 0.f ? 1.f : -1.f) : (in.intent.y > 0.f ? 1.f : -1.f);
        for (float side : { -1.f, 1.f }) {
            const Vec2 diag = alongX ? Vec2{ ahead, side } : Vec2{ side, ahead };
            if (Dot(Normalize(diag), in.intent) > 0.f && link(diag)) { take = diag; ++found; }
        }
    }
    return found == 1;
}

bool CheckIntent(const Ctx& ctx, Work& work, bool groundAhead, bool obstructed, CoreOutput& out)
{
    const CoreInput& in = *ctx.in;
    Vec2 dirs[kSegments];
    std::fill_n(dirs, kSegments, in.intent);
    // Walking the keys adds no second step: the keys are the movement.
    work.keyFree = true;
    const Node intentNode = RunFixed(ctx, work, dirs, true);
    work.keyFree = false;
    ToPlan(intentNode, ctx, out.intentPlan);
    // R11k release 5: a wall in the way of the keys is not a reason to take them (the game slides the player along it,
    // as with the bot off); the hit, floor and point-blank tests below still decide. Damaging ground ahead still is.
    const bool wallOnly = obstructed && t_intentWallOnly && ctx.g->keysOwnWalls;
    if (!in.settings.respectIntent || (obstructed && !wallOnly) || groundAhead ||
        (in.settings.safeWalk && !in.settings.keysCrossGround && OnHazard(*ctx.g, in.player))) return false;
    // A refill needs to keep control when held input heads away from the vent.
    if (ctx.s->reefAir == ReefAir::Refill && ctx.airDeadline) {
        const Vec2 toVent = Sub(ctx.s->air.pos, in.player);
        const float d = Len(toVent);
        if (!(d > ctx.s->air.radius && Dot(in.intent, toVent) >= 0.5f*d)) return false;
    }
    const float floorTrust = std::clamp(in.updateMs * 2.f, 150.f, 300.f);
    if (ctx.avoidHazard && !in.settings.keysCrossGround && intentNode.firstGroundMs <= floorTrust) return false;
    // The whole scored line and its continuation are checked, including weak,
    // late and stationary threats, but only a hit inside the trust window
    // takes the keys away (see kIntentTrustMs). A straight 2 s continuation
    // that only meets a bullet 1.5 s out is not what the player will walk:
    // the next update re-plans, and the window still leaves ~6 tiles of lead.
    // Keys that were overridden come back only after the longer hand-back
    // window, so the decision cannot flicker at the boundary.
    const float trustMs = in.prevOverride ? kIntentHandBackMs : kIntentTrustMs;
    const auto blocks = [&](const Node& n) { return n.hitCount && n.firstHitMs <= trustMs; };
    if (blocks(intentNode)) return false;
    // rel-51: the line above walks on over damaging ground (that is how it finds the time to it), but with Safe walk on the
    // keys stop at its edge. Judge the walk that will happen as well: a blast on the last safe tile was read as clean.
    if (ctx.avoidHazard && !in.settings.keysCrossGround && !ctx.s->keyLineOld && intentNode.firstGroundMs < 1e8f) {
        work.keyFree = true;
        const Node stopped = RunFixed(ctx, work, dirs, false);
        work.keyFree = false;
        if (blocks(stopped)) {
            ToPlan(stopped, ctx, out.intentPlan);
            return false;
        }
    }
    if (PointBlankOnLine(ctx, trustMs)) return false;
    if (ctx.s->ownBoxCount && OwnBox::WalksOnto(*ctx.s, out.intentPlan.path, out.intentPlan.pathCount, trustMs)) return false;   // rel-67: walked round, not onto
    if ((ctx.s->shooterCount || ctx.s->spin.has) && Spacing::HeadingIn(*ctx.s,in.player,
        Add(in.player,Mul(Normalize(in.intent),std::max(1.f,in.keySpeedScale)*in.speed*Spacing::guardMs)))) return false;
    if (in.keySpeedScale > 1.f) {
        CoreInput input;
        Ctx fast{};
        if (FastKeyContext(ctx, input, fast)) {
            work.keyFree = true;
            const Node keyed = RunFixed(fast, work, dirs, true);
            work.keyFree = false;
            if (blocks(keyed) || (ctx.avoidHazard && !in.settings.keysCrossGround && keyed.firstGroundMs <= floorTrust)) {
                ToPlan(keyed, fast, out.intentPlan);
                return false;
            }
        }
    }
    // R11k release 5: the keys lead across a corner and shots are about: line up and cross when that line is hit-free
    // by the same test the keys just passed; otherwise the keys keep the player as above.
    if (Vec2 take; !(ctx.s->air.has && ctx.s->air.weight > 0.f) && KeyCorner(ctx, take)) {
        Vec2 diag[kSegments];
        std::fill_n(diag, kSegments, Normalize(take));
        const Node across = RunFixed(ctx, work, diag, false);
        if (!blocks(across) && !(ctx.avoidHazard && across.firstGroundMs <= floorTrust)) {
            ToPlan(across, ctx, out.best);
            out.earliestThreatMs = across.firstHitMs;
            out.decision = Decision::Reposition;
            out.move = true;
            out.cornerLine = true;
            out.dir = Normalize(take);
            return true;
        }
    }
    out.best = out.intentPlan;
    out.earliestThreatMs = intentNode.firstHitMs;
    out.decision = Decision::Intent;
    out.stats.intentOnly = true;
    return true;
}

void Finish(const Ctx& ctx, const Node& best, const ReachPlan* bestSteps, CoreOutput& out)
{
    const CoreInput& in = *ctx.in;
    const Snapshot& snap = *ctx.s;
    const bool onHazard = OnHazard(*ctx.g, in.player);
    const bool airGoal = snap.air.has && snap.air.weight > 0.f;
    ToPlan(best, ctx, out.best, bestSteps ? bestSteps->step : nullptr);
    out.earliestThreatMs = best.firstHitMs;

    // A reach path or an orbit turns inside its segments: the move is its
    // mean over the time until the next plan.
    if (bestSteps) {
        const int n = std::clamp(static_cast<int>(std::lround((in.updateMs > 0.f ? in.updateMs : 50.f) / kStepMs)), 1, std::min(8, bestSteps->steps));
        Vec2 sum{};
        for (int k = 0; k < n; ++k) sum = Add(sum, bestSteps->step[k]);
        out.dir = Mul(sum, 1.f / static_cast<float>(n));
    } else {
        out.dir = best.dir[0];
    }
    if (onHazard && LenSq(ctx.escape.dir)>0.f)
        out.dir = ReturnHeading(ctx,out.dir);
    const bool moving = IsMoving(out.dir);
    // Holding still while WASD is pressed still needs a command: the game
    // already moved the player this update and that step has to be undone.
    out.move = moving || in.hasIntent;
    if (!moving && in.hasIntent && in.hasSafeAnchor && snap.reefAir == ReefAir::Refill &&
        ctx.avoidHazard && !onHazard && !IntentGroundSoon(ctx) && best.hitCount == 0 &&
        snap.projectileCount == 0 && snap.zoneCount == 0 &&
        Len(Sub(in.safeAnchor, snap.air.pos)) <= snap.air.radius &&
        Standable(*ctx.g, in.safeAnchor, true)) {
        out.holdAtOrigin = true;
        out.decision = Decision::Breathe;
        return;
    }
    if (onHazard)                                   out.decision = Decision::HazardEscape;
    else if (best.hitCount > 0 && best.firstHitMs <= ctx.horizonMs)
                                                    out.decision = Decision::Unavoidable;
    else if (!moving)                               out.decision = Decision::Hold;
    else if (best.c.nearMiss + best.c.lane + best.c.enemy > 0.5f || snap.projectileCount > 0)
                                                    out.decision = Decision::Dodge;
    else if (airGoal && best.c.goal > 0.5f)         out.decision = Decision::Breathe;
    else                                            out.decision = Decision::Reposition;
}

// Publish once, only after terminal checks. The consumer can use this
// snapshot while an optional refinement is still running.
struct Progress {
    std::atomic<SearchStage> stage{ SearchStage::Start };
    std::atomic<bool> checked{ false };
    CoreOutput plan;
};

struct ThreadSample {
    uint64_t cycles = 0, cpu100ns = 0;
    static ThreadSample Read()
    {
        ThreadSample s;
#ifdef _WIN32
        FILETIME start, end, kernel, user;
        if (GetThreadTimes(GetCurrentThread(), &start, &end, &kernel, &user)) {
            const auto ticks = [](FILETIME v) { return (uint64_t(v.dwHighDateTime) << 32) | v.dwLowDateTime; };
            s.cpu100ns = ticks(kernel) + ticks(user);
        }
        QueryThreadCycleTime(GetCurrentThread(), &s.cycles);
#endif
        return s;
    }
    void Finish(SolveStats& out) const
    {
        const auto end = Read();
        if (cpu100ns && end.cpu100ns >= cpu100ns) out.plannerCpuUs = static_cast<int>((end.cpu100ns - cpu100ns) / 10);
        if (cycles && end.cycles >= cycles) out.plannerCycles = end.cycles - cycles;
    }
};

// Check quiet movement and floor boundaries without creating a job or
// touching shared search scratch. Returns true only for a complete decision.
struct Situation {
    bool onHazard = false, airGoal = false, groundAhead = false;
    bool obstructed = false, quietNudge = false, anyThreat = false;
};

bool EarlyChoice(const Ctx& ctx, CoreOutput& out, Situation& scene)
{
    auto& [onHazard, airGoal, manualGroundAhead, intentObstructed, quietNudge, anyThreat] = scene;
    const CoreInput& in = *ctx.in;
    const Snapshot& snap = *ctx.s;
    onHazard = OnHazard(*ctx.g, in.player);
    bool harmful = false;
    for (int i = 0; in.settings.avoidEnemies && i < snap.enemyCount && !harmful; ++i) {
        const Enemy& e = snap.enemies[i];
        if (SkipSpacing(e)) continue;
        harmful = e.shotSpeed > 0.f || e.keepout > 0.f || e.contact > 0.f || e.caution > 0.f;
    }
    bool pointBlankNear = false;
    if (!in.settings.avoidEnemies) for (int i = 0; i < snap.enemyCount && !pointBlankNear; ++i) {
        const Enemy& e = snap.enemies[i];
        const float r = std::max(kPointBlankTiles, SpawnHitOn(snap) ? SpawnHitTiles(e) : 0.f) + e.pointBlankPad + 1.f;
        pointBlankNear = e.pointBlankCost > 0.f && LenSq(Sub(e.pos, in.player)) < r * r;
    }
    anyThreat = snap.projectileCount > 0 || snap.zoneCount > 0 || pointBlankNear || snap.shooterCount || snap.ownBoxCount || snap.spin.has ||
                           (in.settings.avoidEnemies && harmful) || GroundAhead(ctx);
    airGoal = snap.air.has && snap.air.weight > 0.f;
    manualGroundAhead = IntentGroundSoon(ctx);
    if (!manualGroundAhead && in.hasIntent && in.keySpeedScale > 1.f &&
        ctx.avoidHazard && ctx.g->valid) {
        CoreInput input;
        Ctx fast{};
        if (FastKeyContext(ctx, input, fast)) manualGroundAhead = IntentGroundSoon(fast);
    }
    // A safe anchor should not force a hold when a forward nudge exists.
    // This is only a short candidate check; the full planner still judges it.

    if (manualGroundAhead && in.hasSafeAnchor && !anyThreat && !ctx.rangeActive && !onHazard && !airGoal && !ctx.crowdActive && !ctx.anchorActive && !ctx.lightInside) {
        for (int i = 0; i < kDirCount && !quietNudge; ++i) {
            const Vec2 dir = HeadingDir(i);
            if (Dot(dir, in.intent) <= 0.05f) continue;
            Vec2 p = in.safeAnchor;
            bool clear = true;
            for (int k = 1; k <= 16; ++k) {
                const Vec2 next = Advance(ctx, p, dir, 1, false);
                if (HazardAt(*ctx.g, Mul(Add(p, next), 0.5f), (k - 0.5f) * kStepMs) || HazardAt(*ctx.g, next, k * kStepMs)) { clear = false; break; }
                p = next;
            }
            quietNudge = clear && Dot(Sub(p, in.safeAnchor), in.intent) > 0.05f;
        }
    }
    out.relevantShots = snap.projectileCount;
    t_intentWallOnly = false;
    if (Vec2 take; !anyThreat && !airGoal && KeyCorner(ctx, take)) {
        out.decision = Decision::Reposition;
        out.move = true;
        out.cornerLine = true;
        out.dir = Normalize(take);
        return true;
    }
    if (manualGroundAhead && !quietNudge && in.hasSafeAnchor && !anyThreat && !ctx.rangeActive && !onHazard && !airGoal && !ctx.crowdActive && !ctx.anchorActive && !ctx.lightInside) {
        out.decision = Decision::Hold;
        out.move = true;
        out.holdAtOrigin = true;
        return true;
    }
    bool wallOnly = false;
    intentObstructed = IntentObstructed(ctx, &wallOnly);
    t_intentWallOnly = wallOnly;
    if (intentObstructed && wallOnly && ctx.g->keysOwnWalls && in.hasIntent && !anyThreat && !manualGroundAhead && !ctx.rangeActive &&
        !onHazard && !airGoal && !ctx.crowdActive && !ctx.anchorActive && !ctx.lightInside) {
        out.decision = Decision::Intent;
        return true;
    }
    if (!anyThreat && !manualGroundAhead && !intentObstructed && !ctx.rangeActive && !onHazard && !airGoal && !ctx.crowdActive && !ctx.anchorActive && !ctx.lightInside) {
        out.decision = in.hasIntent ? Decision::Intent : Decision::Idle;
        return true;
    }
    if (in.speed <= 0.f) {
        out.decision = Decision::Hold;
        return true;
    }
    return false;
}

#include "ComplexADReefRoute.inl"

// Evaluate replacement routes from the same checked origin the client uses.
// Keep specialized floor, belt, air and barrage handling on its own path.
void UseDispatchOrigin(CoreInput& in, Ctx& ctx, Situation& scene, const Plan& manual,
                       RetreatField& retreat)
{
    if (!in.grid || !in.hasSafeAnchor || !in.hasIntent || !in.settings.respectIntent ||
        !manual.valid || !manual.hitCount || !ctx.avoidHazard || ctx.g->hasPush ||
        ctx.g->hasTimedHazard || ctx.s->kogboldBarrage || scene.airGoal ||
        scene.onHazard || scene.groundAhead || scene.obstructed ||
        !CredibleOrigin(in, in.safeAnchor, true) || !Standable(*ctx.g, in.safeAnchor, true)) return;
    const auto bp = ctx.bp;
    in.speed = WalkSpeed(in, *ctx.g, in.safeAnchor, UnitSpeed(in, *ctx.g));
    in.player = in.safeAnchor;
    ctx = {};
    InitCtx(ctx, in);
    ctx.bp = bp;
    PrepareRetreat(ctx, retreat);
}

namespace Commit {
uint64_t g_seq = 0, g_lastSeq = 0;   // SolveFull generations; last one that chose here
float g_lastCost = 0.f;              // score of the plan chosen at g_lastSeq
float g_noise = 0.f;                 // EMA of |score drift| of the committed plan
bool  g_lastPlain = false;           // last choice was plain per-leg headings (replayable as the warm slot)
int   g_kept = 0, g_switched = 0;    // diagnostics
// rel-13: how long the key-ward first step (see "reconnect" in SolveFull) has been sent in this run of bot control,
// and for which key. The step is planned for commandSteps * kStepMs and then the route turns to the escape.
float g_keyStepMs = 0.f;
Vec2  g_keyStepKey{};
}

#ifndef NO_PLAN_COMMIT
static bool CommitToWarm(const CoreInput& in, const Node& best, const Node* keep)
{
    using namespace Commit;
    const bool continued = g_lastSeq != 0 && g_lastSeq + 1 == g_seq;
    if (kCommitOff > 0.f || !keep || !in.hasPrevPlan || !continued || !g_lastPlain) return false;
    // The warm slot replays exactly the plan chosen last update: its drift is pure noise.
    const bool keysChanged = in.hasIntent != (LenSq(in.previousKey.dir) > 1e-6f) ||
        (in.hasIntent && Dot(in.intent, Normalize(in.previousKey.dir)) < 0.99f);
    // A key change moves the kept plan's intent cost: that jump is a new goal, not
    // noise. The kept plan is re-scored with the new keys here, so a route that suits
    // them still wins by beating it; a key change no longer drops commitment
    // (live: keys held raised the flip rate from 11-20 % to 23-28 %).
    const float drift = std::abs(Rest(keep->c) - g_lastCost);   // rel-33: without the follow tier's levels (they change as the anchor moves)
    if (!keysChanged && std::isfinite(drift)) g_noise = g_noise > 0.f ? 0.8f * g_noise + 0.2f * drift : drift;
    if (keep->ignoreHazard != best.ignoreHazard) return false;
    // Only under fire: in calm routing a switch cannot walk into anything, and goal progress
    // (vents, lantern, loot) must stay free to win (route suite: FrameTarget loop reaches a vent).
    if (std::min(best.minMargin, keep->minMargin) >= 1.5f && best.hitCount == 0 && keep->hitCount == 0) return false;
    bool same = true;
    for (int i = 0; i < kSegments; ++i) same = same && LenSq(Sub(keep->dir[i], best.dir[i])) < 1e-8f;
    if (same && keep->warmRoute == best.warmRoute) return false;
    if (keep->hitCount > best.hitCount || keep->c.hits > best.c.hits + 1e-3f ||
        keep->c.ground > best.c.ground + 1e-4f) return false;
    if (best.hitCount > 0 && keep->firstHitMs < best.firstHitMs - 1.f) return false;
    // Range tier: equal on hits (above), the plan with the aim target in reach wins outright.
    // rel-33, the follow tier (above the range tier): the plan with fewer levels outside the radius wins outright.
    if (best.c.follow + 0.5f < keep->c.follow) return false;
    if (!in.snap->reachTierOff && best.c.range + 1.f < keep->c.range) {
        // rel-40: reach does not buy a plan that passes a shot closer than the forecast's error (the slack again, beyond the
        // slack already in the margin) from one that keeps clear of it. Everything but reach still has to hold.
        const bool grazes = best.minMargin < kExactSlackTiles && keep->minMargin > best.minMargin + 1e-3f;
        if (in.snap->keepReachOld || !grazes || keep->c.follow > best.c.follow + 0.5f) return false;
        return Rest(keep->c) - keep->c.range <= Rest(best.c) - best.c.range + g_noise;
    }
    const float pad = in.snap->exactShots ? 0.f : std::max(0.f, in.settings.comfortTiles);
    if (keep->minMargin < std::min(best.minMargin, pad) - 1e-4f) return false;
    if (keep->c.follow + 0.5f < best.c.follow) return true;   // rel-33: and the kept plan when it has fewer
    return Rest(keep->c) <= Rest(best.c) + g_noise;
}

#endif

inline bool StandWins(const Node& stand, const Node& move, const Snapshot& snap)
{
    if (snap.holdR11a) return stand.c.total <= move.c.total + kHoldSlack;
    if (snap.holdOff) return false;   // no stand-still preference at all
    constexpr float eps = 0.25f;
    if (stand.c.hits > move.c.hits + 1e-3f || stand.c.range > move.c.range + eps ||
        stand.c.goal > move.c.goal + eps || stand.c.ground > move.c.ground + eps ||
        stand.c.follow > move.c.follow + eps) return false;   // rel-33: nor worse on the follow tier
    const float soft = [](const CostBreakdown& c) { return c.total - c.hits - c.range - c.goal - c.ground - c.follow; }(stand.c);
    const float softMove = move.c.total - move.c.hits - move.c.range - move.c.goal - move.c.ground - move.c.follow;
    return soft <= softMove + kHoldSlack;
}

void SolveFull(const CoreInput& source, CoreOutput& out, Progress* progress)
{
    CoreInput in = source;
    out = CoreOutput{};
    if (!in.snap) return;
    std::lock_guard<std::mutex> lk(g_solveMutex);
    // Serialize with the existing solve lock. No stale route preference
    // or steering streak may carry across a switch, even on a late worker.
    static uint8_t priorTrial=0;
    if (priorTrial!=in.trialId) {
        priorTrial=in.trialId;
        Commit::g_lastSeq=0; Commit::g_noise=Commit::g_lastCost=Commit::g_keyStepMs=0.f;
        Commit::g_keyStepKey={}; Commit::g_lastPlain=false;
    }
    ++Commit::g_seq;
    StageTimer timer{ out.stats, progress ? &progress->stage : nullptr, in };
    AccountSolve accounting{ in, out };
    Ctx ctx{};
    InitCtx(ctx, in);

    const Snapshot& snap = *in.snap;
    Situation scene;
    if (EarlyChoice(ctx, out, scene)) return;
    const auto& [onHazard, airGoal, manualGroundAhead, intentObstructed, quietNudge, anyThreat] = scene;
    timer.Next(SearchStage::BroadPhase);
    BroadPhase& bp = Phase();
    bp.Build(snap, in.player);
    ctx.bp = &bp;
    PrepareRetreat(ctx);
    timer.Next(SearchStage::Intent);
    // Safe manual input wins irrespective of alternatives. Judge the actual
    // input once, including its terminal escape, before doing a full search.
    if (in.hasIntent && CheckIntent(ctx, g_work[0], manualGroundAhead, intentObstructed, out))
        return;
    UseDispatchOrigin(in, ctx, scene, out.intentPlan, g_retreat);


    // ── Level-1 headings: the compass at full and half speed, stand, seeds ──
    Vec2 first[kFirstMax];
    int firstCount = 0;
    const auto addFirst = [&](Vec2 d) {
        const int cap = Trials::specs[Trials::Decode(in.trialId)].quarter ? kFirstMax : kFirstMax - kDirCount/2;
        if (firstCount >= cap) return;
        if (!IsMoving(d)) d = {};
        for (int i = 0; i < firstCount; ++i) if (SameDir(first[i], d)) return;
        first[firstCount++] = d;
    };
    for (int i = 0; i < kDirCount; ++i) addFirst(HeadingDir(i));
    addFirst({});
    if (in.hasIntent) addFirst(in.intent);
    // The plan being followed. Before R11f it was restarted from its first leg every update, so a turn planned
    // 200 ms ahead was still 200 ms ahead one update later and the planned turn point slid away. Retimed: it is
    // continued by the time it has already been followed plus this update, step by step (25 ms).
    const bool retime = (snap.planRetime || R11fDefaults('r')) && in.hasPrevPlan;
    Vec2 warm[kSegments]{};
    for (int i = 0; i < kSegments; ++i) warm[i] = in.hasPrevPlan ? in.prevPlan[i] : Vec2{};
    const float warmPhase = in.prevPlanPhaseMs + (in.updateMs > 0.f ? std::min(in.updateMs, 250.f) : 50.f);
    static ReachPlan warmRoute;
    bool warmSpent = false;
    if (retime) {
        warmRoute = ReachPlan{};
        int total = 0, start = 0;
        for (int i = 0; i < kSegments; ++i) total += ctx.segSteps[i];
        warmRoute.steps = total;
        for (int k = 0; k < total; ++k) warmRoute.step[k] = PlanHeadingAt(ctx, in.prevPlan, static_cast<float>(k) * kStepMs + warmPhase + 0.5f * kStepMs);
        for (int i = 0; i < kSegments; ++i) { warm[i] = warmRoute.step[start]; start += ctx.segSteps[i]; }
        std::copy_n(warm, kSegments, warmRoute.seg);
        warmRoute.has = true;
        // Only its last heading is left: nothing planned remains to keep, so it competes like any other plan.
        warmSpent = warmPhase >= static_cast<float>(total - (in.prevPlanLegs[0] > 0 ? in.prevPlanLegs : ctx.segSteps)[kSegments - 1]) * kStepMs;
    }
    if (in.hasPrevPlan) addFirst(warm[0]);
    if (ctx.rangeActive) {
        const Target& t = snap.target;
        const Vec2 toT = Sub(t.pos, in.player);
        const float d = Len(toT);
        if (d > 1e-3f) {
            const Vec2 u = Mul(toT, 1.f / d);
            addFirst(d > t.preferDist ? u : Mul(u, -1.f));
            addFirst({ -u.y, u.x });   // orbit both ways
            addFirst({ u.y, -u.x });
        }
    }
    if (airGoal) addFirst(Normalize(Sub(snap.air.pos, in.player)));
    if (snap.hole.has && LenSq(Sub(snap.hole.pos, in.player)) > 0.25f) addFirst(Normalize(Sub(snap.hole.pos, in.player)));
    if (ctx.anchorActive) {
        addFirst(Normalize(Sub(ctx.anchorAim, in.player)));
        addFirst(Mul(Normalize(Sub(ctx.anchorAim, in.player)), kHalfSpeed));   // keeping pace inside the light
        if (ctx.anchorOld && IsMoving(snap.anchor.vel)) addFirst(Normalize(snap.anchor.vel));  // walking with it (release 9 rule only)
    }
    else if (ctx.crowdActive) addFirst(Normalize(Sub(snap.crowd.pos, in.player)));
    // Out of the light: straight away from the lantern, and across its walk
    // both ways (stepping aside beats outrunning a lantern coming on).
    if (ctx.lightInside) {
        const Vec2 away = Normalize(Sub(in.player, snap.anchor.pos));
        if (IsMoving(away)) addFirst(away);
        const Vec2 walk = Normalize(snap.anchor.vel);
        if (IsMoving(walk)) { addFirst({ -walk.y, walk.x }); addFirst({ walk.y, -walk.x }); }
    }
    // Around the emitter (a spiral's centre), both ways, at full and half speed:
    // keeping pace with the arms between them is the way through a spiral.
    if (snap.hasEmitter) {
        const Vec2 r = Sub(in.player, snap.emitter);
        const float d = Len(r);
        if (d > 0.5f) {
            const Vec2 t{ -r.y / d, r.x / d };
            addFirst(t); addFirst(Mul(t, -1.f));
            addFirst(Mul(t, kHalfSpeed)); addFirst(Mul(t, -kHalfSpeed));
        }
    }
    // Exact perpendicular escapes from the most imminent shot: a compass
    // heading can be up to 11 degrees off the shortest way out of a lane.
    {
        int best = -1; float bestD = 1e30f;
        for (int i = 0; i < snap.projectileCount; ++i) {
            const Projectile& pr = snap.projectiles[i];
            if (pr.beam || pr.harmless || pr.firstStep > 0 || pr.lastStep < 2) continue;
            const Vec2 q = snap.shotPos[0][i];
            const float d = Cheb(q.x - in.player.x, q.y - in.player.y);
            if (d < bestD) { bestD = d; best = i; }
        }
        if (best >= 0) {
            const Vec2 v = snap.shotHeading[0][best];
            if (LenSq(v) > 0.25f) { addFirst({ -v.y, v.x }); addFirst({ v.y, -v.x }); }
        }
    }
    // Half speed last: the compass at full speed and every seed get a slot first.
    for (int i = 0; i < kDirCount; ++i) addFirst(Mul(HeadingDir(i), kHalfSpeed));
    Trials::Extra(in.trialId,true,kDirCount,[&](int h,float v){addFirst(Mul(HeadingDir(h),v));});

    // ── Beam search ──────────────────────────────────────────────────────────
    timer.Next(SearchStage::Rollout);
    const Node root = MakeRoot(ctx);
    Vec2 rollDir{};
    bool haveBeam = false, rolloutHit = false;
    ReachPlan reach;
    Node reachNode;
    bool triedReach = false, cleanReach = false;
    const auto tryReach = [&] {
        triedReach = true;
        if (in.settings.noReach || Expired(in)) return;
        out.stats.reachTried = 1;
        // rel-66: the padded grid, then the margin-free one, then full steps in four directions (a diagonal-safe cell limits straight
        // travel to 70% of the speed). Only while no clean way is found, and all under the same deadline and the same judge.
        for (int pass = snap.shotPadOld || snap.padFirst ? 0 : 1; pass < (snap.shotPadOld ? 1 : 3) && !cleanReach; ++pass) {
            if (Expired(in)) return;
            static ReachPlan more; ReachPlan& to = reach.has ? more : reach;
            if (!FindReach(ctx, to, false, pass == 2, pass == 0) || Expired(in)) continue;
            const Node n = RunReach(ctx, g_work[0], to);
            if (&to == &more) { if (n.c.total >= reachNode.c.total) continue; reach = more; }
            reachNode = n; cleanReach = n.hitCount == 0;
            if (cleanReach) { out.stats.reachClean = 1; out.stats.reachFree = pass == 1 && snap.padFirst; out.stats.reachAxial = pass == 2; }
        }
    };
    // A progress snapshot is immutable once published. Even if the worker
    // misses its deadline during subsequent refinement, the main thread can
    // use this frame's checked continuation without waiting for that worker.
    const auto publish = [&](const Node& candidate, const ReachPlan* steps) {
        if (!progress || manualGroundAhead || progress->checked.load(std::memory_order_relaxed)) return;
        auto& plan = progress->plan;
        plan = out;
        for (const Work& w : g_work) plan.evaluated += w.evaluated;
        plan.stats.workers = g_pool.Threads();
        plan.stats.waitUs = g_pool.WaitUs();
        Finish(ctx, candidate, steps, plan);
        progress->checked.store(true, std::memory_order_release);
    };
    int beamCount = 0;
    {
        // Ranked by a rollout: the first segment, then the same heading at full
        // speed to the horizon. 100 ms alone says little — every option looks
        // alike when the danger or the goal is a second away, and the beam
        // then kept the wrong ones by tie order.
        float rollKey[kFirstMax];
        bool done[kFirstMax]{}, hits[kFirstMax]{};
        auto job = [&](int i, int w) {
            if (Expired(in)) return;
            Node& c = g_next[i];
            c = root;
            SimSegment(c, ctx, g_work[w], first[i], ctx.segSteps[0]);
            c.c.total = Total(c.c);
            Node r = c;
            const Vec2 cont = IsMoving(first[i]) ? Normalize(first[i]) : Vec2{};
            for (int sgi = 1; sgi < kSegments; ++sgi) SimSegment(r, ctx, g_work[w], cont, ctx.segSteps[sgi], /*coarse=*/true);
            rollKey[i] = Total(r.c);
            hits[i] = r.hitCount > 0;
            done[i] = true;
        };
        if (!Expired(in)) g_pool.Run(firstCount, job);
        int ready = 0;
        for (int i = 0; i < firstCount; ++i) if (done[i]) g_order[ready++] = i;
        std::sort(g_order, g_order + ready, [&](int a, int b) { return rollKey[a] < rollKey[b]; });
        beamCount = std::min(ready, ctx.beamWidth);
        for (int i = 0; i < beamCount; ++i) g_beam[i] = g_next[g_order[i]];
        if (beamCount>1 && (ctx.reserve>0.f || LenSq(ctx.escape.dir)>0.f)) {
            int turn = -1;
            for (int i=0; i<ready; ++i) {
                const int j = g_order[i];
                const Node& a = g_next[j];
                const bool opens = ctx.reserve > 0.f
                    ? BoundaryRoom(*ctx.g,a.pos) > BoundaryRoom(*ctx.g,in.player)+0.05f
                    : Dot(Sub(a.pos,in.player),ctx.escape.dir) > 0.05f;
                if (opens && (turn<0 || a.c.total < g_next[turn].c.total)) turn=j;
            }
            // Only use the last seat. Keep the leading rollout and let
            // the terminal and contact tests evaluate the complete turn.
            if (turn>=0 && std::find(g_order,g_order+beamCount,turn)==g_order+beamCount &&
                g_next[turn].hitCount <= g_beam[beamCount-1].hitCount)
                g_beam[beamCount-1] = g_next[turn];
        }
        if (ready) {
            rollDir = first[g_order[0]];
            rolloutHit = hits[g_order[0]];
        } else if (progress && Expired(in)) {
            out.stats.timedOut = true;
            return;  // the caller will use the current-frame fallback
        }
    }
    // In a dense pattern a straight rollout often loses to a time-varying
    // path. Make a verified escape available before the costly beam levels.
    // Cache the result and apply the usual selection rules at the end.
    if (progress && snap.projectileCount >= 320 && (in.hasIntent || rolloutHit) &&
        !in.settings.noReach && !Expired(in)) {
        timer.Next(SearchStage::Reach);
        tryReach();
        if (cleanReach) publish(reachNode, &reach);
    }
    int finishedChild = -1;
    for (int depth = 1; beamCount && depth < kSegments && !Expired(in); ++depth) {
        timer.Next(SearchStage::Expand);
        // Later segments matter less (they will be re-planned many times before
        // they run), so they branch on 8 headings plus fine continuations of
        // the current one instead of the full compass.
        int n = 0;
        for (int bi = 0; bi < beamCount; ++bi) {
            Vec2 opts[kOptMax];
            int optCount = 0;
            const auto addOpt = [&](Vec2 d) {
                if (optCount >= kOptMax) return;
                for (int i = 0; i < optCount; ++i) if (SameDir(opts[i], d)) return;
                opts[optCount++] = d;
            };
            for (int i = 0; i < kDirCount; i += 2) addOpt(HeadingDir(i));
            addOpt({});
            const Vec2 last = g_beam[bi].dir[depth - 1];
            if (IsMoving(last)) {
                const Vec2 lu = Normalize(last);
                constexpr float kFine = kTwoPi / static_cast<float>(kDirCount);
                const float c = std::cos(kFine), s = std::sin(kFine);
                addOpt(last);
                addOpt(lu);
                addOpt({ lu.x * c - lu.y * s, lu.x * s + lu.y * c });
                addOpt({ lu.x * c + lu.y * s, -lu.x * s + lu.y * c });
                addOpt(Mul(lu, kHalfSpeed));
            }
            Trials::Extra(in.trialId,false,kDirCount,[&](int h,float v){addOpt(Mul(HeadingDir(h),v));});
            for (int oi = 0; oi < optCount; ++oi) g_expand[n++] = Expand{ bi, opts[oi] };
        }
        bool completed[kNextMax]{};
        auto job = [&](int i, int w) {
            Node& c = g_next[i];
            if (Expired(in)) return;
            c = g_beam[g_expand[i].parent];
            SimSegment(c, ctx, g_work[w], g_expand[i].dir, ctx.segSteps[depth]);
            c.c.total = Total(c.c);
            completed[i] = true;
        };
        g_pool.Run(n, job);
        if (Expired(in)) {
            // Run has joined all claimed work. Unstarted slots still contain
            // another level's data, so only use a fully scored child. It must
            // still finish its remaining segments and terminal check below.
            for (int i = 0; i < n; ++i)
                if (completed[i] && g_next[i].firstHitMs > 300.f &&
                    (finishedChild < 0 || g_next[i].c.total < g_next[finishedChild].c.total))
                    finishedChild = i;
            break;
        }
        SortByCost(n);
        if (depth == kSegments - 1) {
            // Terminal check on the leading plans only; it can only add cost,
            // so a plan outside this set would not have won without it either
            // unless the leaders all end in a volley — then they re-sort below.
            const int keep = std::min(n, std::max(8, ctx.beamWidth * 2));
            timer.Next(SearchStage::Terminal);
            bool checked[kBeamWidth * 2]{};
            auto term = [&](int i, int w) {
                if (Expired(in)) return;
                checked[i] = true;
                Node& c = g_next[g_order[i]];
                SimTerminal(c, ctx, g_work[w]);
                c.c.total = Total(c.c);
            };
            g_pool.Run(keep, term);
            n = 0;
            for (int i = 0; i < keep; ++i) if (checked[i]) g_order[n++] = g_order[i];
            if (!n) {
                // The time limit fell between expansion and terminal work.
                finishedChild = g_order[0];
                break;
            }
            std::sort(g_order, g_order + n, [](int a, int b) { return g_next[a].c.total < g_next[b].c.total; });
            haveBeam = true;
        }
        if (haveBeam) {
            g_beam[0] = g_next[g_order[0]];
            break;  // diversity matters only if another level follows
        }
        // g_next contains distinct values, so the next beam needs no scratch copy.
        beamCount = 0;
        for (int i = 0; i < n && beamCount < ctx.beamWidth; ++i) {
            const Node& cand = g_next[g_order[i]];
            int same = 0;
            for (int j = 0; j < beamCount; ++j) same += SameDir(g_beam[j].dir[0], cand.dir[0]) ? 1 : 0;
            if (same < kMaxSameFirst) g_beam[beamCount++] = cand;
        }
    }

    // Recheck rollouts at full precision. Only a finished path plus terminal
    // assessment can be selected, including on early exit.
    timer.Next(SearchStage::Spots);
    // Keep this frame's complete, terminal-checked escape available while
    // fixed paths and route refinements are still running.
    if (haveBeam && !g_beam[0].hitCount) publish(g_beam[0],nullptr);
    constexpr int kFixedMax = kSpotSeeds + 3;
    Vec2 fixedDirs[kFixedMax][kSegments]{};
    int fixedCount = 0;
    int warmSlot = -1, standSlot = -1, spotFirst = 0, spotCount = 0, rollSlot = -1;
    if (IsMoving(rollDir)) {
        rollSlot = fixedCount;
        const Vec2 cont = Normalize(rollDir);
        fixedDirs[fixedCount][0] = rollDir;
        for (int i = 1; i < kSegments; ++i) fixedDirs[fixedCount][i] = cont;
        ++fixedCount;
    }
    if (in.hasPrevPlan) {
        warmSlot = fixedCount;
        for (int i = 0; i < kSegments; ++i) fixedDirs[fixedCount][i] = warm[i];
        ++fixedCount;
    }
    if (!Expired(in)) {
        Vec2 seeds[kSpotSeeds][kSegments];
        spotCount = BuildSpotSeeds(ctx, g_work[0], seeds);
        spotFirst = fixedCount;
        for (int k = 0; k < spotCount; ++k, ++fixedCount)
            for (int i = 0; i < kSegments; ++i) fixedDirs[fixedCount][i] = seeds[k][i];
    }
    if (!in.hasIntent && !onHazard) standSlot = fixedCount++;

    timer.Next(SearchStage::Fixed);
    static Node fixed[kFixedMax];
    bool valid[kFixedMax]{};
    auto fixedJob = [&](int i, int w) {
        if (Expired(in)) return;
        if (retime && i == warmSlot) { fixed[i] = RunReach(ctx, g_work[w], warmRoute); fixed[i].warmRoute = true; }
        else fixed[i] = RunFixed(ctx, g_work[w], fixedDirs[i]);
        valid[i] = true;
    };
    if (!Expired(in)) g_pool.Run(fixedCount, fixedJob);
    Node best;
    if (haveBeam) {
        best = g_beam[0];
    } else {
        // An incomplete beam contains prefix scores only. Prefer a checked
        // continuation of the best rollout, then a rechecked warm start.
        Vec2 dirs[kSegments]{};
        if (rollSlot >= 0 || warmSlot >= 0) {
            const int slot = rollSlot >= 0 ? rollSlot : warmSlot;
            std::copy_n(fixedDirs[slot], kSegments, dirs);
        }
        best = RunFixed(ctx, g_work[0], dirs);
        // Prioritize the original three parent checks. A fully evaluated
        // child is one more option in the same small continuation budget.
        if (best.hitCount && beamCount) {
            const auto reserve = Clock::now();
            const auto complete = [&](Node c) {
                const Vec2 keep = c.dir[c.depth-1];
                for (int j=c.depth; j<kSegments; ++j) SimSegment(c,ctx,g_work[0],keep,ctx.segSteps[j]);
                SimTerminal(c,ctx,g_work[0]);
                c.c.total = Total(c.c);
                return c;
            };
            if (g_beam[0].depth >= 2) {
                const int parents = std::min(3,beamCount);
                for (int i=0; i<parents && best.hitCount; ++i) {
                    if (Micros(reserve) >= 400) break;
                    const Node c = complete(g_beam[i]);
                    if (c.c.total < best.c.total && (c.firstHitMs > 300.f || best.firstHitMs <= 300.f)) best = c;
                }
            }
            if (finishedChild >= 0 && best.hitCount && Micros(reserve) < 400) {
                const Node c = complete(g_next[finishedChild]);
                // Never make a previously avoidable near hit or damaging floor
                // more attractive because a later part of the path is cheaper.
                if (c.c.total < best.c.total && c.c.ground <= best.c.ground &&
                    (!c.hitCount || (c.hitCount <= best.hitCount && c.firstHitMs > 300.f &&
                                     c.firstHitMs >= best.firstHitMs && c.c.hits <= best.c.hits))) {
                    // This extra choice must not disable the independent
                    // reserve that a risky parent would have triggered.
                    out.stats.keepReserve = c.hitCount && best.firstHitMs <= kIntentHandBackMs;
                    best = c;
                }
            }
        }
    }
    if (warmSlot >= 0 && valid[warmSlot] && fixed[warmSlot].c.total < best.c.total) best = fixed[warmSlot];
    if (rollSlot >= 0 && valid[rollSlot] && fixed[rollSlot].c.total < best.c.total) best = fixed[rollSlot];
    bool bestIsReach = false;
    bool wantsWay = in.hasIntent || best.hitCount > 0;
    if (!wantsWay && ctx.rangeActive && snap.target.bandHi > 0.f)
        wantsWay = Len(Sub(in.player, snap.target.pos)) > snap.target.bandHi + kReachOutOfBandTiles;
    // Keep a return route even with a target on the opposite side of the room.
    if (!wantsWay && ctx.anchorActive)
        wantsWay = Len(Sub(in.player, snap.anchor.pos)) > ctx.escortRadius ||
                   Len(Sub(in.player, ctx.anchorAim)) > ctx.escortRadius;
    if (!wantsWay && ctx.lightInside) wantsWay = true;   // a route out of the light (FindReach end cell)
    if (!wantsWay && airGoal)
        wantsWay = Len(Sub(in.player, snap.air.pos)) > snap.air.radius;
    timer.Next(SearchStage::Reach);
    if (progress && !manualGroundAhead && !progress->checked.load(std::memory_order_relaxed)) {
        Node candidate = best;
        for (int i = spotFirst; i < spotFirst + spotCount; ++i)
            if (valid[i] && fixed[i].c.total < candidate.c.total) candidate = fixed[i];
        if (standSlot >= 0 && valid[standSlot] && fixed[standSlot].c.hits <= 1e-3f &&
            StandWins(fixed[standSlot], candidate, snap)) candidate = fixed[standSlot];
        publish(candidate, nullptr);
    }
    if (wantsWay && !triedReach) tryReach();
    if ((wantsWay || Expired(in)) && cleanReach && reachNode.c.total < best.c.total) {
        best = reachNode;
        bestIsReach = true;
    }
    const ReachPlan* bestSteps = bestIsReach ? &reach : nullptr;
    // No clean plan, or a clean way the dodge and FindReach could not find:
    // the cheapest ways through whatever the shots draw, judged exactly.
    static ReachPlan flood[kFloodPlans];
    static Node floodNodes[kFloodPlans];
    int floodCount = 0;
    timer.Next(SearchStage::Flood);
    if (!Expired(in) && !in.settings.noFlood && (best.hitCount > 0 || (wantsWay && !bestIsReach))) {
      bool clean = false;
      for (int pass = snap.shotPadOld || snap.padFirst ? 0 : 1; pass < (snap.shotPadOld ? 1 : 2) && !clean && !Expired(in); ++pass) {   // rel-66: padded, then margin-free when nothing clean came out
        static ReachPlan free_[kFloodPlans]; ReachPlan* paths = bestSteps >= flood && bestSteps < flood + kFloodPlans ? free_ : flood;
        floodCount = FindFlood(ctx, paths, pass == 0);
        auto floodJob = [&](int i, int w) { floodNodes[i] = RunReach(ctx, g_work[w], paths[i]); };
        if (!Expired(in)) g_pool.Run(floodCount, floodJob);
        else floodCount = 0;
        for (int i = 0; i < floodCount; ++i) { ++out.stats.floodPaths; if (!floodNodes[i].hitCount) { clean = true; ++out.stats.floodClean; if (pass && snap.padFirst) ++out.stats.floodFree; } }
        for (int i = 0; i < floodCount; ++i)
            // A softer proximity price must not promote a route with
            // the same hit burden which takes a hit one update earlier.
            if (floodNodes[i].c.total < best.c.total &&
                !(floodNodes[i].firstHitMs <= 2.f*kStepMs &&
                  floodNodes[i].firstHitMs < best.firstHitMs &&
                  floodNodes[i].hitCount >= best.hitCount &&
                  floodNodes[i].c.hits >= best.c.hits-1e-3f)) {
                best = floodNodes[i];
                bestSteps = &paths[i];
            }
      }
    }
    for (int k = 0; k < spotCount; ++k)
        if (valid[spotFirst + k] && fixed[spotFirst + k].c.total < best.c.total) { best = fixed[spotFirst + k]; bestSteps = nullptr; }

    timer.Next(SearchStage::Finish);
    // R9 fine-grained finish: the search picks among 16 headings x {full, half}; this turns the
    // winner's first two legs continuously (to ~0.7 deg) and sets any speed. Only while a shot is
    // near the plan, never for less clearance, and only for a real gain, so calm routing is unchanged.
    if (!bestSteps && !Expired(in) && best.minMargin < 1.5f) {   // a real shot passes near the plan
        constexpr int kPolishBudget = 128;
        int checks = 0;
        const auto rot = [](Vec2 d, float a) { const float c = std::cos(a), s = std::sin(a); return Vec2{ d.x * c - d.y * s, d.x * s + d.y * c }; };
        const auto danger = [](const Node& n) { return n.c.nearMiss + n.c.lane; };
        for (float a = 0.19635f, sp = 0.25f; a > 0.011f && checks < kPolishBudget && !Expired(in); a *= 0.5f, sp *= 0.5f) {
            for (int seg = 0; seg < 2 && checks < kPolishBudget && !Expired(in); ++seg) {
                const Vec2 d = best.dir[seg]; const float m = std::sqrt(LenSq(d));
                if (m < 1e-4f) continue;
                const Vec2 cand[4] = { rot(d, a), rot(d, -a), Mul(d, std::min(1.f, m + sp) / m), m - sp > 0.05f ? Mul(d, (m - sp) / m) : Vec2{} };
                for (const Vec2& c : cand) {
                    if (checks >= kPolishBudget || Expired(in)) break;
                    Vec2 dd[kSegments]; for (int i = 0; i < kSegments; ++i) dd[i] = best.dir[i];
                    dd[seg] = c; ++checks;
                    const Node n = RunFixed(ctx, g_work[0], dd, best.ignoreHazard);
                    if (n.hitCount <= best.hitCount && n.minMargin >= best.minMargin - 1e-4f && danger(n) <= danger(best) && n.c.hits <= best.c.hits + 1e-4f &&
                        n.c.goal <= best.c.goal + 1e-4f && n.c.follow <= best.c.follow + 0.5f &&   // rel-33: never for more levels outside the follow radius
                        (n.c.follow + 0.5f < best.c.follow ||
                         Rest(n.c) < Rest(best.c) - std::max(0.01f * std::abs(Rest(best.c)), 0.02f))) best = n;
                }
            }
        }
    }

    // In an active scene, only hold the pre-input anchor if the actual stand
    // plan at that anchor is at least as safe as the best moving plan. This
    // preserves dodging when waiting would expose the player to a threat.
    if (manualGroundAhead && !quietNudge && in.hasSafeAnchor && !onHazard && !ctx.rangeActive && !airGoal &&
        !ctx.crowdActive && !ctx.anchorActive && !ctx.lightInside && Standable(*ctx.g, in.safeAnchor, true)) {
        CoreInput anchored = in;
        anchored.speed = WalkSpeed(in, *ctx.g, in.safeAnchor, ctx.baseStep / kStepMs);
        anchored.player = in.safeAnchor;
        Ctx holdCtx{}; InitCtx(holdCtx, anchored); holdCtx.bp = &bp; PrepareRetreat(holdCtx);
        Vec2 still[kSegments]{};
        const Node hold = RunFixed(holdCtx, g_work[0], still);
        const auto danger = [](const Node& n) { return n.c.hits+n.c.nearMiss+n.c.lane+n.c.enemy+n.c.ground; };
        if (hold.hitCount == 0 && hold.firstGroundMs > holdCtx.horizonMs && danger(hold) <= danger(best) + 0.01f) {
            ToPlan(hold, holdCtx, out.best);
            out.decision = Decision::Hold; out.move = true; out.holdAtOrigin = true;
            return;
        }
    }

    // Plant (R5). Good players stand on a safe spot and take one short move
    // when it stops being safe; in two reference clips they stood still
    // 23-78% of fight time, this planner 8% (Dodge moved 99% of the time).
    // Moving plans mostly won on soft comfort terms. With the planner in
    // control and threats on the floor, a stand-still plan that is hit-free
    // over the whole horizon and whose TOTAL cost is within g_plantSlack of
    // the best plan is taken, so goals (range, lantern, escort, a new target)
    // still win when standing would give them up. Once standing, the
    // allowance doubles so it does not flicker. Not on a budget-limited solve.
    if (!in.hasIntent && snap.projectileCount > 0 && !onHazard && !airGoal && g_plantSlack > 0.f &&
        !ctx.rangeActive && !ctx.crowdActive && !ctx.anchorActive && !ctx.lightInside &&
        !out.budgetLimited && !Expired(in)) {
        Vec2 still[kSegments]{};
        const Node hold = RunFixed(ctx, g_work[0], still);
        const bool standing = in.hasPrevDir && LenSq(in.prevDir) < 1e-6f;
        const float slack = g_plantSlack * (standing ? 2.f : 1.f);
        if (hold.hitCount == 0 && hold.firstGroundMs > ctx.horizonMs && hold.c.ground <= best.c.ground + 1e-3f &&
            hold.ownPlace <= best.ownPlace + 1e-3f &&   // rel-67
            hold.c.enemy <= best.c.enemy + 1e-3f && hold.c.total <= best.c.total + slack) {
            ToPlan(hold, ctx, out.best);
            out.decision = Decision::Hold; out.move = true;
            return;
        }
    }

    // With an obstructed intent and no modeled threats or competing goals,
    // prefer a verified clear fixed heading that makes forward progress. The
    // full planner remains responsible for threat and trapped cases.
    if (intentObstructed && !anyThreat && !ctx.rangeActive && !airGoal &&
        !ctx.crowdActive && !ctx.anchorActive && !ctx.lightInside && !onHazard) {
        bool found = false;
        float bestProgress = 0.05f;
        Node nudge{};
        for (int i = 0; i < kDirCount; ++i) {
            const Vec2 dir = HeadingDir(i);
            if (Expired(in)) break;
            if (Dot(dir, in.intent) <= 0.05f) continue;
            Vec2 dirs[kSegments];
            for (auto& d : dirs) d = dir;
            Node candidate = RunFixed(ctx, g_work[0], dirs);
            const float progress = Dot(Sub(candidate.pos, in.player), in.intent);
            if (candidate.hitCount == 0 && candidate.c.ground <= 1e-4f && progress > bestProgress) {
                found = true; bestProgress = progress; nudge = candidate;
            }
        }
        if (found) { best = nudge; bestSteps = nullptr; }
    }

    // In Ferrus's descending rows, a straight rollout can eliminate a
    // safe forward step just because continuing straight later gets hit.
    // Compare complete, hit-free plans only. Keep a bounded comfort budget
    // and require a clean exit, including the normal terminal simulation.
    if (!Expired(in) && snap.kogboldBarrage && snap.projectileCount >= 100 && in.hasIntent && in.settings.respectIntent &&
        !onHazard && !manualGroundAhead && !airGoal && !ctx.airDeadline &&
        best.hitCount == 0 && best.c.ground <= 1e-4f) {
        const auto forward = [&](const Node& n, const ReachPlan* steps) {
            return Dot(Command(n,steps,in),in.intent);
        };
        const Node original = best;
        const auto risk = [](const Node& n) {
            return n.c.nearMiss+n.c.lane+n.c.enemy+n.c.terminal;
        };
        const auto rank = [&](const Node& n, const ReachPlan* steps) {
            return n.c.total + 42.f*std::max(0.f,0.7f-forward(n,steps))
                - 4.f*std::clamp(Dot(Sub(n.pos,in.player),in.intent),-2.f,2.f);
        };
        float bestRank = rank(best,bestSteps);
        const auto consider = [&](const Node& n) {
            if (n.hitCount || n.c.hits > 1e-4f || n.c.ground > 1e-4f ||
                n.c.total > original.c.total+48.f || risk(n) > risk(original)+24.f ||
                n.minMargin < std::min(0.06f,original.minMargin) ||
                n.c.walls+n.c.space > original.c.walls+original.c.space+4.f) return;
            const float v = rank(n,nullptr);
            if (v+0.01f < bestRank) { bestRank = v; best = n; bestSteps = nullptr; }
        };
        // The timed search keeps only g_beam[0] after terminal checking;
        // other beam slots may contain incomplete parents from the last level.
        if (haveBeam) consider(g_beam[0]);
        if (warmSlot >= 0 && valid[warmSlot]) consider(fixed[warmSlot]);
        for (int i = 0; i < spotCount; ++i) if (valid[spotFirst+i]) consider(fixed[spotFirst+i]);
        if (forward(best,bestSteps) < 0.3f && !bestSteps) {
            Vec2 dirs[kSegments];
            std::copy_n(best.dir,kSegments,dirs);
            const Vec2 side{-in.intent.y,in.intent.x};
            for (float lateral : {0.f, -0.9f, 0.9f, -2.4f, 2.4f}) {
                if (Expired(in)) break;
                dirs[0] = Normalize(Add(in.intent,Mul(side,lateral)));
                consider(RunFixed(ctx,g_work[0],dirs));
            }
            out.evaluated += SumEvaluated();
        }
    }

    // Do not accelerate a deliberate wait just to improve lane clearance.
    // Keep normal pressure escapes in enemy-only scenes.
    const bool goNow = wantsWay || !snap.projectileCount || ctx.rangeActive || airGoal;
    if (!Expired(in) && goNow && best.hitCount == 0 && !IsMoving(best.dir[0])) {
        int lead = 0;
        while (lead < kSegments && !IsMoving(best.dir[lead])) ++lead;
        if (lead < kSegments) {
            Vec2 now[kSegments];
            for (int i = 0; i < kSegments; ++i) now[i] = best.dir[std::min(kSegments - 1, i + lead)];
            const Node alt = RunFixed(ctx, g_work[0], now);
            // rel-33: the fraction is of the costs under the follow tier; the tier's levels must not be more.
            if (alt.hitCount == 0 && alt.c.follow <= best.c.follow + 0.5f &&
                Rest(alt.c) <= Rest(best.c) * kGoNowFrac + kGoNowSlack) { best = alt; bestSteps = nullptr; }
        }
    }

    // No input: stand still unless moving is clearly better (anti-wander).
    if (standSlot >= 0 && valid[standSlot]) {
        const Node& stand = fixed[standSlot];
        if (stand.hitCount == 0 && stand.c.hits <= 1e-3f && StandWins(stand, best, snap)) { best = stand; bestSteps = nullptr; }
    }

    // The executed heading of a timed path can differ from a segment mean.
    const int commandSteps = std::clamp(static_cast<int>(std::lround(
        (in.updateMs > 0.f ? in.updateMs : 50.f) / kStepMs)), 1, 8);
    const auto command = [&](const Node& n, const ReachPlan* steps) {
        if (!steps) return n.dir[0];
        const int count = std::min(commandSteps, steps->steps);
        Vec2 sum{};
        for (int k = 0; k < count; ++k) sum = Add(sum, steps->step[k]);
        return Mul(sum, 1.f / static_cast<float>(count));
    };
    ReachPlan alternatives[6];
    // A short step in the desired direction may reconnect to a safe route after a turn.
    const float sentMs = in.updateMs > 0.f ? std::min(in.updateMs, 250.f) : 50.f;
    {
        const bool chain = Commit::g_lastSeq != 0 && Commit::g_lastSeq + 1 == Commit::g_seq;
        const bool held = in.hasIntent && in.settings.respectIntent;
        if (!chain || !held || Dot(in.intent, Commit::g_keyStepKey) < 0.99f) { Commit::g_keyStepMs = 0.f; Commit::g_keyStepKey = held ? in.intent : Vec2{}; }
    }
    const bool keyStepSpent = !snap.keySwapOld && in.hasIntent && in.settings.respectIntent &&
        Commit::g_keyStepMs + sentMs > static_cast<float>(commandSteps) * kStepMs + 1.f;
    // Compare complete routes again at the point of commitment. A straight
    // rollout can discard a useful sideways first step if continuing
    // sideways would leave the room. Do not interpolate two safe headings:
    // their average may point directly into a projectile.
    if (!Expired(in) && !snap.kogboldBarrage && snap.projectileCount > 0 && !onHazard && !manualGroundAhead && !airGoal && !ctx.airDeadline &&
        best.hitCount == 0 && best.c.ground <= 1e-4f) {
        const bool steer = in.hasIntent && in.settings.respectIntent;
        const Vec2 toward = ctx.anchorActive ? Sub(ctx.anchorAim, in.player) : Vec2{};
        const bool returning = !in.hasIntent && Len(toward) > ctx.escortRadius;
        const Vec2 wish = steer ? in.intent : (returning ? Normalize(toward) : Vec2{});
        const bool guided = steer || returning;
        const Node initial = best;
        const auto risk = [](const Node& n) {
            return n.c.nearMiss + n.c.lane + n.c.enemy + n.c.terminal;
        };
        const auto rank = [&](const Node& n, const ReachPlan* steps) {
            const Vec2 d = command(n, steps);
            float cost = n.c.total;
            if (guided) {
                // Credit perpendicular escapes over backing down the lane, and
                // reward progress at the end of the route as well as now.
                const float first = Dot(d, wish);
                const float end = Dot(Sub(n.pos, in.player), wish);
                cost += 32.f * std::max(0.f, 0.5f - first) - 4.f * std::clamp(end, -2.f, 2.f);
            }
            if (in.hasPrevPlan && guided && !IsMoving(d) && IsMoving(in.prevPlan[0])) cost += 9.f;
            if (in.hasPrevPlan && !guided && !IsMoving(in.prevPlan[0]) && IsMoving(d))
                cost += 9.f;
            if (in.hasPrevDir && IsMoving(d) && (!steer || Dot(in.prevDir, wish) > -0.25f))
                cost += 22.f * std::max(0.f, -Dot(in.prevDir, Normalize(d)));
            return cost;
        };
        float bestRank = rank(best, bestSteps);
        const auto consider = [&](const Node& n, const ReachPlan* steps = nullptr) {
            if (n.hitCount || n.c.hits > 1e-3f || n.c.ground > 1e-4f ||
                n.minMargin < std::min(initial.minMargin, 0.18f) ||
                n.c.total > initial.c.total + (guided ? 32.f : 14.f) ||
                risk(n) > risk(initial) + (guided ? 12.f : 6.f) ||
                n.c.space + n.c.walls > initial.c.space + initial.c.walls + 5.f) return;
            const float key = rank(n, steps);
            if (key + 0.01f < bestRank) {
                bestRank = key;
                best = n;
                bestSteps = steps;
            }
        };
        if (guided || IsMoving(command(initial, bestSteps))) {
            if (haveBeam) consider(g_beam[0]);
            if (warmSlot >= 0 && valid[warmSlot]) consider(fixed[warmSlot]);
            for (int i = 0; i < spotCount; ++i) if (valid[spotFirst + i]) consider(fixed[spotFirst + i]);
        }

        // If only the first command is wrong, reconnect to the already
        // chosen route after a short sidestep. Check the entire result and
        // its escape again, including the steps inside the first segment.
        const Vec2 now = command(best, bestSteps);
        const bool reverse = in.hasPrevDir && IsMoving(now) && Dot(Normalize(now), in.prevDir) < -0.5f;
        if ((guided ? Dot(now, wish) < 0.05f : reverse) && commandSteps <= ctx.segSteps[0] && !keyStepSpent) {
            ReachPlan original{};
            if (bestSteps) original = *bestSteps;
            else {
                for (int j = 0; j < kSegments; ++j) {
                    original.seg[j] = best.dir[j];
                    for (int k = 0; k < ctx.segSteps[j]; ++k) original.step[original.steps++] = best.dir[j];
                }
            }
            const int count = commandSteps;
            const int join = std::min(ctx.segSteps[0] + ctx.segSteps[1], count + 6);
            Vec2 offset{};
            for (int k = 0; k < join; ++k) offset = Add(offset, original.step[k]);
            const Vec2 forward = guided ? wish : in.prevDir;
            const Vec2 side{ -forward.y, forward.x };
            const Vec2 first[] = { Mul(forward, 0.65f), Mul(side, 0.65f), Mul(side, -0.65f) };
            for (int i = 0; i < 3 && !Expired(in); ++i) {
                const Vec2 follow = Mul(Sub(offset, Mul(first[i], static_cast<float>(count))), 1.f / static_cast<float>(join - count));
                if (LenSq(follow) > 1.f) continue;
                ReachPlan& route = alternatives[i];
                route = original;
                for (int k = 0; k < join; ++k) route.step[k] = k < count ? first[i] : follow;
                int at = 0;
                for (int j = 0; j < 2; ++j) {
                    Vec2 sum{};
                    for (int k = 0; k < ctx.segSteps[j]; ++k) sum = Add(sum, route.step[at++]);
                    route.seg[j] = Mul(sum, 1.f / static_cast<float>(ctx.segSteps[j]));
                }
                consider(RunReach(ctx, g_work[0], route), &route);
            }
            // A full-speed route away from the escort cannot make up
            // the lost displacement by the join point. Try a short
            // prefix without forcing that join. Re-evaluate the entire
            // shifted route under the same contact and clearance gates.
            if (ctx.anchorActive && Len(toward) > (ctx.anchorOld ? kEscortOuter : ctx.escortRadius) &&
                (returning || (steer && Dot(wish,Normalize(toward)) > 0.5f)) &&
                Dot(command(best,bestSteps),Normalize(toward)) <= 0.f) {
                const Vec2 home = Normalize(toward);
                const Vec2 across{-home.y,home.x};
                for (int i=0; i<3 && !Expired(in); ++i) {
                    ReachPlan& route = alternatives[3+i];
                    route = original;
                    const Vec2 d = i == 0 ? Mul(home,0.5f) :
                        Mul(Add(home,Mul(across,i == 1 ? 1.f : -1.f)),0.5f);
                    Vec2 sum{};
                    for (int k=0; k<ctx.segSteps[0]; ++k) {
                        if (k<count) route.step[k] = d;
                        sum = Add(sum,route.step[k]);
                    }
                    route.seg[0] = Mul(sum,1.f/ctx.segSteps[0]);
                    if (steer && Dot(d,wish) <= 0.f) continue;
                    const Node alt = RunReach(ctx,g_work[0],route);
                    if (alt.minMargin >= best.minMargin &&
                        Dot(d,home) > Dot(command(best,bestSteps),home))
                        consider(alt, &route);
                }
            }
            out.evaluated += SumEvaluated();
        }

        // A clean retreat can win on wall, lane and near-miss costs alone.
        // Compare the checked, time-varying routes as well as the fixed seeds.
        // Never change the manual decision or accept an exposed continuation.
        if (steer && out.intentPlan.valid && out.intentPlan.hitCount && !intentObstructed &&
            in.hasSafeAnchor && LenSq(Sub(in.player, in.safeAnchor)) < 1e-8f &&
            in.updateMs > 0.f && in.updateMs <= kStepMs && !ctx.g->hasSpeedMods &&
            !snap.limited && !snap.projectileSourceUnavailable && !snap.zoneCount &&
            !ctx.anchorActive && !ctx.lightInside && !ctx.crowdActive && !ctx.g->hasPush && !ctx.g->hasTimedHazard &&
            !ctx.sinkStep && ctx.avoidHazard && ctx.g->valid && !in.settings.avoidEnemies &&
            !best.hitCount && best.c.hits <= 1e-4f && best.c.ground <= 1e-4f && !Expired(in)) {
            const Node base = best;
            const float first = Dot(command(best, bestSteps), wish);
            const auto value = [&](const Node& n, const ReachPlan* route) {
                const Vec2 d = command(n, route);
                const float early = Dot(d, wish);
                const float travel = Dot(Sub(n.pos, in.player), wish);
                // Use real displacement, not just the requested heading. Cap
                // the benefit and retain the existing threat and turn costs.
                float cost = n.c.total - 44.f * early - 6.f * std::clamp(travel, -2.f, 6.f);
                if (in.hasPrevDir && Dot(in.prevDir, wish) > -.25f)
                    cost += 22.f * std::max(0.f, -Dot(in.prevDir, Normalize(d)));
                return cost;
            };
            float current = value(best, bestSteps);
            const auto advance = [&](const Node& n, const ReachPlan& route) {
                if (!route.has || route.steps < ctx.horizonSteps || n.step < ctx.horizonSteps ||
                    n.hitCount || n.c.hits > 1e-4f || n.c.ground > 1e-4f || n.ignoreHazard ||
                    n.minMargin < .05f || n.c.terminal > base.c.terminal + 8.f ||
                    n.c.space > base.c.space + 5.f || n.c.walls > base.c.walls + 48.f ||
                    n.c.total > base.c.total + 80.f || Expired(in)) return;
                const Vec2 d = command(n, &route);
                if (Dot(d, wish) < std::max(.25f, first + .15f) ||
                    Dot(Sub(n.pos, in.player), wish) < 1.f) return;
                const float score = value(n, &route);
                if (score + 2.f < current) {
                    current = score;
                    best = n;
                    bestSteps = &route;
                }
            };
            if (first < .25f) {
                if (cleanReach) advance(reachNode, reach);
                for (int i = 0; i < floodCount; ++i) advance(floodNodes[i], flood[i]);
            }
        }

        // Let the player settle after releasing the keys. A small lane or
        // near-miss cost alone should not pull them off a safe tile.
        // Standing in the lantern's light under Avoid is not settled.
        const bool resting = (!ctx.anchorActive ||
            (ctx.centrePull < 0.25f && Len(toward) + (snap.anchorFollow ? 0.5f : std::min(0.5f, 0.25f * ctx.escortRadius)) < ctx.escortRadius)) && !ctx.lightInside;   // rel-64: half a tile never fits a disc of half a tile
        if (standSlot >= 0 && !guided && !ctx.rangeActive && !ctx.crowdActive &&
            !snap.hole.has && resting && !ctx.g->hasPush) {
            const Node& hold = fixed[standSlot];
            // Enemy uncertainty also contributes to nearMiss. Keep the usual
            // response if a nearby body could reach this tile during the plan.
            bool pressured = false;
            for (int i = 0; in.settings.avoidEnemies && i < snap.enemyCount && !pressured; ++i) {
                const Enemy& e = snap.enemies[i];
                if (SkipSpacing(e)) continue;
                const float r = std::max({ e.keepout, e.contact, e.caution, PressureRadius(e) });
                if (r <= 0.f) continue;
                const float travel = std::max(e.vmax, Len(e.vel)) * ctx.horizonMs;
                pressured = Len(Sub(e.pos, in.player)) <= r + travel + 1.f;
            }
            if (!pressured && !hold.hitCount && hold.c.hits <= 1e-3f && hold.c.ground <= 1e-4f &&
                hold.minMargin >= 0.22f && hold.c.enemy <= best.c.enemy + 1.f &&
                hold.c.space + hold.c.walls <= best.c.space + best.c.walls + 2.f &&
                hold.c.total <= best.c.total + 24.f) {
                best = hold;
                bestSteps = nullptr;
            }
        }
    }

#ifdef REALM_SPREAD_PREVIEW
    // Never substitute for an escape or a timed route. A partial solve,
    // expired observation or tied estimate preserves the original decision.
    if (!bestSteps && ctx.rangeActive && !onHazard && !out.budgetLimited && !Expired(in) &&
        SpreadPosition::Eligible(in)) {
        Plan base;
        ToPlan(best,ctx,base);
        float damage=SpreadPosition::Score(in,base);
        int choice=-1;
        for (int i=0, tried=0; damage>=0 && i<fixedCount && tried<3 && !Expired(in); ++i) {
            if (!valid[i] || fixed[i].ignoreHazard || fixed[i].hitCount) continue;
            Plan candidate;
            ToPlan(fixed[i],ctx,candidate);
            if (!SpreadPosition::NoMoreRisk(base,candidate)) continue;
            ++tried;
            const float score=SpreadPosition::Score(in,candidate);
            if (score>damage) { choice=i; damage=score; }
        }
        if (choice>=0 && !Expired(in) && SpreadPosition::Eligible(in)) {
            best=fixed[choice];
            out.spreadUntil=snap.target.spreadUntil;
        }
    }
#endif
    // Re-score an air route after all other candidates, including aim positioning.
    ReachPlan reefRoute;
    if (snap.reefAir != ReefAir::Off && snap.reefVentCount > 0 && airGoal && in.settings.seekAir &&
        in.settings.avoidEnemies && !in.settings.noReach && !Expired(in) &&
        ctx.avoidHazard && !onHazard && !manualGroundAhead && ctx.g->valid &&
        !ctx.g->hasPush && !ctx.g->hasTimedHazard && !ctx.g->hasSpeedMods && !ctx.sinkStep &&
        !snap.limited && !snap.projectileSourceUnavailable &&
        (!triedReach || snap.projectileCount==0 || reach.has)) {
        if (!reach.has && ReefRoute::AirDistance(snap, best.pos) > snap.air.radius)
            if (!FindReach(ctx, reach, true, false, snap.shotPadOld || snap.padFirst) && !snap.shotPadOld && snap.padFirst) FindReach(ctx, reach, true);   // rel-66: the margin-free grid only when the padded one has no way
        ReefRoute::Refine(ctx, reach, best, bestSteps, reefRoute);
    }
#ifndef NO_PLAN_COMMIT
    if (!warmSpent && CommitToWarm(in, best, warmSlot >= 0 && valid[warmSlot] ? &fixed[warmSlot] : nullptr)) {
        best = fixed[warmSlot]; bestSteps = nullptr; ++Commit::g_kept; out.planKept = 1;
    } else ++Commit::g_switched;
#endif
    if (bestSteps >= alternatives && bestSteps < alternatives + 6) Commit::g_keyStepMs += sentMs;   // rel-13: a key-ward first step goes out
    Commit::g_lastSeq = Commit::g_seq; Commit::g_lastCost = Rest(best.c); Commit::g_lastPlain = bestSteps == nullptr;
    const bool kept = retime && !bestSteps && best.warmRoute;   // the kept plan, continued: executed step by step
    if (kept) bestSteps = &warmRoute;
    const uint8_t planKept = kept ? 2 : out.planKept;   // rel-30 (diagnostic)
    Finish(ctx, best, bestSteps, out);
    out.planKept = planKept;
    out.commitValid = true;
    if (kept) { std::copy_n(in.prevPlan, kSegments, out.commitPlan); out.commitPhaseMs = std::min(warmPhase, ctx.horizonMs); }
    else { std::copy_n(out.best.dir, kSegments, out.commitPlan); out.commitPhaseMs = 0.f; }
    std::copy_n(kept && in.prevPlanLegs[0] > 0 ? in.prevPlanLegs : ctx.segSteps, kSegments, out.commitLegs);   // rel-41
}

// Only live columns are needed. The forecast tables are over 2 MiB even
// when only one projectile is present. Keep all time rows, including the
// sentinel buckets used by broad phase, and copy the entire metadata tail.
void CopyForSearch(Snapshot& dst, const Snapshot& src)
{
    static_assert(std::is_trivially_copyable_v<Snapshot> && std::is_standard_layout_v<Snapshot>);
    const int n = src.projectileCount;
    dst.projectileCount = n;
    if (n) {
        std::copy_n(src.projectiles, n, dst.projectiles);
        for (int k = 0; k <= kMaxSteps; ++k) {
            std::copy_n(src.shotPos[k], n, dst.shotPos[k]);
            std::copy_n(src.shotHeading[k], n, dst.shotHeading[k]);
        }
        for (int b = 0; b < kBuckets; ++b) std::copy_n(src.shotBounds[b], n, dst.shotBounds[b]);
    }
    constexpr size_t metadata = offsetof(Snapshot, zones);
    std::memcpy(reinterpret_cast<unsigned char*>(&dst) + metadata,
                reinterpret_cast<const unsigned char*>(&src) + metadata, sizeof(Snapshot) - metadata);
}

// One in-flight, plain-data snapshot. A late job owns its own input and all
// its writes. The game thread can stop waiting without detaching a worker,
// touching mutable search scratch or queuing old frames.
class TimedSearch {
    struct Request {
        Snapshot snap;
        Grid grid;
        CoreInput in;
        CoreOutput result;
        Progress progress;
        Clock::time_point submitted{}, finished{};
        std::atomic<int> scheduleUs{-1};
    };
    std::unique_ptr<Request> frame_;
    std::thread thread_;
    // At most one request plus one shutdown signal. No admission lock
    // between the coordinator and the game thread.
    std::counting_semaphore<2> wake_{0};
    std::mutex doneMutex_;
    std::condition_variable done_;
    std::atomic<bool> pending_{false}, stop_{false};

    // Use a private timer on Windows. A normal condition-variable timeout
    // can round up by a full scheduler tick. No machine-wide timer changes.
#if defined(_WIN32) && defined(CREATE_WAITABLE_TIMER_HIGH_RESOLUTION)
    struct DeadlineTimer {
        HANDLE timer = CreateWaitableTimerExW(nullptr,nullptr,CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                                             TIMER_MODIFY_STATE | SYNCHRONIZE);
        HANDLE ready = CreateEventW(nullptr,FALSE,FALSE,nullptr);
        ~DeadlineTimer()
        {
            if (ready) CloseHandle(ready);
            if (timer) CloseHandle(timer);
        }
    } deadlineTimer_;
#endif
    void Complete()
    {
#if defined(_WIN32) && defined(CREATE_WAITABLE_TIMER_HIGH_RESOLUTION)
        if (deadlineTimer_.ready) {
            // No more frame access after the release. The caller can reuse
            // the slot even if a late signal reaches the next generation.
            pending_.store(false, std::memory_order_release);
            SetEvent(deadlineTimer_.ready);
            return;
        }
#endif
        {
            std::lock_guard<std::mutex> lock(doneMutex_);
            pending_.store(false, std::memory_order_release);
        }
        done_.notify_one();
    }

    bool WaitUntil(Clock::time_point until)
    {
        const auto ready = [&] { return !pending_.load(std::memory_order_acquire); };
        if (ready()) return true;
#if defined(_WIN32) && defined(CREATE_WAITABLE_TIMER_HIGH_RESOLUTION)
        auto& gate = deadlineTimer_;
        if (gate.ready) {
            const auto left = [&] {
                return std::chrono::duration_cast<std::chrono::nanoseconds>(until-Clock::now()).count();
            };
            LARGE_INTEGER due{};
            due.QuadPart = -std::max<long long>(1,left()/100);
            const bool timed = gate.timer && SetWaitableTimer(gate.timer,&due,0,nullptr,nullptr,FALSE);
            HANDLE signals[]{gate.ready,gate.timer};
            while (!ready()) {
                const auto remaining = left();
                if (remaining<=0) break;
                // A coarse backup wait must not race a precise timer. A
                // notification alone is only a hint. Recheck our own slot.
                const auto timeout = (remaining+999999)/1000000 + (timed ? 16 : 0);
                const auto status = WaitForMultipleObjects(timed ? 2 : 1,signals,FALSE,
                    static_cast<DWORD>(std::min<long long>(0xfffffffe,timeout)));
                if (status==WAIT_FAILED || status==WAIT_OBJECT_0+1) break;
            }
            if (timed) CancelWaitableTimer(gate.timer);
            return ready();
        }
#endif
        std::unique_lock<std::mutex> lock(doneMutex_);
        return done_.wait_until(lock,until,ready);
    }


    // The emergency evaluator never shares workspace with the full solver.
    BroadPhase emergencyPhase_;
    RetreatField emergencyRetreat_;
    Work emergencyWork_;

    void Loop()
    {
        for (;;) {
            wake_.acquire();
            if (stop_.load(std::memory_order_acquire)) return;
            auto& r = *frame_;
            r.scheduleUs.store(Micros(r.submitted), std::memory_order_release);
            try {
                const auto before = ThreadSample::Read();
                SolveFull(r.in, r.result, &r.progress);
                before.Finish(r.result.stats);
            } catch (...) {
                r.result = {};
                r.result.stats.timedOut = true;
            }
            r.finished = Clock::now();
            Complete();
        }
    }

    // This reserve has its own phase, retreat and per-candidate scratch. It
    // can run even while a late batch still owns all full-solver storage.
    void Emergency(const CoreInput& source, CoreOutput& out)
    {
        const bool refine = out.best.valid;
        if (refine && (out.holdAtOrigin || out.decision == Decision::Intent ||
                       !out.best.hitCount || (!out.stats.keepReserve &&
                        out.best.firstHitMs > kIntentHandBackMs))) return;
        const auto start = Clock::now();
        CoreInput in = source;
        in.deadline = start;  // full terminal check, no extra tail alternatives
        Ctx ctx{};
        InitCtx(ctx, in);
        Situation scene;
        if (EarlyChoice(ctx, out, scene)) return;
        emergencyPhase_.Build(*in.snap, in.player);
        ctx.bp = &emergencyPhase_;
        PrepareRetreat(ctx, emergencyRetreat_);
        Work& w = emergencyWork_;
        w.evaluated = 0;
        if (refine || !(in.hasIntent && CheckIntent(ctx, w, scene.groundAhead, scene.obstructed, out))) {
            UseDispatchOrigin(in, ctx, scene, out.intentPlan, emergencyRetreat_);
            constexpr int reserveUs = 2000;
            Vec2 dirs[kSegments]{};
            Node best = RunFixed(ctx, w, dirs);
            // A low cost farther out cannot justify introducing an imminent
            // hit. Require a lower score for every other replacement.
            const auto better = [](const Node& n, int hits, float first, float cost) {
                if (!hits && n.hitCount) return false;
                if (n.firstHitMs <= 300.f && first > 300.f) return false;
                return n.c.total < cost;
            };
            const auto consider = [&](const Node& n) {
                if (better(n, best.hitCount, best.firstHitMs, best.c.total)) best = n;
            };
            if (in.hasPrevPlan && Micros(start) < reserveUs) consider(RunFixed(ctx, w, in.prevPlan));

            // Screen the next segment at 25 ms precision before spending a
            // whole horizon on a heading. Retain only the best few prefixes,
            // interleaving half speed and full speed around the compass.
            constexpr int keep = 6;
            Node top[keep];
            int count = 0;
            for (int i = 0; i < 2*kDirCount && Micros(start) < 1100; ++i) {
                const int heading = (i/2 * 5) % kDirCount;
                const Vec2 d = Mul(HeadingDir(heading), (i&1) ? kHalfSpeed : 1.f);
                Node c = MakeRoot(ctx);
                SimSegment(c, ctx, w, d, ctx.segSteps[0]);
                c.c.total = Total(c.c);
                int at = count;
                while (at && top[at-1].c.total > c.c.total) {
                    if (at < keep) top[at] = top[at-1];
                    --at;
                }
                if (at < keep) {
                    top[at] = c;
                    count = std::min(keep,count+1);
                }
            }
            // Stopping after the first segment, or turning a little, often
            // clears two crossing volleys where a fixed direction cannot.
            for (int pass = 0; pass < 5 && count; ++pass) {
                for (int i = 0; i < count; ++i) {
                    if (Micros(start) >= reserveUs) { count=0; break; }
                    Node c = top[i];
                    const Vec2 first = c.dir[0];
                    Vec2 next = first;
                    if (pass == 1) next = {};
                    if (pass >= 2) {
                        const Vec2 u = Normalize(first);
                        if (pass == 2) {
                            if (SameDir(u,first)) continue;
                            next = u;
                        } else {
                            const float sign = pass == 3 ? 1.f : -1.f;
                            next = Mul(Vec2{u.x-sign*u.y,u.y+sign*u.x},0.70710678f);
                        }
                    }
                    for (int j=1; j<kSegments; ++j) SimSegment(c,ctx,w,next,ctx.segSteps[j]);
                    SimTerminal(c,ctx,w);
                    c.c.total = Total(c.c);
                    consider(c);
                }
                if (pass >= 1 && !best.hitCount && best.firstGroundMs > ctx.horizonMs) break;
            }
            if (!refine && scene.groundAhead && !scene.quietNudge && in.hasSafeAnchor && Standable(*ctx.g, in.safeAnchor, true)) {
                CoreInput atAnchor = in;
                atAnchor.player = in.safeAnchor;
                Ctx holdCtx{};
                InitCtx(holdCtx, atAnchor);
                holdCtx.bp = &emergencyPhase_;
                PrepareRetreat(holdCtx, emergencyRetreat_);
                const Node hold = RunFixed(holdCtx, w, dirs);
                if (!hold.hitCount && hold.firstGroundMs > holdCtx.horizonMs &&
                    ThreatCost(hold.c) <= ThreatCost(best.c) + 0.01f) {
                    ToPlan(hold, holdCtx, out.best);
                    out.decision = Decision::Hold;
                    out.move = out.holdAtOrigin = true;
                }
            }
            if (!out.holdAtOrigin && (!refine || better(best,out.best.hitCount,out.best.firstHitMs,out.best.cost.total)))
                Finish(ctx, best, nullptr, out);
        }
        out.evaluated += w.evaluated;
        out.stats.fallbackUs = Micros(start);
    }

public:
    void Run(const CoreInput& in, CoreOutput& out)
    {
        const auto start = Clock::now();
        out = {};
        if (!in.snap) return;
        if (in.snap->projectileCount < 0 || in.snap->projectileCount > kMaxProjectiles) return;
        const bool busy = pending_.load(std::memory_order_acquire);
        if (!in.snap->projectileCount && !in.snap->zoneCount && !busy && !Expired(in)) {
            Ctx ctx{};
            InitCtx(ctx, in);
            Situation scene;
            if (EarlyChoice(ctx, out, scene)) return;
        }
        int copyUs = 0;
        if (!busy && !Expired(in)) {
            if (!frame_) frame_ = std::make_unique<Request>();
            if (!thread_.joinable()) thread_ = std::thread([this] { Loop(); });
            auto& r = *frame_;
            r.in = in;
            CopyForSearch(r.snap, *in.snap);
            r.in.snap = &r.snap;
            if (in.grid) { r.grid = *in.grid; r.in.grid = &r.grid; }
            r.progress.checked.store(false, std::memory_order_relaxed);
            r.progress.stage.store(SearchStage::Start, std::memory_order_relaxed);
            r.scheduleUs.store(-1, std::memory_order_relaxed);
            pending_.store(true, std::memory_order_release);
            copyUs = Micros(start);
            r.submitted = Clock::now();
            wake_.release();
            // The planner checks the deadline before optional passes. Allow
            // a small grace period for it to finish its current evaluation.
            const auto until = in.deadline + std::chrono::milliseconds(1);
            if (WaitUntil(until) && !r.result.stats.timedOut) {
                out = r.result;
                out.stats.dispatchUs = copyUs;
                out.stats.scheduleUs = r.scheduleUs.load(std::memory_order_acquire);
                out.stats.resumeUs = Micros(r.finished);
                out.budgetLimited |= Expired(in);
                if (out.budgetLimited) Emergency(in, out);
                return;
            }
            if (r.progress.checked.load(std::memory_order_acquire)) out = r.progress.plan;
            out.stats.scheduleUs = r.scheduleUs.load(std::memory_order_acquire);
        }
        // A prior generation may still be running. Its result must never be
        // read for the new snapshot, even when the player's position matches.
        const auto stage = frame_ && (busy || copyUs) ? frame_->progress.stage.load(std::memory_order_relaxed) : SearchStage::Start;
        if (busy && frame_) out.stats.previousJobUs = Micros(frame_->submitted);
        Emergency(in, out);
        out.stats.dispatchUs = copyUs;
        out.stats.timedOut = !busy;
        out.stats.interrupted = stage;
        out.stats.busy = busy;
        out.budgetLimited = true;
    }

    void Stop()
    {
        if (!thread_.joinable()) return;
        stop_.store(true, std::memory_order_release);
        wake_.release();
        thread_.join();
        pending_ = stop_ = false;
        frame_.reset();
    }
};

// The coordinator never needs g_requestMutex. Shutdown joins it before
// taking the separate solve mutex used by the full search.
std::mutex g_requestMutex;
TimedSearch* g_timed = nullptr;
void StopTimed()
{
    if (g_timed) {
        g_timed->Stop();
        delete g_timed;
        g_timed = nullptr;
    }
}
} // namespace

static void SolveWidths(const CoreInput& in, CoreOutput& out)
{
    // Follow urgency (kAnchorUrgencyMs): how long the player has been out of
    // the widest escort, one count per update.
    if (in.snap && in.snap->anchor.has && in.snap->anchor.weight > 0.f &&
        in.settings.lanternMode == LanternMode::Follow &&
        Len(Sub(in.player, in.snap->anchor.pos)) > kEscortFollowOuter)
        g_anchorOutMs.store(std::min(g_anchorOutMs.load(std::memory_order_relaxed) + std::max(in.updateMs, 0.f), 5000.f),
                            std::memory_order_relaxed);
    else
        g_anchorOutMs.store(0.f, std::memory_order_relaxed);
    const auto once = [](const CoreInput& input, CoreOutput& result) {
        if (input.deadline == Clock::time_point{}) {
            SolveFull(input, result, nullptr);
            return;
        }
        std::lock_guard<std::mutex> lock(g_requestMutex);
        try {
            if (!g_timed) g_timed = new TimedSearch();
            g_timed->Run(input, result);
        } catch (...) {
            result = {};
            result.budgetLimited = true;
            result.stats.timedOut = true;
        }
    };
    // Allow recovery from an overly narrow search when the selected plan predicts a hit.
    const int width = in.beamWidth > 0 ? std::clamp(in.beamWidth, 4, kBeamWidth) : kBeamWidth;
    const bool mayWiden = in.snap && !in.snap->widenOff && width < kBeamWidth;
    uint64_t seq = 0, lastSeq = 0; float lastCost = 0.f, noise = 0.f, keyStepMs = 0.f; bool lastPlain = false; Vec2 keyStepKey{};
    if (mayWiden) {
        std::lock_guard<std::mutex> lk(g_solveMutex);
        seq = Commit::g_seq; lastSeq = Commit::g_lastSeq; lastCost = Commit::g_lastCost; noise = Commit::g_noise; lastPlain = Commit::g_lastPlain;
        keyStepMs = Commit::g_keyStepMs; keyStepKey = Commit::g_keyStepKey;
    }
    once(in, out);
    if (!mayWiden || !out.best.valid || out.best.hitCount <= 0 || out.budgetLimited || out.stats.timedOut || out.stats.busy || out.stats.stale || out.stats.intentOnly) return;
    if (in.deadline != Clock::time_point{} && Clock::now() >= in.deadline) return;
    {
        // The second search is this update's search again, not the next update's: the plan-commit memory as it was.
        std::unique_lock<std::mutex> lk(g_solveMutex, std::try_to_lock);
        if (!lk) return;
        Commit::g_seq = seq; Commit::g_lastSeq = lastSeq; Commit::g_lastCost = lastCost; Commit::g_noise = noise; Commit::g_lastPlain = lastPlain;
        Commit::g_keyStepMs = keyStepMs; Commit::g_keyStepKey = keyStepKey;
    }
    CoreInput wide = in; wide.beamWidth = kBeamWidth;
    static CoreOutput second;   // game thread only (as every caller of Solve)
    once(wide, second);
    const bool usable = second.best.valid && !second.budgetLimited && !second.stats.timedOut && !second.stats.busy && !second.stats.stale;
    const bool better = usable && (second.best.hitCount < out.best.hitCount ||
                                   (second.best.hitCount == out.best.hitCount && second.best.firstHitMs > out.best.firstHitMs + 1.f));
    const int examined = out.evaluated + second.evaluated;
    const int examinedAll = out.evaluatedAll + second.evaluatedAll;   // rel-30
    if (better) {
        SolveStats merged = second.stats;
        for (size_t i = 0; i < std::size(merged.stageUs); ++i) merged.stageUs[i] += out.stats.stageUs[i];
        merged.waitUs += out.stats.waitUs; merged.dispatchUs += out.stats.dispatchUs; merged.fallbackUs += out.stats.fallbackUs;
        out = second; out.stats = merged; out.widened = 2;
    } else out.widened = 1;
    out.evaluated = examined;
    out.evaluatedAll = examinedAll;
}

// rel-41. The search turns only at the ends of its legs, and the first ends 200 ms out (a tenth of the look-ahead). A way
// out that turns sooner was only ever found by the spot, reach and flood routes, if at all. Before a hit is reported as
// unavoidable the search is run once more, at full width, with a 75 ms leg in front (the usual first leg becomes the
// second). Its plan is taken only if it is hit less by the same scoring: fewer hits, or as many and cheaper ones, never an
// earlier first one. Costs one more solve, only on updates whose plan is hit.
void Solve(const CoreInput& in, CoreOutput& out)
{
    constexpr int kEarlyLegSteps = 3;
    if (!in.snap || in.snap->firstTurnOld || in.firstLegSteps > 0) { SolveWidths(in, out); return; }
    using namespace Commit;
    struct Memory { uint64_t seq, lastSeq; float lastCost, noise, keyStepMs; bool lastPlain; Vec2 keyStepKey; int kept, switched; };
    const auto save = [] { return Memory{ g_seq, g_lastSeq, g_lastCost, g_noise, g_keyStepMs, g_lastPlain, g_keyStepKey, g_kept, g_switched }; };
    const auto load = [](const Memory& m) { g_seq = m.seq; g_lastSeq = m.lastSeq; g_lastCost = m.lastCost; g_noise = m.noise; g_keyStepMs = m.keyStepMs;
        g_lastPlain = m.lastPlain; g_keyStepKey = m.keyStepKey; g_kept = m.kept; g_switched = m.switched; };
    Memory before;
    { std::lock_guard<std::mutex> lk(g_solveMutex); before = save(); }
    SolveWidths(in, out);
    if (!out.best.valid || out.best.hitCount <= 0 || out.decision != Decision::Unavoidable || out.budgetLimited || out.stats.timedOut || out.stats.busy || out.stats.stale || out.stats.intentOnly) return;
    if (in.deadline != Clock::time_point{} && Clock::now() >= in.deadline) return;
    Memory after;
    {
        std::unique_lock<std::mutex> lk(g_solveMutex, std::try_to_lock);
        if (!lk) return;
        after = save(); load(before);
    }
    CoreInput again = in; again.beamWidth = kBeamWidth; again.firstLegSteps = kEarlyLegSteps;
    static CoreOutput second;   // game thread only (as every caller of Solve)
    SolveWidths(again, second);
    const bool usable = second.best.valid && !second.budgetLimited && !second.stats.timedOut && !second.stats.busy && !second.stats.stale;
    const Plan &a = out.best, &b = second.best;
    const bool better = usable && b.hitCount <= a.hitCount && b.cost.ground <= a.cost.ground + 1e-3f &&
        (b.hitCount < a.hitCount ? b.cost.hits + b.cost.terminal <= a.cost.hits + a.cost.terminal
                                 : b.firstHitMs >= a.firstHitMs - 1.f && b.cost.hits + b.cost.terminal < a.cost.hits + a.cost.terminal - 1.f);
    const int examined = out.evaluated + second.evaluated, examinedAll = out.evaluatedAll + second.evaluatedAll;
    if (better) {
        SolveStats merged = second.stats;
        for (size_t i = 0; i < std::size(merged.stageUs); ++i) merged.stageUs[i] += out.stats.stageUs[i];
        merged.waitUs += out.stats.waitUs; merged.dispatchUs += out.stats.dispatchUs; merged.fallbackUs += out.stats.fallbackUs;
        const uint8_t widened = out.widened;
        out = second; out.stats = merged; out.widened = static_cast<uint8_t>((widened & 3) | 4); out.earlyTurn = true;
    } else {
        std::unique_lock<std::mutex> lk(g_solveMutex, std::try_to_lock);
        if (lk) load(after);
    }
    out.evaluated = examined;
    out.evaluatedAll = examinedAll;
}

} } // namespace ComplexAD::Core
