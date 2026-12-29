#pragma once

#include "ComplexADTypes.h"

// ComplexAD planner core — pure function of (CoreInput) -> CoreOutput.
// No game headers, no globals touched except the caller-owned scratch inside
// the .cpp (single game-update-thread consumer, like every other dodge core).
namespace ComplexAD { namespace Core {

// With a deadline, the coordinator owns a copy of the plain input until
// every worker finishes. On timeout use only this frame's checked result
// or an independent short search. A zero deadline requests exhaustive mode.
void Solve(const CoreInput& in, CoreOutput& out);

// Preserve the caller's nominal CPU target and bound the exceptional case.
inline int GuardUs(float targetMs)
{
    const float target = std::isfinite(targetMs) ? targetMs : 4.f;
    return static_cast<int>(std::clamp(target * 5.f, 12.f, 24.f) * 1000.f);
}
constexpr int kMaxSnapshotAgeUs = 50000;
inline int RemainingGuardUs(float targetMs, int ageUs)
{
    return std::min(GuardUs(targetMs), std::max(0,kMaxSnapshotAgeUs-std::max(0,ageUs)));
}
inline void RejectStale(CoreOutput& out, int ageUs)
{
#ifdef REALM_SPREAD_PREVIEW
    // Reuse both pre-execution checks. The worker may have finished in
    // time even though the caller is resuming after the evidence expired.
    if (out.spreadUntil!=std::chrono::steady_clock::time_point{} &&
        (out.spreadUntil<=std::chrono::steady_clock::now() || out.budgetLimited ||
         out.stats.busy || out.stats.timedOut)) ageUs=kMaxSnapshotAgeUs;
#endif
    if (ageUs < kMaxSnapshotAgeUs) return;
    out.stats.stale = true;
    out.move = out.holdAtOrigin = false;
    out.dir = {};
    out.best = out.intentPlan = {};
    out.decision = Decision::Idle;
    out.earliestThreatMs = 1e9f;
}

// Solve spreads each search level over a few worker threads (plain data only,
// no game access). Stop and join them before the module is unloaded; waits for
// a solve in flight. Solve restarts them on demand.
void ShutdownWorkers();
int  WorkerThreads();

// Cores a solve may use, the calling thread included (workers = cores - 1).
// 0 = auto: at most eight, reserving two where possible. Takes effect on the next solve.
void SetCores(int cores);
int  GetCores();
// The count `cores` resolves to on this machine: 1..hardware cores.
int  ResolveCores(int cores);

// Score one fixed plan (headings per segment, zero = stand) exactly as Solve
// would. For tests and diagnostics.
void Evaluate(const CoreInput& in, const Vec2 dirs[kSegments], Plan& out);

// The game's walkability rule over the local raster (Game rule = point test +
// FullOccupy half-tile rule; Legacy = player box + the same FullOccupy rule).
// Damaging ground is refused when `avoidHazard`.
bool Standable(const Grid& g, Vec2 p, bool avoidHazard);
bool OnHazard(const Grid& g, Vec2 p);
// Damaging at `tMs` of plan time: a timed square (a steam vent) by its learned
// switch times, any other by its kTileDamaging bit.
bool HazardAt(const Grid& g, Vec2 p, float tMs);
// Conveyor push of the square under `p`, tiles per ms (zero on plain ground).
Vec2 PushAt(const Grid& g, Vec2 p);

// One game-like movement step: full step, else the x-axis slide, else the
// y-axis slide, else stay — the game's modifyStep slides along a refused axis.
Vec2 StepMove(const Grid& g, Vec2 from, Vec2 delta, bool avoidHazard);

// rel-58, ComplexADStandOn.h's rule for a beam: the first step at which the player, walking flat out along one of the search's
// own headings over this ground, is clear of beam `idx` as the search measures it (distance to the segment, true radius plus
// slack). Its firstStep when the player is not in it; never past its last step. `key`: the held direction, or zero. A key that
// walks out at most kBeamKeySteps later than the quickest way is left alone: the beam counts from the key's own step then.
constexpr int kBeamKeySteps = 2;
int  FirstStepClearOfBeam(const Grid* g, const Snapshot& s, int idx, Vec2 player, float speedPerMs, bool avoidHazard, Vec2 key = {});
// The rule applied to every live beam in the snapshot the client holds: not a confirmed Kogbold line (its own clock), a beam still
// to fire, or a packet preview. Call once the snapshot holds its beams and exactShots / slackMin. Returns how many changed.
int  StandOnBeams(const Grid* g, Snapshot& s, Vec2 player, float speedPerMs, bool avoidHazard, Vec2 key = {});

// Keeps the kMaxZones zones the player can reach soonest (of up to
// kMaxZoneStage gathered), dropping those it cannot reach before they end.
void SelectZones(Snapshot& s, Vec2 player);

// Where to put the player this frame: one StepMove from `origin` (where the
// last update left it while WASD is held, else where it stands). A step that
// goes nowhere leaves the player where the game put it (`pos`).
Vec2 FrameMove(const Grid& g, Vec2 pos, Vec2 origin, Vec2 delta, bool avoidHazard, bool holdAtOrigin = false);
// Accept the prior endpoint only for a plausible game step, including a belt.
void RefreshAnchor(CoreInput& in, Vec2 previous, bool havePrevious);
// Final command after the game's own input step. A return of in.player
// means the game position is kept. Shared with the closed-loop host tests.
// A redirected command invalidates the original warm-start route.
Vec2 FrameTarget(const CoreInput& in, const CoreOutput& out, Vec2 previous, bool havePrevious, bool* redirected = nullptr);

// rel-30 (diagnostics only; nothing reads these to decide anything).
// Which return of FrameTarget produced the last target (game thread):
//   1 no grid / snapshot / speed   2 corner line: across the corner   3 corner line: stay at the origin
//   4 corner step as StepMove placed it   5 off damaging ground (GuardEscape)   6 the step as taken (Safe Walk off, already on
//   damaging ground, or no grid)   7 belts, no keys   8 clear of edges (GuardBoundary)   9 clear of edges, belt / timed ground
//   10 edge guard, search busy: the judged dodge   11 edge guard, search busy: stay   12 edge guard: corrected step
//   13 edge guard: fallback (the step as taken)
// step: why StepMove gave no full step from the origin, only filled when the output said move and the target is the
// player's own position: 1 end not standable, 2 crosses damaging ground, 4 x-only end not standable, 8 x-only crosses,
// 16 y-only end not standable, 32 y-only crosses, 64 held at the origin (holdAtOrigin), 128 StepMove returned its start.
struct FrameDiag { uint8_t branch = 0, step = 0; bool replace = false, noMove = false; };
FrameDiag LastFrameDiag();
// The planner's own simulation of three fixed plans (every leg the same heading): stand, `away`, `toward`. false when the
// search still holds its lock (nothing computed). Leaves the search's state and counters as they were.
struct AltPlan { bool valid = false; int hits = 0; float firstHitMs = 1e9f, minMargin = 0.f; CostBreakdown cost{}; };
bool DiagAlternatives(const CoreInput& in, Vec2 away, bool haveAway, Vec2 toward, bool haveToward, AltPlan out[3]);
// What to send to MoveTo for `target`: one key step short while held keys
// are overridden, because the game adds that step after the command.
Vec2 KeyCommand(const CoreInput& in, const CoreOutput& out, Vec2 target);

// Wall-free straight line between two points (our shots stop at walls).
bool LineOfSight(const Grid& g, Vec2 a, Vec2 b);

// Cost of taking `damage` (pre-defense) with `defense` at `hp` current HP of
// `maxHp` (0: unknown). Every hit costs something; one that takes the HP low
// costs more, a lethal hit far more than any other.
float DamageCost(float damage, bool armorPiercing, float defense, float hp, float maxHp = 0.f);
void SetHitLow(bool on);

// Segment lengths (steps) for a horizon. Sum == HorizonSteps(horizonMs).
void SegmentSteps(float horizonMs, int out[kSegments], int firstLeg = 0);   // firstLeg: rel-41, grid steps
int  HorizonSteps(float horizonMs);
int  TerminalSteps();

// Fill projectile i's headings, relevance radii and broad-phase bounds after its
// shotPos column, firstStep and lastStep are set.
void FinalizeProjectile(Snapshot& s, int i);

// Ground speed multiplier under `p` (1 = plain ground).
float SpeedMulAt(const Grid& g, Vec2 p);
// Sinking ground (quicksand) under `p`.
bool SinkAt(const Grid& g, Vec2 p);

// Group other players into crowds (players chained closer than a few tiles are
// one group; a lone player is not a crowd) and pick the one to stay near: close
// (first) and big wins, and the previous pick (`prev`, may be null) is kept unless
// another group is clearly better, so the player does not shuttle between two
// groups fighting on opposite sides. Writes up to `maxAll` groups, best first.
// Returns the number of groups found.
int PickCrowds(const Vec2* players, int count, Vec2 me, const Vec2* prev, Goal& chosen, Goal* all, int maxAll);

// Close-quarters radius around a shooter (tiles; 0 = cannot shoot): inside it
// a shot fired now arrives faster than the player reacts. Grows with the
// shooter's own speed.
float PressureRadius(const Enemy& e);

// Derive the per-square planner annotations from flags/speed: the room-to-dodge
// count (space[]) around the grid centre and the speed summary. Run once per
// grid rebuild, after flags, speed and aux are filled.
void AnnotateGrid(Grid& g);

} } // namespace ComplexAD::Core
