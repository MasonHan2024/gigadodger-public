#pragma once
#include "features/movement/complexad/ComplexADCore.cpp"
#include "features/movement/complexad/ComplexADFollow.h"
#include <cstdio>
#include <memory>
using namespace ComplexAD;
using namespace ComplexAD::Core;
static int passed = 0, failed = 0;
static void check(bool ok, const char* msg) { std::printf("%s %s\n", ok ? "PASS" : "FAIL", msg); ok ? ++passed : ++failed; }

constexpr float kSpeed = 0.006f;   // tiles/ms
static const Vec2 kNorth{ 0.f, 1.f };

struct World {
    std::unique_ptr<Snapshot> snap = std::make_unique<Snapshot>();
    std::unique_ptr<Grid> grid = std::make_unique<Grid>();
    CoreInput in{};
    World()
    {
        Grid& g = *grid; g.tx0 = 68; g.ty0 = 68; g.valid = true;
        for (auto& b : g.flags) b = kTileKnown;
        AnnotateGrid(g);
        *snap = Snapshot{}; snap->steps = 128; snap->planRetime = true;   // as the DLL
        in.grid = grid.get(); in.snap = snap.get();
        in.settings.horizonMs = 2000; in.settings.narrowPressure = true; in.settings.avoidEnemies = false;
        in.speed = kSpeed; in.hp = in.maxHp = 800; in.updateMs = 25; in.keySpeedScale = 1.f;
        in.player = { 100.5f, 100.5f };
    }
    void Player(Vec2 at, float radius) { snap->anchorFollow = Follow::Select(snap->anchor, true, true, at, radius); }
    void Lantern(Vec2 at, Vec2 vel = {}) { snap->anchor = Goal{}; snap->anchor.has = true; snap->anchor.pos = at; snap->anchor.vel = vel; snap->anchor.radius = Follow::kLanternNominal; snap->anchor.weight = 1.f; snap->anchorFollow = false; }
    void Aim(Vec2 at, float reach)
    {
        Target& t = snap->target; t = Target{};
        t.has = true; t.id = 7; t.pos = at; t.maxRange = reach; t.bandLo = 2.f; t.bandHi = reach - 0.35f; t.preferDist = reach * 0.8f; t.weight = 1.f;
    }
    void Disc(Vec2 at, float r)
    {
        Zone& z = snap->zones[snap->zoneCount++]; z = Zone{};
        z.c = at; z.r = r; z.tStartMs = 0.f; z.tEndMs = 4000.f; z.hitCost = DamageCost(150.f, false, 0.f, 800.f, 800.f);
    }
    Plan Score(Vec2 d0, Vec2 d1, Vec2 d2, Vec2 d3)
    {
        const Vec2 dirs[kSegments] = { d0, d1, d2, d3 };
        Plan p; Evaluate(in, dirs, p); return p;
    }
    // Closed loop: the planner's own heading executed for `ms`; `mover` (optional) moves the anchor each tick.
    struct Run { Vec2 end{}; int hitTicks = 0; float maxDistAfter = 0.f, lastDist = 0.f; int plannedHits = 0; };
    template <class Move> Run Loop(float ms, float settleMs, Move&& mover)
    {
        Run r; Vec2 prevDir{}; bool hasPrev = false;
        for (float T = 0.f; T < ms; T += 25.f) {
            mover(T);
            in.hasPrevDir = hasPrev; in.prevDir = prevDir;
            CoreOutput o; Solve(in, o);
            if (o.best.valid && o.best.hitCount) ++r.plannedHits;
            if (std::getenv("FOLLOW_TRACE") && T < 1500.f) std::printf("       T %.0f pos (%.2f,%.2f) decision %d move %d dir (%.2f,%.2f) hits %d total %.1f follow %.0f range %.1f goal %.1f\n", T, in.player.x, in.player.y, int(o.decision), int(o.move), o.dir.x, o.dir.y, o.best.hitCount, o.best.cost.total, o.best.cost.follow, o.best.cost.range, o.best.cost.goal);
            const Vec2 next = o.move ? StepMove(*grid, in.player, Mul(o.dir, kSpeed * 25.f), true) : in.player;
            for (int i = 0; i < snap->zoneCount; ++i) if (Len(Sub(next, snap->zones[i].c)) < snap->zones[i].r) ++r.hitTicks;
            if (LenSq(o.dir) > 0.f) { prevDir = o.dir; hasPrev = true; }
            // the kept plan, as the DLL feeds it back (ComplexAD.cpp; sim.cpp)
            in.hasPrevPlan = o.best.valid && o.decision != Decision::Intent;
            if (o.commitValid) { std::copy_n(o.commitPlan, kSegments, in.prevPlan); in.prevPlanPhaseMs = o.commitPhaseMs; } else { std::copy_n(o.best.dir, kSegments, in.prevPlan); in.prevPlanPhaseMs = 0.f; }
            in.player = next;
            r.lastDist = snap->anchor.has ? Len(Sub(in.player, snap->anchor.pos)) : -1.f;
            if (T >= settleMs) r.maxDistAfter = std::max(r.maxDistAfter, r.lastDist);
        }
        r.end = in.player; return r;
    }
};

int follow_checks()
{
    SetCores(1);
    using Follow::NameMatches;
    // ── name matching ───────────────────────────────────────────────────────────────────────────────────────
    check(NameMatches("SampleHero", "SAMPLEHERO") && NameMatches("SAMPLEHERO", "samplehero"), "name: letter case is ignored");
    check(NameMatches("SampleHero,1a2b", "samplehero") && NameMatches("SampleHero,x,y", "SAMPLEHERO"), "name: a \",xxxx\" tag after the object's name is not part of it");
    check(NameMatches("SampleHero", "samplehero,tag"), "name: nor a tag after the wanted name");
    check(!NameMatches("SampleHero", "Sample") && !NameMatches("Sample", "SampleHero") && !NameMatches("xSampleHero", "SampleHero"), "name: a part of a name does not match (no substring, no prefix)");
    check(!NameMatches("SampleHero", "") && !NameMatches("", "") && !NameMatches("", "a") && !NameMatches(nullptr, "a") && !NameMatches("a", nullptr) && !NameMatches(",tag", ",tag"), "name: an empty name matches nothing");
    check(NameMatches(" SampleHero ", "SampleHero") && !NameMatches("Samp lehero", "SampleHero"), "name: blanks around it are dropped, blanks inside are not");

    // ── which anchor ────────────────────────────────────────────────────────────────────────────────────────
    {
        Goal lantern = Follow::LanternAnchor({ 90.f, 90.f }, {}, false, {}, false);
        Goal a = lantern;
        const bool f = Follow::Select(a, true, true, { 104.f, 100.f }, 3.f);
        check(f && a.pos.x == 104.f && a.pos.y == 100.f && a.radius == 3.f && a.vel.x == 0.f && a.vel.y == 0.f, "anchor: follow active and the player found: the player's position, radius 3, no velocity, in place of the lantern");
        a = lantern;
        check(!Follow::Select(a, true, false, {}, 3.f) && a.pos.x == 90.f && a.radius == Follow::kLanternNominal, "anchor: the named player is not on the map: no anchor from follow, the lantern stays");
        Goal none{};
        check(!Follow::Select(none, true, false, {}, 3.f) && !none.has, "anchor: the named player is not on the map and nothing else was active: no anchor at all");
        a = lantern;
        check(!Follow::Select(a, false, true, { 104.f, 100.f }, 3.f) && a.pos.x == 90.f, "anchor: followEntityActive false: nothing from follow even with the player in view");
        check(Follow::Radius(0.f) == Follow::kMinRadius && Follow::Radius(3.f) == 3.f && Follow::Radius(-1.f) == Follow::kMinRadius && Follow::Radius(std::nanf("")) == Follow::kDefaultRadius,
              "radius: 0 is floored at 0.05 tile, 3 stays 3, not-a-number is the default 3");
    }
    {   // over the crowd, whatever the crowd setting and the lantern mode
        World w; w.Player({ 106.5f, 100.5f }, 3.f);
        const Plan alone = w.Score({}, {}, {}, {});
        w.snap->crowd.has = true; w.snap->crowd.pos = { 92.5f, 100.5f }; w.snap->crowd.radius = 2.f; w.snap->crowd.weight = 1.f;
        const Plan withCrowd = w.Score({}, {}, {}, {});
        check(alone.cost.follow > 0.f && withCrowd.cost.goal == alone.cost.goal && withCrowd.cost.follow == alone.cost.follow, "anchor: with a followed player the crowd's pull is not charged");
        w.in.settings.crowd = false; w.in.settings.lanternMode = LanternMode::Ignore;
        const Plan off = w.Score({}, {}, {}, {});
        check(off.cost.follow == alone.cost.follow && off.cost.goal == alone.cost.goal, "anchor: follow does not depend on the crowd setting or the lantern mode");
    }

    // ── tier order ──────────────────────────────────────────────────────────────────────────────────────────
    // Player (100.5, 100.5). Followed player 6 tiles north, radius 3. Aim target 6 tiles south, weapon reach 6.5:
    // standing keeps it in reach and stays 3 tiles outside the follow radius; walking north for 600 ms (3.6 tiles)
    // ends inside the radius with the target out of reach.
    {
        World w; w.Aim({ 100.5f, 94.5f }, 6.5f);
        const Plan standNo = w.Score({}, {}, {}, {}), northNo = w.Score(kNorth, kNorth, {}, {});
        check(standNo.hitCount == 0 && northNo.hitCount == 0 && standNo.cost.total < northNo.cost.total && northNo.cost.range > standNo.cost.range + 100.f,
              "no follow: the plan that keeps the target in reach (stand) beats the one that walks out of reach");
        w.Player({ 100.5f, 106.5f }, 3.f);
        const Plan stand = w.Score({}, {}, {}, {}), north = w.Score(kNorth, kNorth, {}, {});
        std::printf("     stand: total %.1f follow %.0f range %.1f goal %.1f | north: total %.1f follow %.0f range %.1f goal %.1f\n",
                    stand.cost.total, stand.cost.follow, stand.cost.range, stand.cost.goal, north.cost.total, north.cost.follow, north.cost.range, north.cost.goal);
        check(stand.hitCount == 0 && north.hitCount == 0 && north.cost.total < stand.cost.total && north.cost.range > stand.cost.range + 100.f,
              "follow: a hit-free plan that ends inside the radius beats a hit-free plan outside it that keeps the target in reach");
        check(stand.cost.follow == Follow::kUnit * (20.f + 12.f) && north.cost.follow > 0.f && north.cost.follow < stand.cost.follow && north.cost.follow < Follow::kLift,
              "follow: stand = 20 levels (2 s outside) + 12 (ends 3 tiles outside); north = only the levels for the time it is still outside");
        // A blast disc across the way north: that plan is now hit.
        w.Disc({ 100.9f, 102.5f }, 1.2f);
        const Plan stand2 = w.Score({}, {}, {}, {}), northHit = w.Score(kNorth, kNorth, {}, {});
        check(stand2.hitCount == 0 && northHit.hitCount > 0 && northHit.cost.follow >= Follow::kLift && stand2.cost.total < northHit.cost.total,
              "follow: a plan with a hit does not beat a hit-free plan, though it ends inside the radius and the other does not");
        check(northHit.cost.total - north.cost.total > Follow::kUnit * 96.f, "follow: a hit outweighs every level the tier can charge (20 + 16 + 60)");
        CoreOutput o; Solve(w.in, o);
        check(o.best.valid && o.best.hitCount == 0 && o.move && o.best.cost.follow < stand2.cost.follow, "follow: the search finds a hit-free way toward the radius around the disc (fewer levels than standing)");
        const World::Run r = w.Loop(4000.f, 3000.f, [](float) {});
        std::printf("     closed loop 4 s around the disc: end (%.2f, %.2f), %.2f tiles from the player followed, ticks inside the disc %d, updates whose plan was hit %d\n", r.end.x, r.end.y, r.lastDist, r.hitTicks, r.plannedHits);
        check(r.hitTicks == 0 && r.lastDist <= 3.f, "follow: closed loop: inside the 3-tile radius within 3 s, never inside the disc");
        // Keys held: the tier is off (keys correct the bot as before).
        World k; k.Aim({ 100.5f, 94.5f }, 6.5f); k.Player({ 100.5f, 106.5f }, 3.f);
        k.in.hasIntent = true; k.in.intent = { 1.f, 0.f };
        const Plan keyed = k.Score({}, {}, {}, {});
        check(keyed.cost.follow == 0.f && keyed.cost.goal > 0.f, "follow: with keys held no tier is charged, only the soft slope");
    }
    {   // inside the radius: nothing charged, the target tier decides as before
        World w; w.Aim({ 100.5f, 94.5f }, 6.5f); w.Player({ 100.5f, 102.5f }, 3.f);
        const Plan stand = w.Score({}, {}, {}, {});
        check(stand.cost.follow == 0.f && stand.cost.goal == 0.f, "follow: inside the radius the tier and the slope charge nothing");
        const World::Run r = w.Loop(2000.f, 0.f, [](float) {});
        check(r.maxDistAfter <= 3.f, "follow: inside the radius with the target in reach: the player stays inside it");
    }
    {   // radius 0 and a moving player
        World w; w.Player({ 100.5f, 105.5f }, 0.f);
        const World::Run r = w.Loop(3000.f, 2000.f, [](float) {});
        std::printf("     radius 0, player followed standing 5 tiles away: after 2 s at most %.3f tiles from it (end %.3f)\n", r.maxDistAfter, r.lastDist);
        check(r.maxDistAfter <= 0.30f, "radius 0: on the player (within 0.30 tile: two 25 ms steps at 6 tiles/s) from 2 s on");
        World m; Vec2 at{ 100.5f, 104.5f };
        const World::Run rm = m.Loop(6000.f, 2000.f, [&](float T) { at = { 100.5f + 0.004f * T, 104.5f }; m.Player(at, 3.f); });   // walks east at 4 tiles/s
        std::printf("     radius 3, player followed walking at 4 tiles/s: after 2 s at most %.2f tiles from its position of that frame\n", rm.maxDistAfter);
        check(rm.maxDistAfter <= 3.3f, "radius 3, moving player: kept within the radius (one update of its walk, 0.1 tile, + one step of ours)");
    }

    // ── lantern ─────────────────────────────────────────────────────────────────────────────────────────────
    {
        const Vec2 drawn{ 120.f, 130.f }, vel{ 0.003f, -0.001f }, tick{ 120.5f, 129.8f };
        int src = -1;
        Goal g = Follow::LanternAnchor(drawn, vel, false, {}, false, &src);
        check(g.pos.x == drawn.x && g.pos.y == drawn.y && g.vel.x == 0.f && g.vel.y == 0.f && src == 0, "lantern: moving lantern, no tick target held: the anchor is the object's position, no lead, no velocity");
        g = Follow::LanternAnchor(drawn, vel, true, tick, false, &src);
        check(g.pos.x == tick.x && g.pos.y == tick.y && g.vel.x == 0.f && src == 1, "lantern: tick target held: the anchor is the tick target (the server's position this tick), no velocity");
        g = Follow::LanternAnchor(drawn, vel, true, { 0.f, 0.f }, false, &src);
        check(g.pos.x == drawn.x && src == 0, "lantern: an unwritten tick target (0,0) is not used");
        g = Follow::LanternAnchor(drawn, vel, true, { 140.f, 130.f }, false, &src);
        check(g.pos.x == drawn.x && src == 0, "lantern: a tick target more than one tick of travel away (4.5 tiles) is not used");
        g = Follow::LanternAnchor(drawn, vel, true, tick, true, &src);
        check(std::fabs(g.pos.x - (drawn.x + 0.9f)) < 1e-4f && std::fabs(g.pos.y - (drawn.y - 0.3f)) < 1e-4f && g.vel.x == vel.x && src == 2, "legacy lantern policy: position + velocity x 300 ms, velocity kept (release 9)");
        check(Follow::kLanternHealTiles == 2.0f && Follow::kLanternOldDisc == 3.0f, "lantern: radius constant 2.0 (old disc 3.0)");
    }
    {   // the planner's side: 2.0 tiles, the tier, and no walk along the plan
        World w; w.snap->lanternStand = Follow::kLanternHealTiles;   // legacy support radius: these figures are for keeping to the 2.0
        w.Lantern({ 103.0f, 100.5f });   // 2.5 tiles east
        const Plan at25 = w.Score({}, {}, {}, {});
        check(at25.cost.follow == Follow::kUnit * (20.f + 2.f) && at25.cost.goal > 0.f, "lantern: standing 2.5 tiles from it is outside the rule (20 levels of time + 2 quarter tiles at the end)");
        w.Lantern({ 102.4f, 100.5f });            // 1.9 tiles
        const Plan at19 = w.Score({}, {}, {}, {});
        check(at19.cost.follow == 0.f && at19.cost.goal == 0.f, "lantern: standing 1.9 tiles from it costs nothing");
        w.Lantern({ 102.4f, 100.5f }, { 0.003f, 0.f });   // the same, with a velocity left in the snapshot
        const Plan moving = w.Score({}, {}, {}, {});
        check(moving.cost.follow == 0.f && moving.cost.goal == 0.f && moving.cost.total == at19.cost.total, "lantern: its velocity moves nothing along the plan (same cost as a lantern standing there)");
        w.in.settings.crowd = false;
        w.Lantern({ 103.0f, 100.5f });
        const Plan crowdOff = w.Score({}, {}, {}, {});
        check(crowdOff.cost.follow == 0.f && crowdOff.cost.goal == 0.f, "lantern: complexadCrowd off: no lantern tier, no pull");
        w.in.settings.crowd = true;
        // legacy lantern policy
        w.snap->lanternRuleOld = true;
        const Plan old25 = w.Score({}, {}, {}, {});
        check(old25.cost.follow == 0.f && old25.cost.goal == 0.f, "legacy lantern policy: 2.5 tiles is inside the 3.0 disc, no tier");
        w.Lantern({ 103.9f, 100.5f });            // 3.4 tiles
        const Plan old34 = w.Score({}, {}, {}, {});
        check(old34.cost.follow == 0.f && old34.cost.goal > 0.f, "legacy lantern policy: 3.4 tiles is outside the 3.0 disc: the soft cost only");
        w.Lantern({ 102.4f, 100.5f }, { 0.003f, 0.f });   // 1.9 tiles, walking away at 3 tiles/s: 6 tiles further after 2 s
        const Plan oldMoving = w.Score({}, {}, {}, {});
        check(oldMoving.cost.goal > 0.f, "legacy lantern policy: the lantern is walked along the plan by its velocity (release 9)");
        w.snap->lanternRuleOld = false;
    }
    {   // rel-64: the place to stand is 0.5 tiles from it (the Healing's reach stays 2.0)
        World w; check(w.snap->lanternStand == Follow::kLanternStandTiles && Follow::kLanternHealTiles == 2.f, "lantern: the plan keeps closer than the healing reach by default");
        const float r0 = w.snap->lanternStand;
        w.Lantern({ 102.4f, 100.5f });            // 1.9 tiles: in the light, not at the place to stand
        const Plan at19 = w.Score({}, {}, {}, {});
        check(at19.cost.follow == 0.f && at19.cost.goal > 0.f, "lantern: standing 1.9 tiles from it is healed: no tier, only the soft pull to the place to stand");
        w.Lantern({ 100.5f + r0 * 0.8f, 100.5f });
        const Plan in = w.Score({}, {}, {}, {});
        check(in.cost.follow == 0.f && in.cost.goal == 0.f, "lantern: inside it nothing is charged");
        World still; still.Lantern({ 105.5f, 100.5f }); const World::Run rs = still.Loop(4000.f, 1500.f, [](float) {});
        std::printf("     lantern standing 5 tiles away: from 1.5 s on at most %.2f tiles from it\n", rs.maxDistAfter);
        check(rs.maxDistAfter <= r0 + 0.05f, "lantern standing: at the place to stand and no way out of it again");
        World m; float worst = 0.f; const World::Run rm = m.Loop(6000.f, 1500.f, [&](float T) { const float n = std::floor(T / 200.f); const Vec2 at{ 103.5f + 0.39f * n, 100.5f }; m.Lantern(at); if (T >= 1500.f) worst = std::max(worst, Len(Sub(at, m.in.player))); });
        std::printf("     lantern stepping 0.39 tiles a tick (session 30824): at most %.2f tiles from it, %.2f at a new step\n", rm.maxDistAfter, worst);
        check(worst <= 1.2f, "lantern walking: a new step finds the player well inside the 2.0");
    }
    {   // lantern tier against the aim target, and a hit
        World w; w.Aim({ 100.5f, 94.5f }, 6.5f); w.Lantern({ 100.5f, 105.5f });   // lantern 5 tiles north: 3 outside
        const Plan stand = w.Score({}, {}, {}, {}), north = w.Score(kNorth, kNorth, {}, {});
        check(north.hitCount == 0 && stand.hitCount == 0 && north.cost.total < stand.cost.total && north.cost.range > stand.cost.range + 100.f,
              "lantern (complexadCrowd on): a hit-free plan into the 2.0 radius beats a hit-free plan that stays out with the target in reach");
        w.snap->lanternRuleOld = true;
        const Plan standOld = w.Score({}, {}, {}, {}), northOld = w.Score(kNorth, kNorth, {}, {});
        check(standOld.cost.follow == 0.f && northOld.cost.follow == 0.f && standOld.cost.total < northOld.cost.total, "legacy lantern policy: the same two plans rank as in release 9 (target in reach first)");
        w.snap->lanternRuleOld = false;
        w.Disc({ 100.9f, 102.5f }, 1.2f);
        const Plan northHit = w.Score(kNorth, kNorth, {}, {}), stand2 = w.Score({}, {}, {}, {});
        check(northHit.hitCount > 0 && stand2.hitCount == 0 && stand2.cost.total < northHit.cost.total, "lantern: a plan with a hit does not beat a hit-free plan outside the radius");
        const World::Run r = w.Loop(4000.f, 3000.f, [](float) {});
        std::printf("     lantern closed loop 4 s around the disc: %.2f tiles from the lantern, ticks inside the disc %d\n", r.lastDist, r.hitTicks);
        check(r.hitTicks == 0 && r.lastDist <= 2.0f, "lantern: closed loop: inside 2.0 tiles within 3 s, never inside the disc");
    }
    {   // Not a pass/fail line: a disc centred exactly on the straight line to the anchor (both ways round are equal).
        for (int old = 0; old < 2; ++old) {
            World w; w.Lantern({ 100.5f, 106.5f }); w.snap->lanternRuleOld = old != 0; w.Disc({ 100.5f, 102.5f }, 1.2f);
            const World::Run r = w.Loop(4000.f, 3000.f, [](float) {});
            std::printf("INFO disc exactly on the line to the lantern (6 tiles away), %s rule: after 4 s %.2f tiles from it, end (%.2f, %.2f), ticks inside the disc %d\n",
                        old ? "release 9 (legacy lantern policy)" : "new", r.lastDist, r.end.x, r.end.y, r.hitTicks);
        }
    }
    std::printf("TOTAL passed %d failed %d\n", passed, failed);
    return failed ? 1 : 0;
}
