// Fixed-route experiment in section 2 of the planning note.
// Coordinates use positive y in the direction of the player's movement.
#include "ComplexADCore.h"
#include "ComplexADTrials.h"
#include "features/movement/sensors/TileOccupancy.h"

#include <cmath>
#include <cstdio>
#include <memory>

using namespace ComplexAD;

static void horizontal(Snapshot& scene, int index, int arrival, float y) {
    auto& shot = scene.projectiles[index];
    shot.id = index + 1;
    shot.half = shot.truthHalf = 0.25f;
    shot.speed = 0.01f; // tiles per millisecond
    shot.hitCost = Core::DamageCost(120.f, false, 0.f, 900.f, 900.f);
    shot.lastStep = scene.steps;
    for (int k = 0; k <= scene.steps; ++k)
        scene.shotPos[k][index] = {50.f + (k * kStepMs - arrival) * shot.speed, 50.f + y};
    Core::FinalizeProjectile(scene, index);
}

int main() {
    Core::SetCores(1);
    auto floor = std::make_unique<Grid>();
    floor->valid = true;
    floor->tx0 = floor->ty0 = 18;
    for (auto& cell : floor->flags) cell = Movement::TileOccupancy::kTileKnown;
    Core::AnnotateGrid(*floor);
    bool ok = true;
    for (int first : {100, 175}) {
        auto scene = std::make_unique<Snapshot>();
        scene->steps = kMaxSteps;
        scene->projectileCount = 2;
        scene->exactShots = true;
        horizontal(*scene, 0, first, 0.f);
        horizontal(*scene, 1, 250, 0.75f);
        CoreInput in{};
        in.player = {50.f, 50.f};
        in.speed = 0.0075f;
        in.hp = in.maxHp = 900.f;
        in.settings.horizonMs = 2000.f;
        in.grid = floor.get();
        in.snap = scene.get();
        std::printf("First crossing at %d ms\n", first);
        auto check = [&](const char* label, int firstTicks, float rate,
                         float later, int expected, float at200) {
            in.firstLegSteps = firstTicks; // zero selects the usual 200 ms
            Vec2 dirs[kSegments] = {{0,rate},{0,later},{0,later},{0,later}};
            Plan p{};
            Core::Evaluate(in, dirs, p);
            float travel = p.path[8].y - in.player.y;
            bool match = p.valid && p.pathCount == 81 &&
                         std::fabs(travel - at200) < 0.0001f && p.hitCount == expected;
            std::printf("  %-20s y(200)=%5.3f   contacts=%d  %s\n",
                        label, travel, p.hitCount, match ? "OK" : "MISMATCH");
            ok = ok && match;
        };
        check("Stand", 0, 0, 0, 1, 0);
        check("50 ms tap", 2, 1, 0, 0, 0.375f);
        check("Quarter, then stop", 0, 0.25f, 0, first == 100 ? 1 : 0, 0.375f);
        check("Quarter, then full", 0, 0.25f, 1, first == 100 ? 2 : 1, 0.375f);

        // Let the planner steer freely on the same floor, one preset at a time.
        // A clean candidate is sufficient. Do not lock the search to one heading.
        for (int m = 0; m < Trials::Count; ++m) {
            auto trial = in;
            trial.firstLegSteps = 0;
            trial.updateMs = 16.f;
            trial.settings.narrowPressure = true;
            scene->smoothFirstOff = true;
            scene->smoothBetweenOff = false;
            Trials::Configure(m, trial, *scene);
            CoreOutput out{};
            Core::Solve(trial, out);
            const Plan& p = out.best;
            std::printf("  %c  contacts=%d  command=(%+.4f, %+.4f)  margin=%.6f\n",
                        'A' + m, p.hitCount, out.dir.x, out.dir.y, p.minMargin);
            ok = ok && p.valid && p.hitCount == 0 && std::isfinite(p.minMargin);
        }
    }
    Core::ShutdownWorkers();
    return ok ? 0 : 1;
}
