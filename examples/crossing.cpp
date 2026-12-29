// A horizontal shot crosses the starting point 300 ms into a 2 s plan.
#include "ComplexADCore.h"
#include "ComplexADTrials.h"
#include "features/movement/sensors/TileOccupancy.h"

#include <algorithm>
#include <cstdio>
#include <memory>

int main() {
    using namespace ComplexAD;
    Core::SetCores(1);
    auto scene = std::make_unique<Snapshot>();
    auto floor = std::make_unique<Grid>();
    floor->valid = true;
    floor->tx0 = floor->ty0 = 18;
    for (auto& cell : floor->flags) cell = Movement::TileOccupancy::kTileKnown;
    Core::AnnotateGrid(*floor);

    CoreInput input{};
    input.player = {50.f, 50.f};
    input.speed = 0.0075f;   // 7.5 tiles per second
    input.hp = input.maxHp = 900.f;
    input.updateMs = 16.f;
    input.settings.horizonMs = 2000.f;
    input.settings.narrowPressure = true;
    input.snap = scene.get();
    input.grid = floor.get();
    scene->steps = kMaxSteps;
    scene->projectileCount = 1;
    auto& shot = scene->projectiles[0];
    shot.id = 1;
    shot.half = shot.truthHalf = 0.5f;
    shot.speed = 0.01f;
    shot.hitCost = Core::DamageCost(120.f, false, 0.f, input.hp, input.maxHp);
    shot.lastStep = scene->steps;
    for (int i = 0; i <= scene->steps; ++i)
        scene->shotPos[i][0] = {47.f + i * kStepMs * shot.speed, 50.f};
    Core::FinalizeProjectile(*scene, 0);

    Vec2 still[kSegments]{};
    Plan baseline{};
    Core::Evaluate(input, still, baseline);
    std::printf("Stay put     %d predicted contact(s)\n", baseline.hitCount);
    bool ok = baseline.hitCount == 1;
    for (int mode = 0; mode < Trials::Count; ++mode) {
        input.firstLegSteps = 0;
        scene->smoothFirstOff = true;
        scene->smoothBetweenOff = false;
        Trials::Configure(mode, input, *scene);
        CoreOutput result{};
        Core::Solve(input, result);
        std::printf("%-22s  contacts %d   first direction (%+.3f, %+.3f)\n",
                    Trials::specs[mode].name, result.best.hitCount, result.dir.x, result.dir.y);
        ok = ok && result.best.valid && result.best.hitCount == 0 && result.move;
    }
    Core::ShutdownWorkers();
    return ok ? 0 : 1;
}
