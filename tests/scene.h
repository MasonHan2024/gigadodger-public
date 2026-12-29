#pragma once
#include "features/movement/complexad/ComplexADCore.cpp"
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>
using namespace ComplexAD;
using namespace ComplexAD::Core;
static int passed = 0, failed = 0;
static void check(bool ok, const char* m) { std::printf("%s %s\n", ok ? "PASS" : "FAIL", m); ok ? ++passed : ++failed; }
static std::unique_ptr<Snapshot> S = std::make_unique<Snapshot>(); static std::unique_ptr<Grid> G = std::make_unique<Grid>();
static void Clear(float cx = 50.f, float cy = 50.f) { *S = Snapshot{}; S->steps = 128; G->tx0 = (int)cx - 32; G->ty0 = (int)cy - 32; G->valid = true; for (auto& b : G->flags) b = kTileKnown; }
static int Shot(Vec2 p, Vec2 v, float damage, float bornMs = 0.f, float lifeMs = 3200.f, float hold = 0.f)
{
    const int i = S->projectileCount++; Projectile& o = S->projectiles[i]; o = Projectile{}; o.id = i + 1; o.half = o.truthHalf = .5f; o.hitCost = DamageCost(damage, false, 0.f, 900.f, 900.f); o.speed = Len(v); o.paralyseMs = hold;
    o.firstStep = (int)(bornMs / kStepMs); o.lastStep = std::min(S->steps, (int)((bornMs + lifeMs) / kStepMs));
    for (int k = o.firstStep; k <= o.lastStep; ++k) S->shotPos[k][i] = Add(p, Mul(v, k * kStepMs - bornMs));
    FinalizeProjectile(*S, i); return i;
}
static CoreInput In(Vec2 p, float speed = .0075f) { AnnotateGrid(*G); CoreInput in{}; in.snap = S.get(); in.grid = G.get(); in.player = p; in.speed = speed; in.hp = in.maxHp = 900.f; in.updateMs = 16.f; in.settings.horizonMs = 2000.f; in.settings.narrowPressure = true; return in; }
