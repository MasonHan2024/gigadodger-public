// Included in the core's private namespace. SolveFull owns the reach masks
// until it releases g_solveMutex. No route is reused between observations.
namespace ReefRoute
{
float AirDistance(const Snapshot &s, Vec2 p)
{
    float d2 = LenSq(Sub(s.air.pos, p));
    for (int i = 0; i < s.reefVentCount; ++i)
        d2 = std::min(d2, LenSq(Sub(s.reefVents[i], p)));
    return std::sqrt(d2);
}

// Find a point near any observed vent at the actual plan horizon. Retain
// only points from which a continuation exists. The usual four-second
// endpoint alone can be excellent even when the first two seconds retreat.
bool ThroughAir(const Ctx &ctx, int last, ReachPlan &path, bool axial = false)
{
    const CoreInput &in = *ctx.in;
    const int h = ctx.horizonSteps;
    if (last < h || last > kReachSteps) return false;
    const float cell = axial ? ctx.baseStep : std::min(ctx.baseStep * kReachCellOfStep, 0.3f);
    constexpr int mid = kReachSide / 2;
    const auto point = [&](int i, int j) {
        return Add(in.player, Mul(Vec2{float(i - mid), float(j - mid)}, cell));
    };
    // At the horizon require actual refill range, even during reserve.
    // Do not steer toward a partial route ending on the wrong side of a wall.
    constexpr float ventRadius = 0.5f;
    ReachMap vents{};
    const Vec2 org = Sub(point(0, 0), {cell * .5f, cell * .5f});
    for (int i = 0; i < ctx.s->reefVentCount; ++i)
        ReachDisc(vents, cell, Sub(ctx.s->reefVents[i], org), ventRadius);

    // Walk the reach masks backwards. Each retained cell has a next step,
    // through a vent at h and out through the available tail. The default
    // reach route is already copied out, so no second time grid is needed.
    // Account for the far end of a moving blast's display lead as well as
    // the centre drawn by FindReach. RunReach still checks the full capsule.
    last = std::min(last, ctx.totalSteps);
    constexpr int dwell = 8; // 200 ms in refill range with a way to continue
    if (last < h + dwell) return false;
    ReachMap blocked{}, grown{};
    for (int k = last; k >= 1; --k)
    {
        if ((k & 15) == 0 && Expired(in)) return false;
        if (k == last || k * kStepMs < kEnemyLeadCapMs)
        {
            blocked = {};
            const float lead = std::min(k * kStepMs, kEnemyLeadCapMs);
            for (int i = 0; in.settings.avoidEnemies && i < ctx.s->enemyCount; ++i)
            {
                const Enemy &e = ctx.s->enemies[i];
                const float r = std::max(e.contact, e.keepout);
                if (EstimatedRadius(e) || !(r > 0.f)) continue;
                Vec2 ahead = Mul(e.vel, kEnemyDisplayLagMs);
                const float len = Len(ahead);
                if (!(len > 0.f) || (ctx.s->shotPadOld && len < kReachMarginTiles)) continue;
                if (len > kEnemyLagCapTiles) ahead = Mul(ahead, kEnemyLagCapTiles / len);
                const Vec2 at = Add(e.pos, Mul(e.vel, lead));
                ReachDisc(blocked, cell, Sub(Add(at, ahead), org), r + (ctx.s->shotPadOld ? kReachMarginTiles : 0.f));
            }
        }
        if (k < last) ReachGrow(g_reach[k + 1], grown, axial);
        bool any = false;
        for (int j = 0; j < kReachSide; ++j)
            for (int w = 0; w < kReachWords; ++w)
            {
                auto &mask = g_reach[k].r[j].w[w];
                if (k < last) mask &= grown.r[j].w[w];
                if (k >= h && k <= h + dwell) mask &= vents.r[j].w[w];
                mask &= ~blocked.r[j].w[w];
                any |= mask != 0;
            }
        if (!any) return false;
    }
    // Find the earliest visit compatible with that continuation. Otherwise
    // the greedy walk can aim at the blocked nearest vent until the last
    // possible turn, then postpone that turn again on every solve.
    for (int k = 1; k < h; ++k)
    {
        if ((k & 15) == 0 && Expired(in)) return false;
        bool visit = false;
        for (int j = 0; j < kReachSide; ++j)
            for (int w = 0; w < kReachWords; ++w)
                visit |= (g_reach[k].r[j].w[w] & vents.r[j].w[w]) != 0;
        if (!visit) continue;
        for (int j = 0; j < kReachSide; ++j)
            for (int w = 0; w < kReachWords; ++w)
                g_reach[k].r[j].w[w] &= vents.r[j].w[w];
        for (int p = k - 1; p > 0; --p)
        {
            if ((p & 15) == 0 && Expired(in)) return false;
            ReachGrow(g_reach[p + 1], grown, axial);
            for (int j = 0; j < kReachSide; ++j)
                for (int w = 0; w < kReachWords; ++w)
                    g_reach[p].r[j].w[w] &= grown.r[j].w[w];
        }
        break;
    }
    int x = mid, y = mid;
    path.axial = axial;
    path.steps = last;
    for (int k = 1; k <= last; ++k)
    {
        if ((k & 15) == 0 && Expired(in)) return false;
        float cost = 1e30f;
        int nx = -1, ny = -1;
        for (int j = std::max(0, y - 1); j <= std::min(y + 1, kReachSide - 1); ++j)
            for (int i = std::max(0, x - 1); i <= std::min(x + 1, kReachSide - 1); ++i)
            {
                if ((axial && i != x && j != y) || !ReachGet(g_reach[k], i, j)) continue;
                // A route skimming the last legal cell loses the next
                // sidestep. Prefer an open turn when progress is comparable.
                int open = 0;
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx)
                        if ((!axial || !dx || !dy) && i + dx >= 0 && i + dx < kReachSide && j + dy >= 0 && j + dy < kReachSide &&
                            ReachGet(g_reach[k], i + dx, j + dy))
                            ++open;
                const float d = AirDistance(*ctx.s, point(i, j)) + 0.5f * cell * ((axial ? 5 : 9) - open);
                if (d < cost)
                {
                    cost = d;
                    nx = i;
                    ny = j;
                }
            }
        if (nx < 0) return false;
        path.step[k - 1] = Mul(Vec2{float(nx - x), float(ny - y)}, cell / ctx.baseStep);
        x = nx;
        y = ny;
    }
    // Score the opening that will actually be commanded, even on a long update.
    const float dt = in.updateMs > 0.f ? in.updateMs : 50.f;
    const int n = std::clamp(int(std::lround(dt / kStepMs)), 1, std::min(8, h));
    Vec2 opening{};
    for (int i = 0; i < n; ++i)
        opening = Add(opening, path.step[i]);
    std::fill_n(path.step, n, Mul(opening, 1.f / n));
    int at = 0;
    for (int j = 0; j < kSegments; ++j)
    {
        Vec2 sum{};
        for (int i = 0; i < ctx.segSteps[j]; ++i)
            sum = Add(sum, path.step[at++]);
        path.seg[j] = Mul(sum, 1.f / ctx.segSteps[j]);
    }
    path.has = true;
    return true;
}

// Measure the actual clipped and sliding route, including the first turn.
// Charge excursions outside the reserve before the refill alarm. On a
// refill, reward time on any vent and keep a little space for the next turn.
float Exposure(const Ctx &ctx, const Node &n, const ReachPlan *steps)
{
    Plan p;
    ToPlan(n, ctx, p, steps ? steps->step : nullptr);
    float sum = 0.f;
    for (int k = 1; k < p.pathCount; ++k)
    {
        const float outside = std::max(0.f, AirDistance(*ctx.s, p.path[k]) - ctx.s->air.radius);
        const float wall = std::max(0.f, 0.6f - BoundaryRoom(*ctx.g, p.path[k]));
        sum += (outside + 2.f * wall) * (k <= 8 ? 2.f : 1.f);
    }
    return sum / ctx.horizonSteps;
}

void Refine(const Ctx &ctx, const ReachPlan &reach, Node &best, const ReachPlan *&steps, ReachPlan &route)
{
    const CoreInput &in = *ctx.in;
    const Snapshot &s = *ctx.s;
    if (!reach.has || Expired(in) || AirDistance(s, best.pos) <= 0.5f) return;
    const float base = Exposure(ctx, best, steps);
    if (base < 0.5f || !ThroughAir(ctx, reach.steps, route, reach.axial) || Expired(in)) return;
    const Node n = RunReach(ctx, g_work[0], route);
    // During the existing urgent refill band allow up to two 100 ms
    // samples of added near/lane cost. RunReach already checks contact.
    const bool urgent = s.reefAir == ReefAir::Refill && s.air.weight >= kAirUrgentHi;
    const float softBudget = (urgent ? 2.f : 1.f) * (kNearPer100 + kLanePer100);
    if (Expired(in) || AirDistance(s, n.pos) > 0.501f || n.hitCount || n.c.hits > 1e-4f || n.c.ground > 1e-4f ||
        (s.shotPadOld && n.minMargin < std::min(best.minMargin, urgent ? kHitSlackTiles : kReachMarginTiles)) ||
        n.c.nearMiss + n.c.lane > best.c.nearMiss + best.c.lane + softBudget)
        return;
    const float gain = base - Exposure(ctx, n, &route);
    if (gain < 0.5f) return;
    // Neither the air deadline nor an estimated proximity charge is a
    // contact. Only trade bounded soft costs after full threat checks.
    const float extra = (n.c.total - n.c.goal) - (best.c.total - best.c.goal);
    if (extra > std::min(kHitBaseCost, gain * (s.reefAir == ReefAir::Refill ? 360.f : 220.f))) return;
    const float dt = FrameMs(in);
    const Vec2 origin = in.hasSafeAnchor && in.hasIntent ? in.safeAnchor : in.player;
    const auto target = [&](Vec2 d) {
        return FrameMove(*ctx.g, in.player, origin, Mul(d, in.speed * dt), true);
    };
    const Vec2 before = target(Command(best, steps, in)), after = target(Command(n, &route, in));
    if (!Standable(*ctx.g, after, true) || (in.settings.avoidEnemies && !PreservesBodies(s, origin, before, after, dt)) ||
        !PreservesShotBoxes(s, origin, before, after, dt) || Expired(in))
        return;
    // A replaced input step can start at the previous endpoint instead
    // of the solver's current position. Check timed zones from there too.
    for (int i = 0; i < s.zoneCount; ++i)
    {
        const Zone &z = s.zones[i];
        if (z.tStartMs > dt || z.tEndMs < 0.f) continue;
        if (z.areaClock == AreaClock::Standard) {
            if (PointSegDist(z.c, origin, after) <= z.r) return;
            continue;
        }
        const float lo = std::max(0.f, z.tStartMs - kStepMs), hi = std::min(dt, z.tEndMs);
        const Vec2 motion = Sub(Mul(Sub(after, origin), 1.f / std::max(dt, .001f)), z.velocityPerMs);
        if (lo <= hi && PointSegDist(z.c, Add(origin, Mul(motion, lo)), Add(origin, Mul(motion, hi))) <= z.r) return;
    }
    best = n;
    steps = &route;
}
} // namespace ReefRoute
