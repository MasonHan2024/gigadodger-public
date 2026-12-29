#pragma once
#include "ComplexADCore.h"
#include "ComplexADFollow.h"
#include "features/movement/sensors/TileOccupancy.h"

namespace ComplexAD::Route {
// The script supplies only the next short corridor leg. Keep steering inside
// the regular solve so immediate threats can always overrule the waypoint.
inline bool Attach(CoreInput& in, Snapshot& sn, Vec2 goal) {
    if (in.hasIntent || sn.anchor.has || sn.spin.has || sn.air.has ||
        !in.settings.safeWalk || !in.grid || !in.grid->valid || in.snap != &sn) return false;
    const Vec2 p = in.player;
    const float dx = goal.x-p.x, dy = goal.y-p.y, d2 = dx*dx + dy*dy;
    if (!std::isfinite(d2) || d2 > 16.f || d2 < .01f ||
        std::abs(p.x)>32768 || std::abs(p.y)>32768) return false;
    const Grid& g = *in.grid;
    const int ax=int(std::floor(p.x)), ay=int(std::floor(p.y));
    const int bx=int(std::floor(goal.x)), by=int(std::floor(goal.y));
    if (ax!=bx && ay!=by) return false;
    for (int i=0;i<=16;++i) {
        const Vec2 q{p.x+dx*(i/16.f),p.y+dy*(i/16.f)};
        const int x=int(std::floor(q.x))-g.tx0, y=int(std::floor(q.y))-g.ty0;
        if (x<0 || y<0 || x>=kGridSide || y>=kGridSide) return false;
        const auto f=g.flags[y*kGridSide+x];
        using namespace Movement::TileOccupancy;
        if (!(f & kTileKnown) || (f & (kTileBlocked|kTileFullOcc|kTileDamaging)) ||
            !Core::Standable(g,q,true)) return false;
    }
    sn.anchor = Follow::PlayerAnchor(goal,.16f);
    sn.anchorFollow = true;
    in.settings.rangeMode = RangeMode::Off;
    in.settings.crowd = false;
    // A lateral command into a wall can look as cheap as walking the
    // corridor when wall clearance is disabled. Keep its cost on this leg.
    in.settings.wallRoom = true;
    return true;
}
}
