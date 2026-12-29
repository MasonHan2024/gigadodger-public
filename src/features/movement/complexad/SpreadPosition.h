#pragma once
#include "ComplexADCore.h"
#include "features/combat/autoaim/core/Spread.h"

namespace ComplexAD::SpreadPosition {
// A tie-break between routes already simulated through terminal escape.
// No extra range weight, heading, path search or movement command.
inline bool Eligible(const CoreInput& in) {
    if (!in.snap || !in.grid || in.hasIntent || LenSq(in.intent)!=0 || in.prevOverride ||
        !in.settings.safeWalk || !in.settings.respectIntent || !in.settings.avoidEnemies ||
        in.settings.rangeMode==RangeMode::Off || !(in.hp>=.8f*in.maxHp && in.maxHp>0 && in.hp<=in.maxHp) ||
        !(in.speed>0 && in.speed<=.02f && in.updateMs>0 && in.updateMs<=50) || !Finite(in.player)) return false;
    const auto& s=*in.snap;
    const auto& g=*in.grid;
    if (!g.valid || !g.annotated || !g.gameRule || g.hasPush || g.hasTimedHazard || g.hasSpeedMods ||
        s.limited || s.projectileSourceUnavailable || s.projectileCount || s.ownBoxCount || s.zoneCount || s.kogboldBarrage ||
        s.air.has || s.anchor.has || s.crowd.has || s.hole.has || s.hasEmitter ||
        s.reefAir!=ReefAir::Off || s.enemyCount!=1 || s.weakOffer) return false;
    const Target& t=s.target;
    const Enemy& e=s.enemies[0];
    // A first rollout cannot predict the next boss attack. Restrict this
    // experiment to stationary targets outside their own known shot reach.
    return t.has && t.id>0 && t.weight==1 && t.bandLo>0 && t.bandHi>t.bandLo &&
        t.bandHi<=t.maxRange && t.maxRange<=20 && t.spreadRadius>0 && t.spreadRadius<=3 &&
        t.spreadWeapon>0 && t.spreadUntil>std::chrono::steady_clock::now() &&
        e.id==t.id && e.isTarget && !e.lunge && !e.dashing && !e.proximityProxy &&
        e.keepout>=0 && e.caution>=0 && e.contact>=0 && e.shotRange>0 && e.shotSpeed>0 &&
        e.vmax>=0 && e.vmax<=.001f && LenSq(t.vel)==0 && LenSq(e.vel)==0 &&
        Finite(t.pos) && LenSq(Sub(t.pos,e.pos))<1.e-6f;
}

inline bool NoMoreRisk(const Plan& base, const Plan& alt) {
    const CostBreakdown& a=base.cost;
    const CostBreakdown& b=alt.cost;
    return base.valid && alt.valid && !base.hitCount && !alt.hitCount &&
        a.hits==0 && b.hits==0 && a.ground==0 && b.ground==0 && alt.minMargin>=base.minMargin &&
        b.nearMiss<=a.nearMiss && b.lane<=a.lane && b.enemy<=a.enemy && b.terminal<=a.terminal &&
        b.walls<=a.walls && b.space<=a.space && b.goal<=a.goal && b.intent<=a.intent &&
        b.los<=a.los && b.range<=a.range && b.total<=a.total+1.f;
}

// Negative means there is no basis for comparing routes. Zero means a
// known safe endpoint outside the firing band or no predicted contact.
inline float Score(const CoreInput& in, const Plan& plan) {
    if (!Eligible(in) || !plan.valid || plan.hitCount || plan.cost.hits!=0 || plan.cost.ground!=0 ||
        plan.pathCount<2 || plan.pathCount>kMaxPathPoints ||
        !(LenSq(Sub(plan.path[0],in.player))<1.e-6f)) return -1;
    const Grid& grid=*in.grid;
    const Target& t=in.snap->target;
    const Enemy& e=in.snap->enemies[0];
    const auto pattern=Spread::Catalog(t.spreadWeapon);
    if (!pattern.count) return -1;
    const float standOff=std::max({1.5f,t.bandLo,e.contact,e.keepout,e.caution,e.shotRange+.3f});
    bool unknown=false;
    auto flags=[&](int x, int y){
        const auto tile=grid(x,y);
        if (!(tile&Movement::TileOccupancy::kTileKnown)) unknown=true;
        return tile;
    };
    for (int i=0; i<plan.pathCount; ++i) {
        const Vec2 p=plan.path[i];
        const float reserve=e.vmax*(i*kStepMs+1000*pattern.lifetime);
        if (!(std::abs(p.x)<32000 && std::abs(p.y)<32000) || Len(Sub(p,t.pos))<standOff+reserve ||
            !Core::Standable(grid,p,true) || Core::HazardAt(grid,p,i*kStepMs)) return -1;
        if (i>0) {
            const Vec2 prev=plan.path[i-1];
            // Reject slides along unknown boundaries as well as actual hazards.
            auto floor=[&](int x, int y) -> uint8_t {
                return flags(x,y)==Movement::TileOccupancy::kTileKnown ? 1 : 0;
            };
            if (Len(Sub(p,prev))>in.speed*kStepMs+.001f ||
                !Spread::ClearTiles({prev.x,prev.y},{p.x,p.y},floor)) return -1;
        }
    }
    const Vec2 end=plan.path[plan.pathCount-1], delta=Sub(t.pos,end);
    if (Len(delta)>t.bandHi || Len(delta)>pattern.speed*pattern.lifetime) return 0;
    if (!Core::LineOfSight(grid,end,t.pos)) return -1;
    auto clear=[&](Spread::Point a, Spread::Point b, float, float) { return Spread::ClearTiles(a,b,flags); };
    const auto estimate=Spread::Best(pattern,{end.x,end.y},{{t.pos.x,t.pos.y},{0,0},t.spreadRadius},
                                     std::atan2(delta.y,delta.x),clear);
    return unknown ? -1 : estimate.floorDamage();
}
} // namespace ComplexAD::SpreadPosition
