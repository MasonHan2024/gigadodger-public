#pragma once
#include "ComplexADTypes.h"
namespace ComplexAD::Spacing {
constexpr int Oryx = 0xb133;
constexpr float spinRadius=6.f, centerRadius=.5f, guardMs=350.f;
inline bool Cue(int color,float x,float y) {
    return color==1622002 && std::fabs(x-.75f)<.001f && std::fabs(y-1.f)<.001f;
}
// Scope all evidence to one currently observed Oryx. Animation alone also
// occurs during slow rotations. Never infer which player has aggro.
struct Chase {
    int id=0, slot=-1;
    uint64_t flash=0, pairStart=0, confirmed=0, hint=0;
    void Bind(int next) { if(next!=id || !next) { *this={}; id=next; } }
    static bool Fresh(uint64_t now,uint64_t at,uint64_t ttl) {
        return at && now>=at && now-at<=ttl;
    }
    void Pulse(int owner,uint64_t t) {
        if(!id || owner!=id || t<=flash)return;
        if(Fresh(t,flash,330) && t-flash>=90)hint=t;
        flash=t;
    }
    void Shot(int owner,int kind,uint64_t t) {
        if(!id || owner!=id)return;
        if(kind!=17 && kind!=18 && kind!=47 && kind!=48){
            *this={}; id=owner;return;
        }
        if(Fresh(t,pairStart,90) && ((slot+kind==35 && std::abs(slot-kind)==1) ||
                                     (slot+kind==95 && std::abs(slot-kind)==1)))confirmed=t;
        slot=kind;pairStart=t;
    }
    bool Active(uint64_t now,Vec2 v)const{
        if(!id || !Finite(v))return false;
        const float speed=LenSq(v);
        return Fresh(now,confirmed,670) ||
          (Fresh(now,hint,310) && speed>=.008f*.008f && speed<=.018f*.018f);
    }
};
// Small first-sight disc on the drawn position. It costs proximity, never
// invents a projectile, consumes a projectile slot, or labels an observed hit.
inline void AddCenter(Snapshot& s,Vec2 pos,Vec2 player,float speed) {
    if(!Finite(pos))return;
    const float reach=centerRadius+std::max(.016f,speed)*guardMs;
    if(LenSq(Sub(pos,player))>reach*reach)return;
    if(s.shooterCount<kMaxEnemies){s.shooterCenter[s.shooterCount++]=pos;return;}
    s.limited=true;
    int farthest=-1;float d=LenSq(Sub(pos,player));
    for(int i=0;i<s.shooterCount;i++){
        const float next=LenSq(Sub(s.shooterCenter[i],player));
        if(next>d){d=next;farthest=i;}
    }
    if(farthest>=0)s.shooterCenter[farthest]=pos;
}
inline float Depth(const Snapshot& s,Vec2 a,Vec2 b) {
    float d=centerRadius;
    for(int i=0;i<s.shooterCount;++i){
        const Vec2 p=s.shooterCenter[i];
        if(p.x<std::min(a.x,b.x)-d || p.x>std::max(a.x,b.x)+d ||
           p.y<std::min(a.y,b.y)-d || p.y>std::max(a.y,b.y)+d)continue;
        d=std::min(d,PointSegDist(p,a,b));
    }
    return 1.f-d/centerRadius;
}
inline float Cost(const Snapshot& s,Vec2 a,Vec2 b,float t) {
    float value=0;
    if(t<=guardMs && s.shooterCount){
        const float d=Depth(s,a,b);
        if(d>0)value=12.f+48.f*d;
    }
    if(s.spin.has && t<=650.f){
        const Vec2 at=Add(s.spin.pos,Mul(s.spin.vel,std::min(t,150.f)));
        const float d=std::max(0.f,1.f-Len(Sub(b,at))/spinRadius);
        value=std::max(value,32.f*d*d+8.f*d);
    }
    return value;
}
inline bool HeadingIn(const Snapshot& s,Vec2 a,Vec2 b) {
    for(int i=0;i<s.shooterCount;++i){
        Vec2 p=s.shooterCenter[i];
        if(PointSegDist(p,a,b)<std::min(centerRadius,Len(Sub(a,p)))-.0001f)return true;
    }
    if(!s.spin.has)return false;
    return PointSegDist(s.spin.pos,a,b)<std::min(spinRadius,Len(Sub(a,s.spin.pos)))-.001f;
}
}
