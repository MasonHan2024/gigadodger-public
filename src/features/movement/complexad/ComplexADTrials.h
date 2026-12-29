#pragma once
#include <atomic>
#include <cstdint>

// Session-only. UI writes one request. The update thread reads it once per
// snapshot and all copies, retries and recorder entries use that same ID.
namespace ComplexAD::Trials {
enum Mode : uint8_t { Base, Micro, Side, Early, Smooth, FreeTurn, Blend, SteadyMicro, Count };
struct Spec { const char* name; const char* help; bool quarter=false, lateral=false; };
inline constexpr Spec specs[] = {
    {"A  Current settings", "Run the normal planner with your existing settings."},
    {"B  Micro steps", "Add eight quarter-speed first moves. Full speed stays available.",true},
    {"C  Half-speed turns", "Try eight half-speed directions on later segments.",false,true},
    {"D  Early turn", "Plan a 75 ms first segment. Keep the same total horizon."},
    {"E  Smoother starts", "Prefer continuing the previous heading on the first segment."},
    {"F  Free turns", "Remove the cost of turning between planned segments."},
    {"G  Micro + turns", "Combine B and C. More choices can consume more of the solve budget.",true,true},
    {"H  Steady micro", "Try small opening steps and prefer the current heading. Keep stops, full speed and automatic early turns.",true}
};
static_assert(sizeof(specs)/sizeof(*specs)==Count);
inline Mode Decode(unsigned id) {return id<Count ? static_cast<Mode>(id) : Base;}
inline std::atomic<unsigned> requested{Base}, applied{Base};
template<class Input,class Scene>
inline void Configure(unsigned request,Input& in,Scene& fresh) {
    const Mode m=Decode(request);
    in.trialId=static_cast<uint8_t>(m);
    if (m==Early) in.firstLegSteps=3;
    if (m==Smooth || m==SteadyMicro) fresh.smoothFirstOff=false;
    if (m==FreeTurn) fresh.smoothBetweenOff=true;
}
template<class Add> inline void Extra(unsigned id,bool first,int count,Add add) {
    const auto& mode=specs[Decode(id)];
    if (!(first ? mode.quarter : mode.lateral)) return;
    for(int h=0;h<count;h+=2) add(h, first ? 0.25f : 0.5f);
}
} // namespace ComplexAD::Trials
