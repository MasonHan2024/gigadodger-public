#pragma once
#include <algorithm>
#include <cmath>

namespace ComplexAD::ZonePad {

// Host builds: /DCOMPLEXAD_AOE_PAD_OLD compiles the R11g values in as the default.
#ifdef COMPLEXAD_AOE_PAD_OLD
constexpr bool kOldDefault = true;
#else
constexpr bool kOldDefault = false;
#endif

constexpr float kOldHelperBlast = 0.3f;    // hidden helper that blasts where it stands
constexpr float kOldPulse       = 0.25f;   // periodic / rolling pulse around a source
constexpr float kOldWarnRing    = 0.6f;    // ring or cluster of warning marks
constexpr float kOldWarnMark    = 0.6f;    // single warning mark, with a floor of kOldWarnMarkMin
constexpr float kOldWarnMarkMin = 1.0f;
constexpr float kOldBomb        = 0.4f;    // keep-out of a moving non-shooter that blasts
constexpr float kOldBand        = 0.6f;    // soft cost outside a zone's edge

inline float Helper(float blast, bool old)   { return blast + (old ? kOldHelperBlast : 0.f); }
inline float Pulse(float radius, bool old)   { return radius + (old ? kOldPulse : 0.f); }
inline float WarnRing(float rMean, bool old) { return rMean + (old ? kOldWarnRing : 0.f); }
// A single mark: its own half size. Only a mark whose size is unknown keeps the old 1-tile guess.
inline float WarnMark(float half, bool old)
{
    if (old) return std::max(kOldWarnMarkMin, half + kOldWarnMark);
    return (std::isfinite(half) && half > 0.f) ? half : kOldWarnMarkMin;
}
inline float Bomb(float blast, bool old)     { return blast + (old ? kOldBomb : 0.f); }
// A strike around a moving object: the zone's centre already moves with the
// object (one zone per time slice), so the radius is the strike's. It used to
// grow by half the distance the object covers in the slice.
inline float FollowSlice(float strikeR, float speedPerMs, float sliceMs, bool old)
{
    return strikeR + (old ? speedPerMs * 0.5f * sliceMs : 0.f);
}
// Width of the soft cost outside a zone (0: none).
inline float Band(bool old)                  { return old ? kOldBand : 0.f; }
// The planning comfort pad (settings.comfortTiles) as applied to zones.
inline float Comfort(float comfortTiles, bool old) { return old ? comfortTiles : 0.f; }

} // namespace ComplexAD::ZonePad
