#pragma once
// Distance along a straight path with an optional delay, acceleration ramp and speed clamp.
// Distances are in tiles and times are in seconds.
#include <algorithm>
#include <cmath>

struct ShotMotion {
    bool  known = false;
    float speed = 0.f, accel = 0.f, accelInv = 0.f, delay = 0.f, clamp = 0.f;   // as the client holds them: tiles/s, tiles/s^2, s
    float factor = 1.f;      // the shot's speed factor
    float lifetime = 0.f;    // s, with the lifetime factor

    bool operator==(const ShotMotion&) const = default;

    float WaitEnd() const { return delay / factor; }
    float SpeedGain() const { return ((accelInv > 0.f ? std::max(clamp, speed) : std::min(clamp, speed)) - speed) * factor; }
    float RampSeconds() const { return SpeedGain() * accelInv; }

    float Distance(float t) const
    {
        const float d = t * speed * factor;
        if (accel == 0.f || t < WaitEnd()) return d;
        const float x = t - WaitEnd(), c = SpeedGain(), k = c * accelInv;
        return x > k ? d + k * c * .5f + (x - k) * c : d + x * x * accel * factor * .5f;
    }

    // The flight as pieces of constant speed: the wait, the change of speed in kRamp chords (off the curve by at most
    // SpeedGain * RampSeconds / (8 * kRamp^2): 0.001 tile for +20 tiles/s over 0.2 s), the rest.
    struct Piece { float t0, t1, d0, d1; };
    static constexpr int kRamp = 24, kMaxPieces = kRamp + 2;
    int Pieces(Piece (&out)[kMaxPieces]) const
    {
        int n = 0;
        const float wait = std::clamp(accel == 0.f ? lifetime : WaitEnd(), 0.f, lifetime);
        if (wait > 0.f) out[n++] = { 0.f, wait, 0.f, wait * speed * factor };
        if (!(wait < lifetime)) return n;
        const float ramp = std::max(0.f, RampSeconds()), end = std::min(wait + ramp, lifetime), base = speed * factor;
        const auto on = [&](float x) { return (wait + x) * base + x * x * accel * factor * .5f; };
        for (int i = 0; i < kRamp && end > wait; ++i) {
            const float a = (end - wait) * i / kRamp, b = (end - wait) * (i + 1) / kRamp;
            out[n++] = { wait + a, wait + b, on(a), on(b) };
        }
        if (end < lifetime) {   // the client's own two formulas meet at the end of the ramp only for a factor of 1
            const float last = Distance(lifetime);
            out[n++] = { end, lifetime, last - (lifetime - end) * (base + SpeedGain()), last };
        }
        return n;
    }

    // The first moment the shot can be where a target moving at (vx, vy) tiles/s is: |target(t) - shooter| = Distance(t).
    // Seconds from the shot, the wait included; -1 (and the target's place now) when it cannot within its lifetime.
    float Intercept(float px, float py, float ex, float ey, float vx, float vy, float& aimX, float& aimY) const
    {
        aimX = ex; aimY = ey;
        const float rx = ex - px, ry = ey - py;
        Piece p[kMaxPieces]; const int n = Pieces(p);
        for (int i = 0; i < n; ++i) {
            const float s = (p[i].d1 - p[i].d0) / (p[i].t1 - p[i].t0), h = p[i].t1 - p[i].t0;
            const float x = rx + vx * p[i].t0, y = ry + vy * p[i].t0;
            // u >= 0: |(x, y) + v u|^2 = (d0 + s u)^2
            const float a = vx * vx + vy * vy - s * s, b = 2.f * (x * vx + y * vy - p[i].d0 * s), c = x * x + y * y - p[i].d0 * p[i].d0;
            float u = -1.f;
            if (c <= 0.f) u = 0.f;                                   // already past it (the step between two pieces)
            else if (std::fabs(a) < 1e-5f) { if (b < 0.f) u = -c / b; }
            else {
                const float disc = b * b - 4.f * a * c;
                if (disc >= 0.f) {
                    const float q = -.5f * (b + std::copysign(std::sqrt(disc), b)), r1 = q / a, r2 = q != 0.f ? c / q : -1.f;
                    const float lo = std::min(r1, r2), hi = std::max(r1, r2);
                    u = lo >= 0.f ? lo : hi;
                }
            }
            if (!(u >= 0.f && u <= h)) continue;
            const float t = p[i].t0 + u;
            if (!(t > 0.f)) continue;
            aimX = ex + vx * t; aimY = ey + vy * t;
            return t;
        }
        return -1.f;
    }

    // Does the shot aimed at (ax, ay) come within `radius` of an object moving at (vx, vy) tiles/s in its first `seconds`?
    bool Passes(float px, float py, float ax, float ay, float seconds, float ex, float ey, float vx, float vy, float radius) const
    {
        const float dx = ax - px, dy = ay - py, len = std::sqrt(dx * dx + dy * dy);
        if (!(seconds > 0.f) || !(len > 0.f) || !(radius > 0.f) || !std::isfinite(seconds + ex + ey + vx + vy)) return false;
        const float ux = dx / len, uy = dy / len, side = (ex - px) * uy - (ey - py) * ux, end = side + (vx * uy - vy * ux) * seconds;
        if ((side > radius && end > radius) || (side < -radius && end < -radius)) return false;   // beside the line the whole time
        Piece p[kMaxPieces]; const int n = Pieces(p);
        for (int i = 0; i < n && p[i].t0 < seconds; ++i) {
            const float s = (p[i].d1 - p[i].d0) / (p[i].t1 - p[i].t0), h = std::min(p[i].t1, seconds) - p[i].t0;
            const float rx = px + ux * p[i].d0 - ex - vx * p[i].t0, ry = py + uy * p[i].d0 - ey - vy * p[i].t0;
            const float wx = ux * s - vx, wy = uy * s - vy, ww = wx * wx + wy * wy;
            const float u = ww > 1.e-8f ? std::clamp(-(rx * wx + ry * wy) / ww, 0.f, h) : 0.f;
            const float x = rx + wx * u, y = ry + wy * u;
            if (x * x + y * y <= radius * radius) return true;
        }
        return false;
    }
};
