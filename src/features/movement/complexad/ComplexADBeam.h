#pragma once
#include "ComplexADTypes.h"

// A beam translates with its recorded origin. Its direction and length are
// constant for the current snapshot. Work in the beam's frame of reference.
namespace ComplexAD::Beam {

inline float SegmentDistanceSq(Vec2 p, Vec2 axis, float invLengthSq)
{
    const float t = std::clamp(Dot(p, axis) * invLengthSq, 0.f, 1.f);
    return LenSq(Sub(p, Mul(axis, t)));
}

struct Shape {
    Vec2 axis{};
    float invLengthSq = 0.f;

    explicit Shape(Vec2 v = {}) : axis(v)
    {
        const float l2 = LenSq(v);
        if (l2 > 1e-9f) invLengthSq = 1.f / l2;
    }

    float DistanceSq(Vec2 p) const { return SegmentDistanceSq(p, axis, invLengthSq); }

    float SweepSq(Vec2 a, Vec2 b) const
    {
        const float ta = Dot(a, axis) * invLengthSq;
        const float tb = Dot(b, axis) * invLengthSq;
        const float ca = Cross(a, axis);
        const float cb = Cross(b, axis);
        const bool crosses = (ca <= 0.f && cb >= 0.f) || (ca >= 0.f && cb <= 0.f);
        if (ta >= 0.f && ta <= 1.f && tb >= 0.f && tb <= 1.f && invLengthSq > 0.f) {
            // The whole step projects onto the interior of the segment.
            return crosses ? 0.f : std::min(ca * ca, cb * cb) * invLengthSq;
        }
        if (crosses && ca != cb) {
            const float t = ta + (tb - ta) * (ca / (ca - cb));
            if (t >= 0.f && t <= 1.f) return 0.f;
        }
        // Disjoint segments attain the minimum at an endpoint of either one.
        const Shape path(Sub(b, a));
        return std::min(std::min(DistanceSq(a), DistanceSq(b)),
                        std::min(path.DistanceSq(Mul(a, -1.f)), path.DistanceSq(Sub(axis, a))));
    }
};

// The capsule is convex, so each row has at most one span. Rasterizing by
// cell centres avoids sampling holes and charging one laser several times.
// Work is bounded by the grid size even for a long, mostly off-screen beam.
template<int Side>
struct Rows {
    static_assert(Side < 256);
    struct Span { uint8_t lo, end; };
    Span span[Side];
    int first, end;
    Vec2 origin;

    void Build(Vec2 a, const Shape& shape, float radius, float cell)
    {
        origin = a;
        const Vec2 b = Add(a, shape.axis);
        const auto index = [cell](float v) {
            return static_cast<int>(std::clamp(v / cell, 0.f, static_cast<float>(Side)));
        };
        first = index(std::min(a.y, b.y) - radius);
        end = std::min(Side, index(std::max(a.y, b.y) + radius) + 1);
        const int x0 = index(std::min(a.x, b.x) - radius);
        const int x1 = std::min(Side, index(std::max(a.x, b.x) + radius) + 1);
        const float r2 = radius * radius;
        for (int y = first; y < end; ++y) {
            const float dy = (y + 0.5f) * cell - a.y;
            const auto outside = [&](int x) {
                return shape.DistanceSq({ (x + 0.5f) * cell - a.x, dy }) > r2;
            };
            int lo = x0, hi = x1;
            while (lo < hi && outside(lo)) ++lo;
            while (hi > lo && outside(hi - 1)) --hi;
            span[y] = { static_cast<uint8_t>(lo), static_cast<uint8_t>(hi) };
        }
    }
};

// One search at a time under the solver mutex. Clear only the validity bits
// between solves. A moving beam invalidates its own raster on translation.
template<int Side>
class Cache {
    Rows<Side> rows_[kMaxProjectiles];
    bool valid_[kMaxProjectiles];
public:
    void Reset(int count) { std::fill_n(valid_, count, false); }

    const Rows<Side>& Get(int i, Vec2 pos, const Projectile& p, float radius, float cell)
    {
        auto& rows = rows_[i];
        if (!valid_[i] || pos.x != rows.origin.x || pos.y != rows.origin.y) {
            rows.Build(pos, Shape(Mul(p.beamDir, p.beamLen)), radius, cell);
            valid_[i] = true;
        }
        return rows;
    }
};
} // namespace ComplexAD::Beam
