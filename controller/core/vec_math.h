#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace fh {

constexpr double kPi = 3.14159265358979323846;

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
};

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator*(double s, Vec3 a) { return {a.x * s, a.y * s, a.z * s}; }
inline double Dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double LengthSq(Vec3 a) { return Dot(a, a); }
inline double Length(Vec3 a) { return std::sqrt(Dot(a, a)); }
inline Vec3 Cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline Vec3 Normalize(Vec3 a, Vec3 fallback = {0.0, 0.0, -1.0}) {
    const double len = Length(a);
    return (std::isfinite(len) && len > 1e-7) ? (a * (1.0 / len)) : fallback;
}
inline Vec3 FromFloat3(const float p[3]) { return {p[0], p[1], p[2]}; }

struct Quat {
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
    Quat Conjugate() const { return {w, -x, -y, -z}; }
};

inline double QuatDot(Quat a, Quat b) { return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z; }

inline Quat Normalize(Quat q) {
    const double n = std::sqrt(QuatDot(q, q));
    return (std::isfinite(n) && n > 1e-8) ? Quat{q.w / n, q.x / n, q.y / n, q.z / n} : Quat{};
}

inline Quat operator*(Quat a, Quat b) {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}

inline Vec3 Rotate(Quat q, Vec3 v) {
    const Vec3 u{q.x, q.y, q.z};
    const double s = q.w;
    return u * (2.0 * Dot(u, v)) + v * (s * s - Dot(u, u)) + Cross(u, v) * (2.0 * s);
}

inline double AngleBetween(Quat a, Quat b) {
    const double d = std::clamp(std::abs(QuatDot(a, b)), 0.0, 1.0);
    return 2.0 * std::acos(d);
}

inline Quat Nlerp(Quat from, Quat to, double t) {
    t = std::clamp(t, 0.0, 1.0);
    if (QuatDot(from, to) < 0.0) to = {-to.w, -to.x, -to.y, -to.z};
    return Normalize(Quat{
        from.w + (to.w - from.w) * t,
        from.x + (to.x - from.x) * t,
        from.y + (to.y - from.y) * t,
        from.z + (to.z - from.z) * t
    });
}

// Orthonormal basis -> Quaternion (local +X = right, +Y = up, +Z = back; SteamVR forward = -Z).
inline Quat QuatFromBasis(Vec3 right, Vec3 up, Vec3 back) {
    const double m00 = right.x, m01 = up.x, m02 = back.x;
    const double m10 = right.y, m11 = up.y, m12 = back.y;
    const double m20 = right.z, m21 = up.z, m22 = back.z;
    const double trace = m00 + m11 + m22;
    Quat q{};
    if (trace > 0.0) {
        const double s = 0.5 / std::sqrt(trace + 1.0);
        q = {0.25 / s, (m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s};
    } else if (m00 > m11 && m00 > m22) {
        const double s = 2.0 * std::sqrt(1.0 + m00 - m11 - m22);
        q = {(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s};
    } else if (m11 > m22) {
        const double s = 2.0 * std::sqrt(1.0 + m11 - m00 - m22);
        q = {(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s};
    } else {
        const double s = 2.0 * std::sqrt(1.0 + m22 - m00 - m11);
        q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s};
    }
    return Normalize(q);
}

// Builds a rotation whose local -Z points along `forward` and whose +Y stays close to `upHint`.
inline Quat QuatFromForward(Vec3 forward, Vec3 upHint = {0.0, 1.0, 0.0}) {
    const Vec3 fwd = Normalize(forward, {0.0, 0.0, -1.0});
    const Vec3 back = fwd * -1.0;
    Vec3 right = Cross(upHint, back);
    if (LengthSq(right) < 1e-6) {
        right = Cross(Vec3{1.0, 0.0, 0.0}, back);
        if (LengthSq(right) < 1e-6) right = Cross(Vec3{0.0, 0.0, 1.0}, back);
    }
    right = Normalize(right, {1.0, 0.0, 0.0});
    const Vec3 up = Normalize(Cross(back, right), {0.0, 1.0, 0.0});
    return QuatFromBasis(right, up, back);
}

struct Pose3D {
    Vec3 pos{};
    Quat rot{};
};

inline Pose3D TransformPose(Pose3D parent, Pose3D local) {
    return {parent.pos + Rotate(parent.rot, local.pos), Normalize(parent.rot * local.rot)};
}

inline Vec3 TransformPoint(Pose3D parent, Vec3 localPt) {
    return parent.pos + Rotate(parent.rot, localPt);
}

inline Vec3 TransformDir(Pose3D parent, Vec3 localDir) {
    return Rotate(parent.rot, localDir);
}

// Speed-adaptive One-Euro filter for 3D vectors
class OneEuroVec3 {
public:
    void Reset() { initialized_ = false; dx_ = {}; }

    Vec3 Filter(Vec3 x, double dt, double minCutoffHz, double beta, double dCutoffHz = 1.0) {
        if (!initialized_ || dt <= 1e-6 || dt > 0.5) {
            initialized_ = true;
            x_ = x;
            dx_ = {};
            return x_;
        }
        const Vec3 rawDx = (x - x_) * (1.0 / dt);
        const double alphaD = Alpha(dCutoffHz, dt);
        dx_ = dx_ + (rawDx - dx_) * alphaD;
        const double cutoff = std::max(0.01, minCutoffHz + beta * Length(dx_));
        const double alpha = Alpha(cutoff, dt);
        x_ = x_ + (x - x_) * alpha;
        return x_;
    }

    Vec3 Value() const { return x_; }
    bool Initialized() const { return initialized_; }

    static double Alpha(double cutoffHz, double dt) {
        const double r = 2.0 * kPi * cutoffHz * dt;
        return r / (r + 1.0);
    }

private:
    bool initialized_ = false;
    Vec3 x_{};
    Vec3 dx_{};
};

}  // namespace fh
