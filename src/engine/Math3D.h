#pragma once

#include <cfloat>
#include <cmath>

struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;

    Vec3() = default;
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    static Vec3 zero() { return Vec3(0.0f, 0.0f, 0.0f); }

    Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
    Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
    Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }
    Vec3 operator/(float s) const { return Vec3(x / s, y / s, z / s); }
    Vec3 operator-() const { return Vec3(-x, -y, -z); }

    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }

    float dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return Vec3(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x);
    }
    float lengthSq() const { return dot(*this); }
    float length() const { return std::sqrt(lengthSq()); }

    Vec3 normalized() const {
        float len = length();
        if (len < 1e-12f) return Vec3::zero();
        return *this / len;
    }

    bool isFinite() const {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    }
};

class Mat3 {
public:
    Mat3() = default;
    Mat3(float m00, float m01, float m02,
         float m10, float m11, float m12,
         float m20, float m21, float m22) {
        m[0] = m00; m[1] = m01; m[2] = m02;
        m[3] = m10; m[4] = m11; m[5] = m12;
        m[6] = m20; m[7] = m21; m[8] = m22;
    }

    static Mat3 zero() { return Mat3(); }
    static Mat3 identity() {
        return Mat3(1, 0, 0, 0, 1, 0, 0, 0, 1);
    }

    float& at(int row, int col) { return m[row * 3 + col]; }
    float at(int row, int col) const { return m[row * 3 + col]; }

    Vec3 transform(const Vec3& v) const {
        return Vec3(m[0] * v.x + m[1] * v.y + m[2] * v.z,
                    m[3] * v.x + m[4] * v.y + m[5] * v.z,
                    m[6] * v.x + m[7] * v.y + m[8] * v.z);
    }

    Mat3 transpose() const {
        return Mat3(m[0], m[3], m[6],
                    m[1], m[4], m[7],
                    m[2], m[5], m[8]);
    }

    Mat3 operator*(const Mat3& o) const {
        Mat3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) {
                float s = 0.0f;
                for (int k = 0; k < 3; ++k) s += at(i, k) * o.at(k, j);
                r.at(i, j) = s;
            }
        return r;
    }

    Mat3 operator+(const Mat3& o) const {
        Mat3 r;
        for (int i = 0; i < 9; ++i) r.m[i] = m[i] + o.m[i];
        return r;
    }

    Mat3 operator*(float s) const {
        Mat3 r;
        for (int i = 0; i < 9; ++i) r.m[i] = m[i] * s;
        return r;
    }

    // Cross-product matrix: skew(a).transform(b) == a.cross(b).
    static Mat3 skew(const Vec3& v) {
        return Mat3(0, -v.z, v.y, v.z, 0, -v.x, -v.y, v.x, 0);
    }

    // Singular matrices return identity.
    Mat3 inverse() const {
        float a = m[0], b = m[1], c = m[2];
        float d = m[3], e = m[4], f = m[5];
        float g = m[6], h = m[7], i = m[8];
        float det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
        // Small bodies have tiny but valid determinants (inertia cubed).
        if (!(std::abs(det) > FLT_MIN)) return identity();
        float inv = 1.0f / det;
        return Mat3(
            (e * i - f * h) * inv, (c * h - b * i) * inv, (b * f - c * e) * inv,
            (f * g - d * i) * inv, (a * i - c * g) * inv, (c * d - a * f) * inv,
            (d * h - e * g) * inv, (b * g - a * h) * inv, (a * e - b * d) * inv);
    }

    bool isFinite() const {
        for (float v : m)
            if (!std::isfinite(v)) return false;
        return true;
    }

private:
    float m[9] = {0.0f, 0.0f, 0.0f,
                  0.0f, 0.0f, 0.0f,
                  0.0f, 0.0f, 0.0f};
};

class Quat {
public:
    float w = 1.0f, x = 0.0f, y = 0.0f, z = 0.0f;

    Quat() = default;
    Quat(float w_, float x_, float y_, float z_) : w(w_), x(x_), y(y_), z(z_) {}

    static Quat identity() { return Quat(1, 0, 0, 0); }

    static Quat fromAxisAngle(const Vec3& axis, float angle) {
        float half = 0.5f * angle;
        Vec3 n = axis.normalized();
        float s = std::sin(half);
        return Quat(std::cos(half), n.x * s, n.y * s, n.z * s);
    }

    float norm() const { return std::sqrt(w * w + x * x + y * y + z * z); }

    Quat normalized() const {
        float n = norm();
        if (n < 1e-12f) return identity();
        return Quat(w / n, x / n, y / n, z / n);
    }

    Quat conjugate() const { return Quat(w, -x, -y, -z); }

    Quat operator*(const Quat& o) const {
        return Quat(
            w * o.w - x * o.x - y * o.y - z * o.z,
            w * o.x + x * o.w + y * o.z - z * o.y,
            w * o.y - x * o.z + y * o.w + z * o.x,
            w * o.z + x * o.y - y * o.x + z * o.w);
    }

    Vec3 rotate(const Vec3& v) const {
        Vec3 u(x, y, z);
        Vec3 t = u.cross(v);
        t *= 2.0f;
        return v + t * w + u.cross(t);
    }

    Mat3 toMat3() const {
        return Mat3(
            1.0f - 2.0f * (y * y + z * z), 2.0f * (x * y - w * z), 2.0f * (x * z + w * y),
            2.0f * (x * y + w * z), 1.0f - 2.0f * (x * x + z * z), 2.0f * (y * z - w * x),
            2.0f * (x * z - w * y), 2.0f * (y * z + w * x), 1.0f - 2.0f * (x * x + y * y));
    }
};

// Two unit vectors that complete `normal` to an orthonormal basis.
inline void makeTangents(const Vec3& normal, Vec3& first, Vec3& second) {
    const Vec3 helper = std::abs(normal.x) < 0.57735f ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
    first = normal.cross(helper).normalized();
    second = normal.cross(first);
}
