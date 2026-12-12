// math.h - Our own small math library (no math libraries are allowed).
// Vec3: a point, a direction or an RGB color
// Mat4: 4x4 matrix for translation, rotation and scaling
// Ray : origin + t * direction
#pragma once

#include <cmath>
#include <algorithm>

static const double PI = 3.14159265358979323846;

// 3D vector. We also use it for colors (x = red, y = green, z = blue).
struct Vec3 {
    double x, y, z;

    Vec3() : x(0), y(0), z(0) {}                                  // zero vector
    Vec3(double v) : x(v), y(v), z(v) {}                          // all three = v
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    // Basic math, done for each component.
    Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
    Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
    Vec3 operator-() const { return Vec3(-x, -y, -z); }
    Vec3 operator*(double s) const { return Vec3(x * s, y * s, z * s); }
    Vec3 operator/(double s) const { return Vec3(x / s, y / s, z / s); }
    // Multiply component by component. Used for colors, e.g. kd * I.
    // (This is NOT the dot product.)
    Vec3 operator*(const Vec3& o) const { return Vec3(x * o.x, y * o.y, z * o.z); }

    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator*=(double s) { x *= s; y *= s; z *= s; return *this; }

    // Get a component by axis number: 0 = x, 1 = y, 2 = z (used by the BVH).
    double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
    double& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }

    double length() const { return std::sqrt(x * x + y * y + z * z); }
    bool isZero() const { return x == 0.0 && y == 0.0 && z == 0.0; }
};

// s * v is the same as v * s
inline Vec3 operator*(double s, const Vec3& v) { return v * s; }

// Dot product. For unit vectors it is the cosine of the angle between them.
inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

// Cross product. The result is perpendicular to both a and b.
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return Vec3(a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x);
}

// Make the length 1 (a zero vector is returned as it is).
inline Vec3 normalize(const Vec3& v) {
    double len = v.length();
    return len > 0.0 ? v / len : v;
}

// Smallest / largest value of each component (used to grow boxes).
inline Vec3 vmin(const Vec3& a, const Vec3& b) {
    return Vec3(std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z));
}
inline Vec3 vmax(const Vec3& a, const Vec3& b) {
    return Vec3(std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z));
}

// Ray: r(t) = o + t * d
struct Ray {
    Vec3 o;  // origin (start point)
    Vec3 d;  // direction
    Ray() {}
    Ray(const Vec3& o_, const Vec3& d_) : o(o_), d(d_) {}
    Vec3 at(double t) const { return o + d * t; }  // the point at distance t
};

// 4x4 matrix, stored by rows. A point p is transformed as p' = M * p.
struct Mat4 {
    double m[4][4];

    // A new matrix is the identity matrix (1 on the diagonal, 0 elsewhere).
    Mat4() {
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                m[i][j] = (i == j) ? 1.0 : 0.0;
    }

    // Matrix product: r[i][j] = sum over k of m[i][k] * o[k][j]
    Mat4 operator*(const Mat4& o) const {
        Mat4 r;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) {
                double s = 0.0;
                for (int k = 0; k < 4; ++k) s += m[i][k] * o.m[k][j];
                r.m[i][j] = s;
            }
        return r;
    }

    // M * [p, 1]: for points. The translation column is added.
    Vec3 transformPoint(const Vec3& p) const {
        return Vec3(m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3],
                    m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3],
                    m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3]);
    }

    // M * [v, 0]: for directions. No translation (a direction cannot be moved).
    Vec3 transformVector(const Vec3& v) const {
        return Vec3(m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
                    m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                    m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z);
    }

    // Swap rows and columns.
    Mat4 transpose() const {
        Mat4 r;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) r.m[i][j] = m[j][i];
        return r;
    }

    // Inverse matrix with Gauss-Jordan elimination.
    // Idea: write [M | I], turn the left side into I with row operations;
    // then the right side is M^-1.
    Mat4 inverse() const {
        // Build the 4x8 matrix [M | I].
        double a[4][8];
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) {
                a[i][j] = m[i][j];
                a[i][j + 4] = (i == j) ? 1.0 : 0.0;
            }
        for (int col = 0; col < 4; ++col) {
            // Pivoting: use the row with the biggest value in this column.
            // Dividing by a tiny number would give big rounding errors.
            int pivot = col;
            for (int r = col + 1; r < 4; ++r)
                if (std::fabs(a[r][col]) > std::fabs(a[pivot][col])) pivot = r;
            if (pivot != col)
                for (int j = 0; j < 8; ++j) std::swap(a[col][j], a[pivot][j]);

            // Make the pivot 1.
            double p = a[col][col];
            if (std::fabs(p) < 1e-15) return Mat4();  // no inverse (e.g. scale 0): return identity
            for (int j = 0; j < 8; ++j) a[col][j] /= p;

            // Make every other value in this column 0.
            for (int r = 0; r < 4; ++r) {
                if (r == col) continue;
                double f = a[r][col];
                for (int j = 0; j < 8; ++j) a[r][j] -= f * a[col][j];
            }
        }
        // The right half is now the inverse.
        Mat4 inv;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) inv.m[i][j] = a[i][j + 4];
        return inv;
    }

    // Translation T(tx, ty, tz): put the values in the last column.
    static Mat4 translation(double tx, double ty, double tz) {
        Mat4 r;
        r.m[0][3] = tx; r.m[1][3] = ty; r.m[2][3] = tz;
        return r;
    }

    // Scaling S(sx, sy, sz): put the values on the diagonal.
    static Mat4 scaling(double sx, double sy, double sz) {
        Mat4 r;
        r.m[0][0] = sx; r.m[1][1] = sy; r.m[2][2] = sz;
        return r;
    }

    // Rotation by angleDeg degrees around any axis (Rodrigues' formula).
    static Mat4 rotation(double angleDeg, Vec3 axis) {
        axis = normalize(axis);                 // the axis must have length 1
        double th = angleDeg * PI / 180.0;      // degrees -> radians
        double c = std::cos(th), s = std::sin(th), C = 1.0 - c;
        double x = axis.x, y = axis.y, z = axis.z;
        Mat4 r;
        r.m[0][0] = c + x * x * C;     r.m[0][1] = x * y * C - z * s; r.m[0][2] = x * z * C + y * s;
        r.m[1][0] = y * x * C + z * s; r.m[1][1] = c + y * y * C;     r.m[1][2] = y * z * C - x * s;
        r.m[2][0] = z * x * C - y * s; r.m[2][1] = z * y * C + x * s; r.m[2][2] = c + z * z * C;
        return r;
    }
};
