#include "mat.h"
#include <math.h>
#include <string.h>

V3 v3(double x, double y, double z) { V3 r = {x, y, z}; return r; }
V3 v3_add(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
V3 v3_sub(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
V3 v3_scale(V3 a, double s) { return v3(a.x * s, a.y * s, a.z * s); }
double v3_dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 v3_cross(V3 a, V3 b) { return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
double v3_norm(V3 a) { return sqrt(v3_dot(a, a)); }
V3 v3_normalize(V3 a) { double n = v3_norm(a); return n < 1e-15 ? v3(0, 0, 0) : v3_scale(a, 1.0 / n); }
V3 v3_lerp(V3 a, V3 b, double t) { return v3_add(a, v3_scale(v3_sub(b, a), t)); }

M3 m3_identity(void) { M3 r = {{1, 0, 0, 0, 1, 0, 0, 0, 1}}; return r; }
M3 m3_mul(M3 a, M3 b) {
    M3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r.m[i * 3 + j] = a.m[i * 3] * b.m[j] + a.m[i * 3 + 1] * b.m[3 + j] + a.m[i * 3 + 2] * b.m[6 + j];
    return r;
}
M3 m3_T(M3 a) { M3 r = {{a.m[0], a.m[3], a.m[6], a.m[1], a.m[4], a.m[7], a.m[2], a.m[5], a.m[8]}}; return r; }
V3 m3_mulv(M3 a, V3 v) {
    return v3(a.m[0] * v.x + a.m[1] * v.y + a.m[2] * v.z, a.m[3] * v.x + a.m[4] * v.y + a.m[5] * v.z,
              a.m[6] * v.x + a.m[7] * v.y + a.m[8] * v.z);
}
M3 m3_rotx(double t) { double c = cos(t), s = sin(t); M3 r = {{1, 0, 0, 0, c, -s, 0, s, c}}; return r; }
M3 m3_roty(double t) { double c = cos(t), s = sin(t); M3 r = {{c, 0, s, 0, 1, 0, -s, 0, c}}; return r; }
M3 m3_rotz(double t) { double c = cos(t), s = sin(t); M3 r = {{c, -s, 0, s, c, 0, 0, 0, 1}}; return r; }
M3 m3_rotaxis(V3 axis, double t) {
    V3 a = v3_normalize(axis);
    double c = cos(t), s = sin(t), C = 1 - c, x = a.x, y = a.y, z = a.z;
    M3 r = {{c + x * x * C, x * y * C - z * s, x * z * C + y * s,
             y * x * C + z * s, c + y * y * C, y * z * C - x * s,
             z * x * C - y * s, z * y * C + x * s, c + z * z * C}};
    return r;
}

M4 m4_identity(void) { M4 r = {{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}}; return r; }
M4 m4_mul(M4 a, M4 b) {
    M4 r;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            r.m[i * 4 + j] = a.m[i * 4] * b.m[j] + a.m[i * 4 + 1] * b.m[4 + j] + a.m[i * 4 + 2] * b.m[8 + j] +
                             a.m[i * 4 + 3] * b.m[12 + j];
    return r;
}
M4 m4_from_rp(M3 R, V3 p) {
    M4 r = {{R.m[0], R.m[1], R.m[2], p.x, R.m[3], R.m[4], R.m[5], p.y, R.m[6], R.m[7], R.m[8], p.z, 0, 0, 0, 1}};
    return r;
}
M3 m4_rot(M4 a) { M3 r = {{a.m[0], a.m[1], a.m[2], a.m[4], a.m[5], a.m[6], a.m[8], a.m[9], a.m[10]}}; return r; }
V3 m4_pos(M4 a) { return v3(a.m[3], a.m[7], a.m[11]); }
V3 m4_col(M4 a, int j) { return v3(a.m[j], a.m[4 + j], a.m[8 + j]); }
V3 m4_apply(M4 a, V3 p) { return v3_add(m3_mulv(m4_rot(a), p), m4_pos(a)); }
M4 m4_inv_rigid(M4 a) {
    M3 Rt = m3_T(m4_rot(a));
    V3 p = m3_mulv(Rt, m4_pos(a));
    return m4_from_rp(Rt, v3(-p.x, -p.y, -p.z));
}
M4 m4_trans(double x, double y, double z) { return m4_from_rp(m3_identity(), v3(x, y, z)); }
M4 m4_rotx(double t) { return m4_from_rp(m3_rotx(t), v3(0, 0, 0)); }
M4 m4_roty(double t) { return m4_from_rp(m3_roty(t), v3(0, 0, 0)); }
M4 m4_rotz(double t) { return m4_from_rp(m3_rotz(t), v3(0, 0, 0)); }
double m4_maxdiff(M4 a, M4 b) {
    double m = 0;
    for (int i = 0; i < 16; i++) m = fmax(m, fabs(a.m[i] - b.m[i]));
    return m;
}
M4 m4_xyz_rpy(V3 xyz, V3 rpy) { return m4_from_rp(rpy_to_r(rpy.x, rpy.y, rpy.z), xyz); }

M3 rpy_to_r(double r, double p, double y) { return m3_mul(m3_rotz(y), m3_mul(m3_roty(p), m3_rotx(r))); }
V3 r_to_rpy(M3 R) {
    double sp = -R.m[6];
    if (fabs(sp) > 1 - 1e-12) return v3(0, sp > 0 ? PI_D / 2 : -PI_D / 2, atan2(-R.m[1], R.m[4]));
    return v3(atan2(R.m[7], R.m[8]), asin(clampd(sp, -1, 1)), atan2(R.m[3], R.m[0]));
}
void r_to_zyz(M3 R, double phiRef, V3 out[2]) {
    double st = hypot(R.m[2], R.m[5]);
    if (st < 1e-10) {
        if (R.m[8] > 0) {
            double sum = atan2(R.m[3], R.m[0]);
            out[0] = out[1] = v3(phiRef, 0, sum - phiRef);
        } else {
            double diff = atan2(-R.m[3], -R.m[0]);
            out[0] = out[1] = v3(phiRef, PI_D, phiRef - diff);
        }
        return;
    }
    double t1 = atan2(st, R.m[8]);
    out[0] = v3(atan2(R.m[5], R.m[2]), t1, atan2(R.m[7], -R.m[6]));
    out[1] = v3(atan2(-R.m[5], -R.m[2]), -t1, atan2(-R.m[7], R.m[6]));
}
M3 zyz_to_r(double phi, double th, double psi) { return m3_mul(m3_rotz(phi), m3_mul(m3_roty(th), m3_rotz(psi))); }

static Quat quat_norm(Quat q) {
    double n = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    Quat r = {q.w / n, q.x / n, q.y / n, q.z / n};
    return r;
}
Quat r_to_quat(M3 R) {
    const double *m = R.m;
    double tr = m[0] + m[4] + m[8], s;
    Quat q;
    if (tr > 0) {
        s = sqrt(tr + 1) * 2;
        q.w = 0.25 * s; q.x = (m[7] - m[5]) / s; q.y = (m[2] - m[6]) / s; q.z = (m[3] - m[1]) / s;
    } else if (m[0] > m[4] && m[0] > m[8]) {
        s = sqrt(1 + m[0] - m[4] - m[8]) * 2;
        q.w = (m[7] - m[5]) / s; q.x = 0.25 * s; q.y = (m[1] + m[3]) / s; q.z = (m[2] + m[6]) / s;
    } else if (m[4] > m[8]) {
        s = sqrt(1 + m[4] - m[0] - m[8]) * 2;
        q.w = (m[2] - m[6]) / s; q.x = (m[1] + m[3]) / s; q.y = 0.25 * s; q.z = (m[5] + m[7]) / s;
    } else {
        s = sqrt(1 + m[8] - m[0] - m[4]) * 2;
        q.w = (m[3] - m[1]) / s; q.x = (m[2] + m[6]) / s; q.y = (m[5] + m[7]) / s; q.z = 0.25 * s;
    }
    q = quat_norm(q);
    if (q.w < 0) { q.w = -q.w; q.x = -q.x; q.y = -q.y; q.z = -q.z; }
    return q;
}
M3 quat_to_r(Quat q0) {
    Quat q = quat_norm(q0);
    double w = q.w, x = q.x, y = q.y, z = q.z;
    M3 r = {{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
             2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
             2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}};
    return r;
}
Quat slerp(Quat a, Quat b, double t) {
    double d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    if (d < 0) { d = -d; b.w = -b.w; b.x = -b.x; b.y = -b.y; b.z = -b.z; }
    if (d > 0.9995) {
        Quat r = {a.w + t * (b.w - a.w), a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z)};
        return quat_norm(r);
    }
    double th0 = acos(fmin(1, d)), th = th0 * t;
    double s0 = sin(th0 - th) / sin(th0), s1 = sin(th) / sin(th0);
    Quat r = {s0 * a.w + s1 * b.w, s0 * a.x + s1 * b.x, s0 * a.y + s1 * b.y, s0 * a.z + s1 * b.z};
    return r;
}
double angle_between(M3 a, M3 b) {
    M3 R = m3_mul(m3_T(a), b);
    return acos(clampd((R.m[0] + R.m[4] + R.m[8] - 1) / 2, -1, 1));
}
V3 orientation_error(M3 R, M3 Rd) {
    M3 E = m3_mul(Rd, m3_T(R));
    double c = (E.m[0] + E.m[4] + E.m[8] - 1) / 2;
    V3 v = v3(E.m[7] - E.m[5], E.m[2] - E.m[6], E.m[3] - E.m[1]);
    double s = v3_norm(v) / 2, ang = atan2(s, c);
    if (ang < 1e-9) return v3_scale(v, 0.5);
    if (PI_D - ang < 1e-6) {
        double xx = sqrt(fmax(0, (E.m[0] + 1) / 2)), yy = sqrt(fmax(0, (E.m[4] + 1) / 2)), zz = sqrt(fmax(0, (E.m[8] + 1) / 2));
        V3 ax;
        if (xx >= yy && xx >= zz) ax = v3(xx, E.m[1] / (2 * xx), E.m[2] / (2 * xx));
        else if (yy >= zz) ax = v3(E.m[1] / (2 * yy), yy, E.m[5] / (2 * yy));
        else ax = v3(E.m[2] / (2 * zz), E.m[5] / (2 * zz), zz);
        return v3_scale(ax, ang);
    }
    return v3_scale(v, ang / (2 * s));
}

double wrap_angle(double a) {
    double r = fmod(a, 2 * PI_D);
    if (r > PI_D) r -= 2 * PI_D;
    if (r <= -PI_D) r += 2 * PI_D;
    return r;
}
double clampd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

/* ---------------------------------------------------------------- MN */
MN mn_zeros(int r, int c) { MN m; memset(&m, 0, sizeof m); m.r = r; m.c = c; return m; }
MN mn_eye(int n) { MN m = mn_zeros(n, n); for (int i = 0; i < n; i++) m.a[i][i] = 1; return m; }
MN mn_T(const MN *a) {
    MN t = mn_zeros(a->c, a->r);
    for (int i = 0; i < a->r; i++) for (int j = 0; j < a->c; j++) t.a[j][i] = a->a[i][j];
    return t;
}
MN mn_mul(const MN *a, const MN *b) {
    MN r = mn_zeros(a->r, b->c);
    for (int i = 0; i < a->r; i++)
        for (int k = 0; k < a->c; k++) {
            double v = a->a[i][k];
            if (v == 0) continue;
            for (int j = 0; j < b->c; j++) r.a[i][j] += v * b->a[k][j];
        }
    return r;
}
void mn_mulv(const MN *a, const double *v, double *out) {
    for (int i = 0; i < a->r; i++) {
        double s = 0;
        for (int j = 0; j < a->c; j++) s += a->a[i][j] * v[j];
        out[i] = s;
    }
}
static int lu(const MN *A, MN *LU, int *piv, int *sign) {
    int n = A->r, singular = 0;
    *LU = *A;
    *sign = 1;
    for (int i = 0; i < n; i++) piv[i] = i;
    for (int k = 0; k < n; k++) {
        int p = k;
        double mx = fabs(LU->a[k][k]);
        for (int i = k + 1; i < n; i++) if (fabs(LU->a[i][k]) > mx) { mx = fabs(LU->a[i][k]); p = i; }
        if (mx < 1e-300) { singular = 1; continue; }
        if (p != k) {
            for (int j = 0; j < n; j++) { double t = LU->a[p][j]; LU->a[p][j] = LU->a[k][j]; LU->a[k][j] = t; }
            int t = piv[p]; piv[p] = piv[k]; piv[k] = t;
            *sign = -*sign;
        }
        for (int i = k + 1; i < n; i++) {
            LU->a[i][k] /= LU->a[k][k];
            double f = LU->a[i][k];
            for (int j = k + 1; j < n; j++) LU->a[i][j] -= f * LU->a[k][j];
        }
    }
    return !singular;
}
double mn_det(const MN *a) {
    if (a->r == 0) return 1;
    MN LU; int piv[MN_MAX], sign;
    if (!lu(a, &LU, piv, &sign)) return 0;
    double d = sign;
    for (int i = 0; i < a->r; i++) d *= LU.a[i][i];
    return d;
}
int mn_solve(const MN *A, const double *b, double *x) {
    int n = A->r;
    MN LU; int piv[MN_MAX], sign;
    int ok = lu(A, &LU, piv, &sign);
    for (int i = 0; i < n; i++) x[i] = b[piv[i]];
    for (int i = 0; i < n; i++) for (int j = 0; j < i; j++) x[i] -= LU.a[i][j] * x[j];
    for (int i = n - 1; i >= 0; i--) {
        for (int j = i + 1; j < n; j++) x[i] -= LU.a[i][j] * x[j];
        x[i] = fabs(LU.a[i][i]) > 1e-300 ? x[i] / LU.a[i][i] : 0;
    }
    return ok;
}
MN mn_inverse(const MN *a) {
    int n = a->r;
    MN r = mn_zeros(n, n);
    for (int j = 0; j < n; j++) {
        double e[MN_MAX] = {0}, x[MN_MAX];
        e[j] = 1;
        mn_solve(a, e, x);
        for (int i = 0; i < n; i++) r.a[i][j] = x[i];
    }
    return r;
}
void mn_eig_sym(const MN *a, double *vals, MN *vecs) {
    int n = a->r;
    MN A = *a, V = mn_eye(n);
    for (int sweep = 0; sweep < 100; sweep++) {
        double off = 0;
        for (int i = 0; i < n; i++) for (int j = i + 1; j < n; j++) off += A.a[i][j] * A.a[i][j];
        if (off < 1e-30) break;
        for (int p = 0; p < n; p++)
            for (int q = p + 1; q < n; q++) {
                if (fabs(A.a[p][q]) < 1e-300) continue;
                double theta = (A.a[q][q] - A.a[p][p]) / (2 * A.a[p][q]);
                double t = (theta >= 0 ? 1 : -1) / (fabs(theta) + sqrt(theta * theta + 1));
                double c = 1 / sqrt(t * t + 1), s = t * c;
                for (int k = 0; k < n; k++) {
                    double akp = A.a[k][p], akq = A.a[k][q];
                    A.a[k][p] = c * akp - s * akq; A.a[k][q] = s * akp + c * akq;
                }
                for (int k = 0; k < n; k++) {
                    double apk = A.a[p][k], aqk = A.a[q][k];
                    A.a[p][k] = c * apk - s * aqk; A.a[q][k] = s * apk + c * aqk;
                }
                for (int k = 0; k < n; k++) {
                    double vkp = V.a[k][p], vkq = V.a[k][q];
                    V.a[k][p] = c * vkp - s * vkq; V.a[k][q] = s * vkp + c * vkq;
                }
            }
    }
    int idx[MN_MAX];
    for (int i = 0; i < n; i++) idx[i] = i;
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++)
            if (A.a[idx[j]][idx[j]] > A.a[idx[i]][idx[i]]) { int t = idx[i]; idx[i] = idx[j]; idx[j] = t; }
    *vecs = mn_zeros(n, n);
    for (int k = 0; k < n; k++) {
        vals[k] = A.a[idx[k]][idx[k]];
        for (int i = 0; i < n; i++) vecs->a[i][k] = V.a[i][idx[k]];
    }
}
