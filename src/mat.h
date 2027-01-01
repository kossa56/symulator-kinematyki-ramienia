/*
 * Własna biblioteka macierzy: wektory 3D, rotacje 3x3, macierze jednorodne 4x4,
 * małe macierze gęste NxM (jakobian), orientacje (RPY, kwaterniony, ZYZ, SLERP).
 * Konwencja: macierze w porządku wierszowym (row-major), jednostki SI (m, rad).
 */
#ifndef MAT_H
#define MAT_H

#define PI_D 3.14159265358979323846
#define DEG (PI_D / 180.0)

typedef struct { double x, y, z; } V3;
typedef struct { double m[9]; } M3;
typedef struct { double m[16]; } M4;
typedef struct { double w, x, y, z; } Quat;

/* ---- V3 */
V3 v3(double x, double y, double z);
V3 v3_add(V3 a, V3 b);
V3 v3_sub(V3 a, V3 b);
V3 v3_scale(V3 a, double s);
double v3_dot(V3 a, V3 b);
V3 v3_cross(V3 a, V3 b);
double v3_norm(V3 a);
V3 v3_normalize(V3 a);
V3 v3_lerp(V3 a, V3 b, double t);

/* ---- M3 */
M3 m3_identity(void);
M3 m3_mul(M3 a, M3 b);
M3 m3_T(M3 a);
V3 m3_mulv(M3 a, V3 v);
M3 m3_rotx(double t);
M3 m3_roty(double t);
M3 m3_rotz(double t);
M3 m3_rotaxis(V3 axis, double t);

/* ---- M4 */
M4 m4_identity(void);
M4 m4_mul(M4 a, M4 b);
M4 m4_inv_rigid(M4 a);
M4 m4_from_rp(M3 R, V3 p);
M3 m4_rot(M4 a);
V3 m4_pos(M4 a);
V3 m4_col(M4 a, int j);
V3 m4_apply(M4 a, V3 p);
M4 m4_trans(double x, double y, double z);
M4 m4_rotx(double t);
M4 m4_roty(double t);
M4 m4_rotz(double t);
double m4_maxdiff(M4 a, M4 b);
/* poza z xyz [m] i RPY [rad] */
M4 m4_xyz_rpy(V3 xyz, V3 rpy);

/* ---- orientacje: RPY R = Rz(y) Ry(p) Rx(r) */
M3 rpy_to_r(double r, double p, double y);
V3 r_to_rpy(M3 R);
/* ZYZ: R = Rz(phi) Ry(theta) Rz(psi); dwa rozwiązania, w osobliwości phi = phiRef */
void r_to_zyz(M3 R, double phiRef, V3 out[2]);
M3 zyz_to_r(double phi, double th, double psi);
Quat r_to_quat(M3 R);
M3 quat_to_r(Quat q);
Quat slerp(Quat a, Quat b, double t);
double angle_between(M3 a, M3 b);
/* błąd orientacji (oś*kąt) obrotu E takiego, że Rd = E R */
V3 orientation_error(M3 R, M3 Rd);

double wrap_angle(double a);
double clampd(double v, double lo, double hi);

/* ---- macierze gęste (maks. 8x8) */
#define MN_MAX 8
typedef struct { int r, c; double a[MN_MAX][MN_MAX]; } MN;
MN mn_zeros(int r, int c);
MN mn_eye(int n);
MN mn_T(const MN *a);
MN mn_mul(const MN *a, const MN *b);
void mn_mulv(const MN *a, const double *v, double *out);
double mn_det(const MN *a);
/* rozwiązuje A x = b (A kwadratowa); zwraca 0 gdy osobliwa */
int mn_solve(const MN *A, const double *b, double *x);
MN mn_inverse(const MN *a);
/* wartości własne (malejąco) i wektory (kolumny vec[.][k]) macierzy symetrycznej – metoda Jacobiego */
void mn_eig_sym(const MN *a, double *vals, MN *vecs);

#endif
