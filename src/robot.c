#include "robot.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

static ET et(int k, double v) { ET e; memset(&e, 0, sizeof e); e.k = k; e.v = v; return e; }

static M4 et_matrix(const ET *e) {
    switch (e->k) {
    case ET_TX: return m4_trans(e->v, 0, 0);
    case ET_TY: return m4_trans(0, e->v, 0);
    case ET_TZ: return m4_trans(0, 0, e->v);
    case ET_RX: return m4_rotx(e->v);
    case ET_RY: return m4_roty(e->v);
    case ET_RZ: return m4_rotz(e->v);
    default: return e->m;
    }
}

static M4 joint_motion(int type, V3 ax, double v) {
    if (type == JR) {
        if (ax.x == 0 && ax.y == 0) return m4_rotz(ax.z >= 0 ? v : -v);
        return m4_from_rp(m3_rotaxis(ax, v), v3(0, 0, 0));
    }
    return m4_trans(ax.x * v, ax.y * v, ax.z * v);
}

void robot_build(Robot *r) {
    for (int i = 0; i < r->n; i++) {
        Link *L = &r->L[i];
        memset(L, 0, sizeof *L);
        L->axis = v3(0, 0, 1);
        if (r->kind == KIND_DH) {
            DHRow *d = &r->dh[i];
            L->type = d->type;
            L->qlim[0] = d->qlim[0]; L->qlim[1] = d->qlim[1];
            snprintf(L->name, sizeof L->name, "%s", d->name[0] ? d->name : "");
            if (!d->name[0]) snprintf(L->name, sizeof L->name, "J%d", i + 1);
            if (!r->modified) {
                if (d->type == JR) {
                    L->offset = d->theta;
                    L->post[L->npost++] = et(ET_TZ, d->d);
                } else {
                    L->pre[L->npre++] = et(ET_RZ, d->theta);
                    L->offset = d->d;
                }
                L->post[L->npost++] = et(ET_TX, d->a);
                L->post[L->npost++] = et(ET_RX, d->alpha);
            } else {
                L->pre[L->npre++] = et(ET_RX, d->alpha);
                L->pre[L->npre++] = et(ET_TX, d->a);
                if (d->type == JR) {
                    L->offset = d->theta;
                    L->post[L->npost++] = et(ET_TZ, d->d);
                } else {
                    L->pre[L->npre++] = et(ET_RZ, d->theta);
                    L->offset = d->d;
                }
            }
        } else {
            UrdfJoint *u = &r->uj[i];
            L->type = u->type;
            L->axis = u->axis;
            L->qlim[0] = u->qlim[0]; L->qlim[1] = u->qlim[1];
            ET e = et(ET_MAT, 0); e.m = u->origin;
            L->pre[L->npre++] = e;
            snprintf(L->name, sizeof L->name, "%s", u->name);
        }
        L->vmax = r->vmax[i] > 0 ? r->vmax[i] : (L->type == JR ? PI_D : 0.5);
    }
    /* charakterystyczny rozmiar robota */
    FK f;
    robot_fk(r, r->qHome, &f, 1);
    double s = 0;
    for (int i = 0; i <= r->n; i++)
        for (int k = 1; k < f.nskel[i]; k++) s += v3_norm(v3_sub(f.skel[i][k], f.skel[i][k - 1]));
    r->reach = s > 0.1 ? s : 0.1;
}

void robot_mask(const Robot *r, int mask[6]) {
    if (r->hasTaskMask) { memcpy(mask, r->taskMask, sizeof(int) * 6); return; }
    for (int i = 0; i < 6; i++) mask[i] = 1;
    if (r->n >= 6) return;
    if (r->n <= 3) {
        int m = r->n > 2 ? r->n : 2;
        for (int i = 0; i < 6; i++) mask[i] = i < 3 && i < m;
        return;
    }
    mask[3] = mask[4] = 0;
}

void robot_fk(const Robot *r, const double *q, FK *f, int withSkel) {
    M4 cur = r->base;
    f->T[0] = cur;
    f->A[0] = m4_identity();
    for (int i = 0; i < r->n; i++) {
        const Link *L = &r->L[i];
        int ns = 0;
        if (withSkel) f->skel[i][ns++] = m4_pos(cur);
        M4 m = cur;
        for (int k = 0; k < L->npre; k++) {
            m = m4_mul(m, et_matrix(&L->pre[k]));
            if (withSkel) f->skel[i][ns++] = m4_pos(m);
        }
        f->jf[i] = m;
        m = m4_mul(m, joint_motion(L->type, L->axis, q[i] + L->offset));
        if (withSkel) f->skel[i][ns++] = m4_pos(m);
        for (int k = 0; k < L->npost; k++) {
            m = m4_mul(m, et_matrix(&L->post[k]));
            if (withSkel) f->skel[i][ns++] = m4_pos(m);
        }
        f->A[i + 1] = m4_mul(m4_inv_rigid(cur), m);
        f->T[i + 1] = m;
        f->nskel[i] = ns;
        cur = m;
    }
    f->flange = m4_mul(cur, r->flange);
    if (withSkel) {
        f->skel[r->n][0] = m4_pos(cur);
        f->skel[r->n][1] = m4_pos(f->flange);
        f->nskel[r->n] = 2;
    }
    f->tcp = m4_mul(f->flange, r->tool);
}

M4 robot_fk_tcp(const Robot *r, const double *q) {
    M4 m = r->base;
    for (int i = 0; i < r->n; i++) {
        const Link *L = &r->L[i];
        for (int k = 0; k < L->npre; k++) m = m4_mul(m, et_matrix(&L->pre[k]));
        m = m4_mul(m, joint_motion(L->type, L->axis, q[i] + L->offset));
        for (int k = 0; k < L->npost; k++) m = m4_mul(m, et_matrix(&L->post[k]));
    }
    return m4_mul(m4_mul(m, r->flange), r->tool);
}

MN robot_jacobian(const Robot *r, const double *q, const FK *fin) {
    FK tmp;
    const FK *f = fin;
    if (!f) { robot_fk(r, q, &tmp, 0); f = &tmp; }
    V3 pe = m4_pos(f->tcp);
    MN J = mn_zeros(6, r->n);
    for (int i = 0; i < r->n; i++) {
        V3 z = m3_mulv(m4_rot(f->jf[i]), r->L[i].axis);
        if (r->L[i].type == JR) {
            V3 c = v3_cross(z, v3_sub(pe, m4_pos(f->jf[i])));
            J.a[0][i] = c.x; J.a[1][i] = c.y; J.a[2][i] = c.z;
            J.a[3][i] = z.x; J.a[4][i] = z.y; J.a[5][i] = z.z;
        } else {
            J.a[0][i] = z.x; J.a[1][i] = z.y; J.a[2][i] = z.z;
        }
    }
    return J;
}

MN masked_rows(const MN *J, const int mask[6]) {
    MN o = mn_zeros(0, J->c);
    for (int i = 0; i < J->r; i++)
        if (mask[i]) { for (int j = 0; j < J->c; j++) o.a[o.r][j] = J->a[i][j]; o.r++; }
    return o;
}

double manipulability_of(const MN *J) {
    MN Jt = mn_T(J);
    MN G = J->r <= J->c ? mn_mul(J, &Jt) : mn_mul(&Jt, J);
    double d = mn_det(&G);
    return sqrt(d > 0 ? d : 0);
}

double robot_manip(const Robot *r, const double *q) {
    int mask[6];
    robot_mask(r, mask);
    MN J = robot_jacobian(r, q, NULL);
    MN Jm = masked_rows(&J, mask);
    return manipulability_of(&Jm);
}

void robot_clamp(const Robot *r, double *q) {
    for (int i = 0; i < r->n; i++) q[i] = clampd(q[i], r->L[i].qlim[0], r->L[i].qlim[1]);
}

int robot_within(const Robot *r, const double *q, double tol) {
    for (int i = 0; i < r->n; i++)
        if (q[i] < r->L[i].qlim[0] - tol || q[i] > r->L[i].qlim[1] + tol) return 0;
    return 1;
}

double rnd01(unsigned *state) {
    unsigned a = (*state += 0x6d2b79f5u);
    unsigned t = a;
    t = (t ^ (t >> 15)) * (t | 1u);
    t ^= t + (t ^ (t >> 7)) * (t | 61u);
    return (double)(t ^ (t >> 14)) / 4294967296.0;
}

void robot_random_q(const Robot *r, double *q, unsigned *seed) {
    for (int i = 0; i < r->n; i++) {
        double lo = fmax(r->L[i].qlim[0], -2 * PI_D), hi = fmin(r->L[i].qlim[1], 2 * PI_D);
        q[i] = lo + (hi - lo) * rnd01(seed);
    }
}

/* ====================================================================== IK analityczna */
static int nearv(double x, double v) { return fabs(x - v) < 1e-9; }
static int near_half_pi(double a) { return fabs(fabs(sin(a)) - 1) < 1e-9; }

int ik_analytic_support(const Robot *r, const char **reason) {
    const char *dummy;
    if (!reason) reason = &dummy;
    *reason = "";
    if (r->kind != KIND_DH || r->modified) { *reason = "wymagana tabela DH w konwencji standardowej"; return 0; }
    if (r->n != 6) { *reason = "wymagane dokładnie 6 przegubów"; return 0; }
    for (int i = 0; i < 6; i++) if (r->dh[i].type != JR) { *reason = "wszystkie przeguby muszą być obrotowe"; return 0; }
    const DHRow *d = r->dh;
    if (fabs(sin(d[0].alpha)) < 1e-6) { *reason = "α1 musi być różne od 0"; return 0; }
    if (!nearv(sin(d[1].alpha), 0)) { *reason = "α2 musi wynosić 0 lub 180°"; return 0; }
    if (!near_half_pi(d[2].alpha)) { *reason = "α3 musi wynosić ±90°"; return 0; }
    if (!near_half_pi(d[3].alpha) || !near_half_pi(d[4].alpha)) { *reason = "α4, α5 muszą wynosić ±90°"; return 0; }
    if (!nearv(d[3].a, 0) || !nearv(d[4].a, 0) || !nearv(d[5].a, 0) || !nearv(d[4].d, 0)) {
        *reason = "nadgarstek niesferyczny (a4, a5, a6, d5 ≠ 0)"; return 0;
    }
    if (nearv(d[1].a, 0)) { *reason = "a2 = 0"; return 0; }
    return 1;
}

static M3 dh_rot(const DHRow *r, double th) {
    double ct = cos(th), st = sin(th), ca = cos(r->alpha), sa = sin(r->alpha);
    M3 m = {{ct, -st * ca, st * sa, st, ct * ca, -ct * sa, 0, sa, ca}};
    return m;
}

int ik_analytic(const Robot *r, M4 Ttcp, const double *qRef, IKSol out[8]) {
    if (!ik_analytic_support(r, NULL)) return 0;
    if (cos(r->dh[1].alpha) < 0) {
        /* osie 2 i 3 o przeciwnych zwrotach (np. Kawasaki): Rx(180°)·Rz(θ)·Tz(d) = Rz(−θ)·Tz(−d)·Rx(180°),
         * więc ten sam robot z α2 = 0, przeciwnym znakiem q3 i α3 + 180° */
        Robot *m = (Robot *)malloc(sizeof(Robot));
        if (!m) return 0;
        *m = *r;
        DHRow *e3 = &m->dh[2];
        m->dh[1].alpha = 0;
        e3->theta = -e3->theta; e3->d = -e3->d; e3->alpha += PI_D;
        double lo = e3->qlim[0];
        e3->qlim[0] = -e3->qlim[1]; e3->qlim[1] = -lo;
        double qm[MAXJ];
        memcpy(qm, qRef ? qRef : r->qHome, sizeof qm);
        qm[2] = -qm[2];
        m->qHome[2] = -m->qHome[2];
        robot_build(m);
        int k = ik_analytic(m, Ttcp, qm, out);
        for (int i = 0; i < k; i++) out[i].q[2] = -out[i].q[2];
        free(m);
        return k;
    }
    const DHRow *d = r->dh;
    const double *qr = qRef ? qRef : r->qHome;
    M4 T06 = m4_mul(m4_mul(m4_inv_rigid(r->base), Ttcp), m4_inv_rigid(m4_mul(r->flange, r->tool)));
    M3 R = m4_rot(T06);
    V3 p = m4_pos(T06);
    double s6 = sin(d[5].alpha), c6 = cos(d[5].alpha);
    V3 z5 = v3(R.m[1] * s6 + R.m[2] * c6, R.m[4] * s6 + R.m[5] * c6, R.m[7] * s6 + R.m[8] * c6);
    V3 pw = v3_sub(p, v3_scale(z5, d[5].d));
    double sa1 = sin(d[0].alpha), ca1 = cos(d[0].alpha);
    double e = -sin(d[2].alpha) * d[3].d;
    double h3 = d[2].d + cos(d[2].alpha) * d[3].d;
    double D = d[1].d + h3;
    double uz = pw.z - d[0].d;
    double Dy = (ca1 * uz - D) / sa1;
    double rxy = hypot(pw.x, pw.y), phi = atan2(pw.y, pw.x);
    int ns = 0;
    if (rxy < fabs(Dy) - 1e-12) return 0;
    double root = sqrt(fmax(0, rxy * rxy - Dy * Dy));
    for (int i1 = 0; i1 < 2; i1++) {
        double sg1 = i1 ? -1 : 1;
        double th1 = phi - atan2(Dy, sg1 * root);
        double c1 = cos(th1), s1 = sin(th1);
        double uy = -s1 * pw.x + c1 * pw.y;
        double vx = c1 * pw.x + s1 * pw.y - d[0].a;
        double vy = ca1 * uy + sa1 * uz;
        double a2 = d[1].a, a3 = d[2].a;
        double Rr = hypot(a3, e);
        double K = (vx * vx + vy * vy - a2 * a2 - a3 * a3 - e * e) / (2 * a2);
        double cArg = K / Rr;
        if (fabs(cArg) > 1 + 1e-10) continue;
        cArg = clampd(cArg, -1, 1);
        double gamma = atan2(e, a3);
        for (int i3 = 0; i3 < 2; i3++) {
            double th3 = -gamma + (i3 ? -1 : 1) * acos(cArg);
            double c3 = cos(th3), s3 = sin(th3);
            double A = a2 + a3 * c3 - e * s3, B = a3 * s3 + e * c3;
            double th2 = atan2(vy, vx) - atan2(B, A);
            M3 R03 = m3_mul(m3_mul(dh_rot(&d[0], th1), dh_rot(&d[1], th2)), dh_rot(&d[2], th3));
            M3 R36 = m3_mul(m3_T(R03), R);
            M3 M = m3_mul(R36, m3_T(m3_rotx(d[5].alpha)));
            double sumA = d[3].alpha + d[4].alpha;
            double sigma = fabs(cos(sumA) - 1) < 1e-6 ? 1 : -1;
            M3 N = m3_mul(M, m3_T(m3_rotx(sumA)));
            double eps = sin(d[3].alpha) > 0 ? -1 : 1;
            V3 zyz[2];
            r_to_zyz(N, qr[3] + d[3].theta, zyz);
            for (int w = 0; w < 2; w++) {
                double th[6] = {th1, th2, th3, zyz[w].x, eps * zyz[w].y, sigma * zyz[w].z};
                IKSol s;
                memset(&s, 0, sizeof s);
                for (int i = 0; i < 6; i++) {
                    double v = wrap_angle(th[i] - d[i].theta), best = v, bd = 1e300;
                    double c[3] = {v, v + 2 * PI_D, v - 2 * PI_D};
                    for (int k = 0; k < 3; k++) {
                        if (c[k] < d[i].qlim[0] - 1e-9 || c[k] > d[i].qlim[1] + 1e-9) continue;
                        double dd = fabs(c[k] - qr[i]);
                        if (dd < bd) { bd = dd; best = c[k]; }
                    }
                    s.q[i] = best;
                }
                M4 Tc = robot_fk_tcp(r, s.q);
                s.err = m4_maxdiff(Tc, Ttcp);
                if (s.err > 1e-6) continue;
                char arm = vx >= 0 ? 'R' : 'L';
                char elb = a2 * B * (sa1 >= 0 ? 1 : -1) >= 0 ? 'A' : 'B';
                char wr = s.q[4] >= 0 ? 'N' : 'F';
                snprintf(s.label, sizeof s.label, "%c/%c/%c", arm, elb, wr);
                s.within = robot_within(r, s.q, 1e-9);
                int dup = 0;
                for (int k = 0; k < ns && !dup; k++) {
                    double mx = 0;
                    for (int i = 0; i < 6; i++) mx = fmax(mx, fabs(wrap_angle(out[k].q[i]) - wrap_angle(s.q[i])));
                    if (mx < 1e-9) dup = 1;
                }
                if (!dup && ns < 8) out[ns++] = s;
            }
        }
    }
    return ns;
}

double config_distance(const Robot *r, const double *a, const double *b) {
    double s = 0;
    for (int i = 0; i < r->n; i++) {
        double d = r->L[i].type == JR ? wrap_angle(a[i] - b[i]) : a[i] - b[i];
        s += d * d;
    }
    return sqrt(s);
}

int ik_closest(const Robot *r, const IKSol *sols, int ns, const double *qCur, int requireLimits, IKSol *best) {
    double bestD = 1e300;
    int found = 0;
    for (int k = 0; k < ns; k++) {
        IKSol s = sols[k];
        for (int i = 0; i < r->n; i++) {
            if (r->L[i].type != JR) continue;
            double c = qCur[i] + wrap_angle(s.q[i] - qCur[i]);
            if (c >= r->L[i].qlim[0] - 1e-9 && c <= r->L[i].qlim[1] + 1e-9) s.q[i] = c;
        }
        s.within = robot_within(r, s.q, 1e-9);
        if (requireLimits && !s.within) continue;
        double dd = config_distance(r, s.q, qCur);
        if (dd < bestD) { bestD = dd; *best = s; found = 1; }
    }
    return found;
}

/* ====================================================================== IK numeryczna */
void pose_error(M4 T, M4 Td, double e[6]) {
    V3 dp = v3_sub(m4_pos(Td), m4_pos(T));
    V3 dr = orientation_error(m4_rot(T), m4_rot(Td));
    e[0] = dp.x; e[1] = dp.y; e[2] = dp.z; e[3] = dr.x; e[4] = dr.y; e[5] = dr.z;
}

static double vnorm(const double *v, int n) {
    double s = 0;
    for (int i = 0; i < n; i++) s += v[i] * v[i];
    return sqrt(s);
}

/* J⁺ = Jᵀ (J Jᵀ + λ² I)⁻¹  lub  (JᵀJ + λ²I)⁻¹ Jᵀ gdy wierszy > kolumn */
static MN damped_pinv(const MN *J, double lam2) {
    MN Jt = mn_T(J);
    if (J->r <= J->c) {
        MN A = mn_mul(J, &Jt);
        for (int i = 0; i < A.r; i++) A.a[i][i] += lam2 + 1e-14;
        MN Ai = mn_inverse(&A);
        return mn_mul(&Jt, &Ai);
    }
    MN A = mn_mul(&Jt, J);
    for (int i = 0; i < A.r; i++) A.a[i][i] += lam2 + 1e-14;
    MN Ai = mn_inverse(&A);
    return mn_mul(&Ai, &Jt);
}

static int mask_vec(const double *e, const int *mask, int off, int cnt, double *out) {
    int m = 0;
    for (int i = 0; i < cnt; i++) if (mask[off + i]) out[m++] = e[off + i];
    return m;
}

IKNumOpt iknum_default(void) {
    IKNumOpt o;
    memset(&o, 0, sizeof o);
    o.maxIter = 300; o.tol = 1e-12; o.lambda0 = 0.05; o.w0 = -1; o.maxStep = 0.3; o.clamp = 1;
    return o;
}

IKNumRes ik_numeric(const Robot *r, M4 Td, const double *q0, const IKNumOpt *op) {
    IKNumOpt o = op ? *op : iknum_default();
    int mask[6];
    if (o.hasMask) memcpy(mask, o.mask, sizeof mask); else robot_mask(r, mask);
    int n = r->n, m = 0;
    for (int i = 0; i < 6; i++) m += mask[i] != 0;
    int priority = m > n && mask[0] && mask[1] && mask[2];
    double w0 = o.w0 > 0 ? o.w0 : 0.02 * pow(r->reach, priority ? 3 : (m < n ? m : n));
    IKNumRes res;
    memset(&res, 0, sizeof res);
    double q[MAXJ];
    memcpy(q, q0, sizeof(double) * n);
    if (o.clamp) robot_clamp(r, q);
    double err = 1e300, errPrev = 1e300, mu = 0;
    unsigned seed = 12345;
    int it = 0;
    for (; it < o.maxIter; it++) {
        FK f;
        robot_fk(r, q, &f, 0);
        double eF[6];
        pose_error(f.tcp, Td, eF);
        MN JF = robot_jacobian(r, q, &f);
        double dq[MAXJ];
        if (priority) {
            err = vnorm(eF, 3);
            double eo[3];
            int no = mask_vec(eF, mask, 3, 3, eo);
            double eon = vnorm(eo, no);
            if (err < o.tol && (errPrev - eon < 1e-12 || eon < o.tol)) break;
            errPrev = eon;
            MN Jp = mn_zeros(3, n), Jo = mn_zeros(no, n);
            for (int j = 0; j < n; j++) for (int i = 0; i < 3; i++) Jp.a[i][j] = JF.a[i][j];
            for (int i = 0, k = 0; i < 3; i++)
                if (mask[3 + i]) { for (int j = 0; j < n; j++) Jo.a[k][j] = JF.a[3 + i][j]; k++; }
            double w = manipulability_of(&Jp);
            double lam2 = w < w0 ? o.lambda0 * o.lambda0 * (1 - (w / w0) * (w / w0)) : 0;
            res.lambdaMax = fmax(res.lambdaMax, sqrt(lam2));
            MN Jpp = damped_pinv(&Jp, lam2);
            double dq1[MAXJ];
            mn_mulv(&Jpp, eF, dq1);
            MN JpJ = mn_mul(&Jpp, &Jp);
            MN P = mn_eye(n);
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) P.a[i][j] -= JpJ.a[i][j];
            MN JoP = mn_mul(&Jo, &P);
            double Jodq1[3], resid[3], dq2[MAXJ];
            mn_mulv(&Jo, dq1, Jodq1);
            for (int i = 0; i < no; i++) resid[i] = eo[i] - Jodq1[i];
            MN JoPp = damped_pinv(&JoP, 1e-4);
            mn_mulv(&JoPp, resid, dq2);
            for (int i = 0; i < n; i++) dq[i] = dq1[i] + 0.5 * dq2[i];
            double mx = 0;
            for (int i = 0; i < n; i++) mx = fmax(mx, fabs(dq[i]));
            for (int i = 0; i < n; i++) {
                if (mx > o.maxStep) dq[i] *= o.maxStep / mx;
                q[i] += dq[i];
            }
            if (o.clamp) robot_clamp(r, q);
        } else {
            double e[6];
            mask_vec(eF, mask, 0, 6, e);
            err = vnorm(e, m);
            if (err < o.tol) break;
            MN J = masked_rows(&JF, mask);
            double w = manipulability_of(&J);
            double lamSing = (w < w0 && err > 1e-3) ? o.lambda0 * o.lambda0 * (1 - (w / w0) * (w / w0)) : 0;
            int accepted = 0;
            for (int tries = 0; tries < 8 && !accepted; tries++) {
                double lam2 = lamSing + mu;
                res.lambdaMax = fmax(res.lambdaMax, sqrt(lam2));
                MN Jp = damped_pinv(&J, lam2);
                double d[MAXJ], qn[MAXJ], mx = 0;
                mn_mulv(&Jp, e, d);
                for (int i = 0; i < n; i++) mx = fmax(mx, fabs(d[i]));
                for (int i = 0; i < n; i++) {
                    if (mx > o.maxStep) d[i] *= o.maxStep / mx;
                    qn[i] = q[i] + d[i];
                }
                if (o.clamp) robot_clamp(r, qn);
                double en6[6], en[6];
                pose_error(robot_fk_tcp(r, qn), Td, en6);
                mask_vec(en6, mask, 0, 6, en);
                if (vnorm(en, m) < err) {
                    memcpy(q, qn, sizeof(double) * n);
                    mu *= 0.2;
                    if (mu < 1e-12) mu = 0;
                    accepted = 1;
                } else mu = mu * 10 + 1e-5;
            }
            if (!accepted) {
                for (int i = 0; i < n; i++) q[i] += (rnd01(&seed) - 0.5) * 0.05;
                robot_clamp(r, q);
                mu = 1e-3;
            }
        }
    }
    if (!priority) {
        double e6[6], e[6];
        pose_error(robot_fk_tcp(r, q), Td, e6);
        mask_vec(e6, mask, 0, 6, e);
        err = vnorm(e, m);
    }
    memcpy(res.q, q, sizeof(double) * n);
    res.iterations = it;
    res.error = err;
    res.success = err < fmax(o.tol * 10, 1e-10);
    return res;
}

IKRes solve_ik(const Robot *r, M4 T, const double *qSeed, int method, int maxIter) {
    IKRes o;
    memset(&o, 0, sizeof o);
    if ((method == IK_AUTO || method == IK_ANALYTIC) && ik_analytic_support(r, NULL)) {
        IKSol sols[8], best;
        int ns = ik_analytic(r, T, qSeed, sols);
        if (ik_closest(r, sols, ns, qSeed, 1, &best)) {
            memcpy(o.q, best.q, sizeof(double) * r->n);
            o.ok = 1; o.analytic = 1; o.error = best.err;
            return o;
        }
        if (method == IK_ANALYTIC) {
            memcpy(o.q, qSeed, sizeof(double) * r->n);
            o.analytic = 1; o.error = 1e300;
            o.msg = ns ? "rozwiązania poza ograniczeniami przegubów" : "poza przestrzenią roboczą";
            return o;
        }
    }
    IKNumOpt op = iknum_default();
    op.maxIter = maxIter;
    IKNumRes nr = ik_numeric(r, T, qSeed, &op);
    memcpy(o.q, nr.q, sizeof(double) * r->n);
    o.ok = nr.success; o.error = nr.error;
    o.msg = nr.success ? NULL : "IK numeryczna nie zbiegła";
    return o;
}

/* ---------------------------------------------------------------- mechanizm chwytaka */
static M4 rot_about(V3 c, V3 n, double a, V3 to) { /* obrót o a wokół osi n przez c, potem c trafia w to */
    M3 R = m3_rotaxis(n, a);
    return m4_from_rp(R, v3_sub(to, m3_mulv(R, c)));
}
static double angle_about(V3 n, V3 a, V3 b) { return atan2(v3_dot(n, v3_cross(a, b)), v3_dot(a, b)); }

M4 fourbar_T(const FourBar *b, int part, double grip) {
    V3 n = v3_cross(v3_sub(b->B, b->A), v3_sub(b->C, b->A));
    n = v3_scale(n, 1 / fmax(1e-12, v3_norm(n)));
    M4 crank = rot_about(b->A, n, b->open * grip, b->A);
    if (part == BAR_CRANK) return crank;
    /* D' = przecięcie okręgów wokół C i B', po tej samej stronie prostej C–B co w pozie zamkniętej */
    V3 B = v3_add(m3_mulv(m4_rot(crank), b->B), m4_pos(crank)), cb = v3_sub(B, b->C), cd = v3_sub(b->D, b->C);
    double L = fmax(1e-9, v3_norm(cb)), rc = v3_norm(cd), rb = v3_norm(v3_sub(b->D, b->B));
    double a = (rc * rc - rb * rb + L * L) / (2 * L), h = sqrt(fmax(0, rc * rc - a * a));
    if (v3_dot(n, v3_cross(v3_sub(b->B, b->C), cd)) < 0) h = -h;
    V3 u = v3_scale(cb, 1 / L), D = v3_add(b->C, v3_add(v3_scale(u, a), v3_scale(v3_cross(n, u), h)));
    if (part == BAR_ROCKER) return rot_about(b->C, n, angle_about(n, cd, v3_sub(D, b->C)), b->C);
    return rot_about(b->B, n, angle_about(n, v3_sub(b->D, b->B), v3_sub(D, B)), B);
}

int mesh_moves(const MeshDef *d) { return d->hasGripperMove || d->bar > 0; }

M4 mesh_grip_T(const Robot *r, const MeshDef *d, V3 dir, double grip) {
    if (d->bar > 0 && d->bar <= r->nBar) return fourbar_T(&r->bar[d->bar - 1], d->barPart, grip);
    return d->hasGripperMove ? m4_trans(dir.x * (grip - 0.5), dir.y * (grip - 0.5), dir.z * (grip - 0.5)) : m4_identity();
}

double grip_width(const Robot *r, double grip) {
    if (r->nBar < 2) return grip * r->gripStroke;
    /* palce stykają się w TCP, gdy chwytak jest zamknięty */
    V3 p = m4_pos(m4_mul(r->flange, r->tool)), q[2];
    for (int k = 0; k < 2; k++) {
        M4 T = fourbar_T(&r->bar[k], BAR_COUPLER, grip);
        q[k] = v3_add(m3_mulv(m4_rot(T), p), m4_pos(T));
    }
    return v3_norm(v3_sub(q[0], q[1]));
}

double grip_for_width(const Robot *r, double w) {
    double lo = 0, hi = 1;
    if (w >= grip_width(r, 1)) return 1;
    for (int i = 0; i < 30; i++) {
        double m = (lo + hi) / 2;
        if (grip_width(r, m) < w) lo = m; else hi = m;
    }
    return hi;
}
