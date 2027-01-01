#include "traj.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

PVA quintic(double q0, double q1, double T, double t) {
    PVA r = {q1, 0, 0};
    if (T <= 0) return r;
    double tau = clampd(t / T, 0, 1), d = q1 - q0;
    double t2 = tau * tau, t3 = t2 * tau, t4 = t3 * tau;
    r.p = q0 + d * t3 * (10 - 15 * tau + 6 * t2);
    r.v = d * (30 * t2 - 60 * t3 + 30 * t4) / T;
    r.a = d * (60 * tau - 180 * t2 + 120 * t3) / (T * T);
    return r;
}

double quintic_min_time(double d, double vmax, double amax) {
    double ad = fabs(d);
    if (ad < 1e-12) return 0;
    return fmax(QUINTIC_VPEAK * ad / vmax, sqrt(QUINTIC_APEAK * ad / amax));
}

Trapezoid trapezoid(double L, double vmax, double amax) {
    Trapezoid tp = {0, 0, 0, amax, 0};
    if (L < 1e-15) return tp;
    double ta = vmax / amax, vpk = vmax;
    if (amax * ta * ta > L) { ta = sqrt(L / amax); vpk = amax * ta; }
    double tc = (L - amax * ta * ta) / vpk;
    tp.T = 2 * ta + tc; tp.ta = ta; tp.vpk = vpk; tp.L = L;
    return tp;
}

Trapezoid trapezoid_for_time(double L, double T, double accFraction) {
    Trapezoid tp = {fmax(T, 0), 0, 0, 0, 0};
    if (L < 1e-15 || T <= 0) return tp;
    double ta = accFraction * T, vpk = L / (T - ta);
    tp.ta = ta; tp.vpk = vpk; tp.a = vpk / ta; tp.L = L;
    return tp;
}

PVA trapezoid_at(const Trapezoid *tp, double t) {
    PVA r = {0, 0, 0};
    double T = tp->T, ta = tp->ta, vpk = tp->vpk, a = tp->a, L = tp->L;
    if (L == 0 || t <= 0) return r;
    if (t >= T) { r.p = L; return r; }
    if (t < ta) { r.p = 0.5 * a * t * t; r.v = a * t; r.a = a; return r; }
    if (t <= T - ta) { r.p = 0.5 * a * ta * ta + vpk * (t - ta); r.v = vpk; return r; }
    double td = T - t;
    r.p = L - 0.5 * a * td * td; r.v = a * td; r.a = -a;
    return r;
}

MotionLimits default_limits(void) {
    MotionLimits l = {50, 0.25, 1.0, 1.5, 0.25, 0.01};
    return l;
}

void traj_init(Traj *t, int nj) { memset(t, 0, sizeof *t); t->nj = nj; t->ok = 1; }
void traj_free(Traj *t) { free(t->s); memset(t, 0, sizeof *t); }
void traj_clear(Traj *t) { t->n = 0; t->ok = 1; t->err[0] = 0; }
Sample *traj_push(Traj *t) {
    if (t->n == t->cap) {
        int nc = t->cap ? t->cap * 2 : 1024;
        Sample *ns = (Sample *)realloc(t->s, sizeof(Sample) * nc);
        if (!ns) return NULL;
        t->s = ns; t->cap = nc;
    }
    Sample *s = &t->s[t->n++];
    memset(s, 0, sizeof *s);
    s->line = -1;
    return s;
}
double traj_duration(const Traj *t) { return t->n ? t->s[t->n - 1].t : 0; }

/* początek odcinka: jeśli trajektoria nie jest pusta, pierwsza próbka odcinka pokrywa się z ostatnią */
static double seg_t0(const Traj *out) { return out->n ? out->s[out->n - 1].t : 0; }

static void fill_speed(Traj *o, int from) {
    for (int k = from; k < o->n; k++) {
        int a = k - 1 < from ? from : k - 1, b = k + 1 >= o->n ? o->n - 1 : k + 1;
        double dt = o->s[b].t - o->s[a].t;
        o->s[k].v = dt > 0 ? v3_norm(v3_sub(o->s[b].tcp, o->s[a].tcp)) / dt : 0;
    }
}

static void differentiate(Traj *o, int from) {
    int n = o->nj;
    for (int pass = 0; pass < 2; pass++)
        for (int k = from; k < o->n; k++) {
            int a = k - 1 < from ? from : k - 1, b = k + 1 >= o->n ? o->n - 1 : k + 1;
            double dt = o->s[b].t - o->s[a].t;
            if (dt == 0) dt = 1;
            for (int i = 0; i < n; i++) {
                if (pass == 0) o->s[k].qd[i] = (o->s[b].q[i] - o->s[a].q[i]) / dt;
                else o->s[k].qdd[i] = (o->s[b].qd[i] - o->s[a].qd[i]) / dt;
            }
        }
    if (o->n > from)
        for (int i = 0; i < n; i++) { o->s[from].qd[i] = 0; o->s[o->n - 1].qd[i] = 0; }
}

int plan_ptp(const Robot *r, const double *q0, const double *q1, const MotionLimits *lim, double minDuration,
             Traj *out, int line, float grip) {
    double k = clampd(lim->speed / 100, 0.01, 1), T = 0;
    for (int i = 0; i < r->n; i++) {
        double vmax = r->L[i].vmax * k, amax = r->L[i].vmax / lim->accTime * k;
        T = fmax(T, quintic_min_time(q1[i] - q0[i], vmax, amax));
    }
    T = fmax(T, minDuration);
    int n = (int)ceil(T / lim->dt);
    if (n < 1) n = 1;
    double t0 = seg_t0(out);
    int from = out->n ? out->n - 1 : 0;
    for (int s = out->n ? 1 : 0; s <= n; s++) {
        double t = T == 0 ? 0 : (double)s / n * T;
        Sample *sm = traj_push(out);
        if (!sm) return 0;
        sm->t = t0 + t; sm->line = line; sm->grip = grip;
        for (int i = 0; i < r->n; i++) {
            PVA p = quintic(q0[i], q1[i], T, t);
            sm->q[i] = p.p; sm->qd[i] = p.v; sm->qdd[i] = p.a;
        }
        sm->tcp = m4_pos(robot_fk_tcp(r, sm->q));
    }
    fill_speed(out, from);
    return 1;
}

/* łuk: p(u) = c + R·(cos(u·ang)·e1 + sin(u·ang)·e2) */
typedef struct { V3 c, e1, e2; double R, ang; } Arc;

static int plan_path(const Robot *r, const double *q0, M4 T1, const MotionLimits *lim, Traj *out, int line, float grip, const Arc *arc) {
    const char *what = arc ? "ruch po łuku" : "ruch liniowy";
    double k = clampd(lim->speed / 100, 0.01, 1);
    M4 T0 = robot_fk_tcp(r, q0);
    V3 p0 = m4_pos(T0), p1 = m4_pos(T1);
    double L = arc ? arc->R * arc->ang : v3_norm(v3_sub(p1, p0));
    double ang = angle_between(m4_rot(T0), m4_rot(T1));
    Trapezoid tpP = trapezoid(L, lim->vLin * k, lim->aLin * k);
    Trapezoid tpR = trapezoid(ang, lim->wRot * k, lim->wRot * 4 * k);
    double T = fmax(fmax(tpP.T, tpR.T), 1e-3);
    double fr = fmax(fmax(tpP.T > 0 ? tpP.ta / T : 0, tpR.T > 0 ? tpR.ta / T : 0), 0.1);
    Trapezoid prof = trapezoid_for_time(1, T, fmin(0.5, fr));
    Quat qa = r_to_quat(m4_rot(T0)), qb = r_to_quat(m4_rot(T1));
    int n = (int)ceil(T / lim->dt);
    if (n < 2) n = 2;
    double t0 = seg_t0(out);
    int from = out->n ? out->n - 1 : 0;
    double qPrev[MAXJ];
    memcpy(qPrev, q0, sizeof(double) * r->n);
    int ok = 1;
    for (int s = 1; s <= n; s++) {
        double t = (double)s / n * T;
        double u = trapezoid_at(&prof, t).p;
        V3 p = v3_lerp(p0, p1, u);
        if (arc) p = v3_add(arc->c, v3_scale(v3_add(v3_scale(arc->e1, cos(u * arc->ang)), v3_scale(arc->e2, sin(u * arc->ang))), arc->R));
        M4 Tt = m4_from_rp(quat_to_r(slerp(qa, qb, u)), p);
        IKRes ik = solve_ik(r, Tt, qPrev, IK_AUTO, 80);
        if (!ik.ok) {
            snprintf(out->err, sizeof out->err, "%s niewykonalny w %.0f%% drogi (%s)", what, u * 100,
                     ik.msg ? ik.msg : "IK");
            ok = 0;
            break;
        }
        double q[MAXJ], jump = 0;
        for (int i = 0; i < r->n; i++) {
            q[i] = r->L[i].type == JR ? qPrev[i] + wrap_angle(ik.q[i] - qPrev[i]) : ik.q[i];
            jump = fmax(jump, fabs(q[i] - qPrev[i]));
        }
        if (jump > 0.5) {
            snprintf(out->err, sizeof out->err,
                     "%s przechodzi przez osobliwość (skok przegubu %.0f°) w %.0f%% drogi", what, jump / DEG, u * 100);
            ok = 0;
            break;
        }
        if (out->n == 0) { /* pierwsza próbka = start */
            Sample *s0 = traj_push(out);
            s0->t = t0; s0->line = line; s0->grip = grip;
            memcpy(s0->q, q0, sizeof(double) * r->n);
            s0->tcp = p0;
        }
        Sample *sm = traj_push(out);
        if (!sm) { ok = 0; break; }
        sm->t = t0 + t; sm->line = line; sm->grip = grip;
        memcpy(sm->q, q, sizeof(double) * r->n);
        sm->tcp = p;
        memcpy(qPrev, q, sizeof qPrev);
    }
    differentiate(out, from);
    fill_speed(out, from);
    if (!ok) out->ok = 0;
    return ok;
}

int plan_lin(const Robot *r, const double *q0, M4 T1, const MotionLimits *lim, Traj *out, int line, float grip) {
    return plan_path(r, q0, T1, lim, out, line, grip, NULL);
}

int plan_circ(const Robot *r, const double *q0, V3 via, M4 T1, const MotionLimits *lim, Traj *out, int line, float grip) {
    V3 p0 = m4_pos(robot_fk_tcp(r, q0)), a = v3_sub(via, p0), b = v3_sub(m4_pos(T1), p0), n = v3_cross(a, b);
    double nn = v3_dot(n, n);
    if (nn < 1e-12 * v3_dot(a, a) * v3_dot(b, b) || nn < 1e-24) {
        snprintf(out->err, sizeof out->err, "łuk: trzy punkty leżą na jednej prostej");
        out->ok = 0;
        return 0;
    }
    /* środek okręgu opisanego na trójkącie (p0, via, p1) */
    V3 rel = v3_scale(v3_add(v3_scale(v3_cross(n, a), v3_dot(b, b)), v3_scale(v3_cross(b, n), v3_dot(a, a))), 1 / (2 * nn));
    Arc arc;
    arc.c = v3_add(p0, rel);
    arc.R = v3_norm(rel);
    arc.e1 = v3_scale(rel, -1 / arc.R);
    arc.e2 = v3_cross(v3_normalize(n), arc.e1);
    V3 e = v3_sub(m4_pos(T1), arc.c);
    arc.ang = atan2(v3_dot(e, arc.e2), v3_dot(e, arc.e1));
    if (arc.ang <= 0) arc.ang += 2 * PI_D;
    return plan_path(r, q0, T1, lim, out, line, grip, &arc);
}

int plan_dwell(const Robot *r, const double *q, double T, double dt, Traj *out, int line, float grip) {
    int n = (int)ceil(T / dt);
    if (n < 1) n = 1;
    double t0 = seg_t0(out);
    V3 p = m4_pos(robot_fk_tcp(r, q));
    for (int s = out->n ? 1 : 0; s <= n; s++) {
        Sample *sm = traj_push(out);
        if (!sm) return 0;
        sm->t = t0 + (double)s / n * T; sm->line = line; sm->grip = grip;
        memcpy(sm->q, q, sizeof(double) * r->n);
        sm->tcp = p;
    }
    return 1;
}

int traj_sample_at(const Traj *t, double time, double *q, float *grip) {
    int N = t->n;
    if (N == 0) return 0;
    if (time <= t->s[0].t) { memcpy(q, t->s[0].q, sizeof(double) * t->nj); if (grip) *grip = t->s[0].grip; return 0; }
    if (time >= t->s[N - 1].t) {
        memcpy(q, t->s[N - 1].q, sizeof(double) * t->nj);
        if (grip) *grip = t->s[N - 1].grip;
        return N - 1;
    }
    int lo = 0, hi = N - 1;
    while (hi - lo > 1) {
        int mid = (lo + hi) / 2;
        if (t->s[mid].t <= time) lo = mid; else hi = mid;
    }
    double dt = t->s[hi].t - t->s[lo].t, u = dt > 0 ? (time - t->s[lo].t) / dt : 0;
    for (int i = 0; i < t->nj; i++) q[i] = t->s[lo].q[i] + (t->s[hi].q[i] - t->s[lo].q[i]) * u;
    if (grip) *grip = t->s[lo].grip + (t->s[hi].grip - t->s[lo].grip) * (float)u;
    return lo;
}
