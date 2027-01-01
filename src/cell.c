#include "cell.h"
#include "platform.h"
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------------ GJK */
static V3 support(const Shape *s, V3 d) {
    if (s->kind == SH_TRI || s->kind == SH_SEG) {
        V3 b = s->p[0];
        for (int i = 1; i < (s->kind == SH_TRI ? 3 : 2); i++) if (v3_dot(s->p[i], d) > v3_dot(b, d)) b = s->p[i];
        return b;
    }
    if (s->kind == SH_SPHERE) return m4_pos(s->T);
    const double *m = s->T.m;
    V3 l = {m[0] * d.x + m[4] * d.y + m[8] * d.z, m[1] * d.x + m[5] * d.y + m[9] * d.z, m[2] * d.x + m[6] * d.y + m[10] * d.z}, p;
    if (s->kind == SH_BOX) p = v3(l.x >= 0 ? s->h.x : -s->h.x, l.y >= 0 ? s->h.y : -s->h.y, l.z >= 0 ? s->h.z : -s->h.z);
    else {
        double k = hypot(l.x, l.y);
        k = k > 1e-12 ? s->h.x / k : 0;
        p = v3(l.x * k, l.y * k, l.z >= 0 ? s->h.z : -s->h.z);
    }
    return m4_apply(s->T, p);
}

static V3 comb(V3 a, V3 b, double t) { return v3_add(a, v3_scale(v3_sub(b, a), t)); }

/* punkt trójkąta najbliższy początkowi układu (Ericson, RTCD 5.1.5); mask = wykorzystane wierzchołki */
static V3 near_tri(V3 a, V3 b, V3 c, int *mask) {
    V3 ab = v3_sub(b, a), ac = v3_sub(c, a);
    double d1 = -v3_dot(ab, a), d2 = -v3_dot(ac, a);
    if (d1 <= 0 && d2 <= 0) { *mask = 1; return a; }
    double d3 = -v3_dot(ab, b), d4 = -v3_dot(ac, b);
    if (d3 >= 0 && d4 <= d3) { *mask = 2; return b; }
    double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) { *mask = 3; return comb(a, b, d1 / (d1 - d3)); }
    double d5 = -v3_dot(ab, c), d6 = -v3_dot(ac, c);
    if (d6 >= 0 && d5 <= d6) { *mask = 4; return c; }
    double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) { *mask = 5; return comb(a, c, d2 / (d2 - d6)); }
    double va = d3 * d6 - d5 * d4;
    if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) { *mask = 6; return comb(b, c, (d4 - d3) / ((d4 - d3) + (d5 - d6))); }
    double k = 1 / (va + vb + vc);
    *mask = 7;
    return v3_add(a, v3_add(v3_scale(ab, vb * k), v3_scale(ac, vc * k)));
}

/* odległość brył; gdy na pewno większa niż limit, kończy wcześniej i zwraca dolne oszacowanie */
static double gjk(const Shape *A, const Shape *B, double limit) {
    double rr = A->r + B->r;
    limit += rr;
    V3 s[4], v = v3_sub(support(A, v3(1, 0, 0)), support(B, v3(-1, 0, 0)));
    int n = 1;
    s[0] = v;
    double best = DBL_MAX;
    for (int it = 0; it < 64; it++) {
        double vv = v3_dot(v, v);
        if (vv < 1e-16) return 0;
        if (vv >= best * (1 - 1e-12)) break; /* brak postępu */
        best = vv;
        V3 w = v3_sub(support(A, v3_scale(v, -1)), support(B, v));
        double vw = v3_dot(v, w), len = sqrt(vv);
        if (vw > 0 && vw / len > limit) return vw / len - rr;
        if (vv - vw <= 1e-9 * vv) break;
        s[n++] = w;
        int mask = 0;
        if (n == 2) {
            V3 d = v3_sub(s[1], s[0]);
            double t = -v3_dot(s[0], d) / fmax(v3_dot(d, d), 1e-300);
            if (t <= 0) { v = s[0]; mask = 1; } else if (t >= 1) { v = s[1]; mask = 2; } else { v = comb(s[0], s[1], t); mask = 3; }
        } else if (n == 3) v = near_tri(s[0], s[1], s[2], &mask);
        else {
            static const int F[4][4] = {{0, 1, 2, 3}, {0, 2, 3, 1}, {0, 3, 1, 2}, {1, 3, 2, 0}};
            double bd = DBL_MAX;
            for (int f = 0; f < 4; f++) {
                V3 a = s[F[f][0]], b = s[F[f][1]], c = s[F[f][2]], nn = v3_cross(v3_sub(b, a), v3_sub(c, a));
                if (-v3_dot(a, nn) * v3_dot(v3_sub(s[F[f][3]], a), nn) > 0) continue; /* początek po stronie wnętrza */
                int m;
                V3 p = near_tri(a, b, c, &m);
                double d = v3_dot(p, p);
                if (d < bd) {
                    bd = d; v = p; mask = 0;
                    for (int k = 0; k < 3; k++) if (m >> k & 1) mask |= 1 << F[f][k];
                }
            }
            if (bd == DBL_MAX) return 0;
        }
        int k = 0;
        for (int i = 0; i < n; i++) if (mask >> i & 1) s[k++] = s[i];
        n = k;
    }
    return fmax(0, sqrt(v3_dot(v, v)) - rr);
}

double shape_dist(const Shape *a, const Shape *b) { return gjk(a, b, 1e30); }
static int touch(const Shape *a, const Shape *b, double margin) { return gjk(a, b, margin) <= margin; }

/* ------------------------------------------------------------------ BVH */
static void bvh_split(ColMesh *m, int ni) {
    int start = m->node[ni].start, cnt = m->node[ni].count;
    float lo[3] = {FLT_MAX, FLT_MAX, FLT_MAX}, hi[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX}, cl[3], ch[3];
    memcpy(cl, lo, sizeof lo); memcpy(ch, hi, sizeof hi);
    for (int t = start; t < start + cnt; t++) {
        const float *v = m->v + 9 * t;
        for (int k = 0; k < 3; k++) {
            float c = (v[k] + v[3 + k] + v[6 + k]) / 3;
            cl[k] = fminf(cl[k], c); ch[k] = fmaxf(ch[k], c);
            for (int j = 0; j < 3; j++) { lo[k] = fminf(lo[k], v[3 * j + k]); hi[k] = fmaxf(hi[k], v[3 * j + k]); }
        }
    }
    memcpy(m->node[ni].lo, lo, sizeof lo); memcpy(m->node[ni].hi, hi, sizeof hi);
    if (cnt <= 4) return;
    int ax = 0;
    for (int k = 1; k < 3; k++) if (ch[k] - cl[k] > ch[ax] - cl[ax]) ax = k;
    float mid = 0.5f * (cl[ax] + ch[ax]);
    int i = start, j = start + cnt;
    while (i < j) {
        float *v = m->v + 9 * i;
        if ((v[ax] + v[3 + ax] + v[6 + ax]) / 3 < mid) i++;
        else {
            float tmp[9], *w = m->v + 9 * --j;
            memcpy(tmp, v, sizeof tmp); memcpy(v, w, sizeof tmp); memcpy(w, tmp, sizeof tmp);
        }
    }
    if (i == start || i == start + cnt) i = start + cnt / 2; /* identyczne środki */
    int l = m->nn;
    m->nn += 2;
    m->node[l] = (BvhNode){.start = start, .count = i - start};
    m->node[l + 1] = (BvhNode){.start = i, .count = start + cnt - i};
    m->node[ni].left = l; m->node[ni].count = 0;
    bvh_split(m, l);
    bvh_split(m, l + 1);
}

ColMesh *colmesh_build(const float *tris, int nt) {
    if (nt < 1) return NULL;
    ColMesh *m = (ColMesh *)calloc(1, sizeof *m);
    m->v = (float *)malloc(sizeof(float) * 9 * nt);
    memcpy(m->v, tris, sizeof(float) * 9 * nt);
    m->nt = nt;
    m->node = (BvhNode *)calloc((size_t)nt * 2, sizeof(BvhNode));
    m->nn = 1;
    m->node[0].count = nt;
    bvh_split(m, 0);
    return m;
}

void colmesh_free(ColMesh *m) { if (m) { free(m->v); free(m->node); free(m); } }

static Shape tri_shape(const ColMesh *m, int t) {
    const float *v = m->v + 9 * t;
    Shape s = {.kind = SH_TRI};
    for (int k = 0; k < 3; k++) s.p[k] = v3(v[3 * k], v[3 * k + 1], v[3 * k + 2]);
    return s;
}

static Shape shape_in(const Shape *s, M4 inv) {
    Shape o = *s;
    if (s->kind == SH_TRI || s->kind == SH_SEG) for (int k = 0; k < 3; k++) o.p[k] = m4_apply(inv, s->p[k]);
    else o.T = m4_mul(inv, s->T);
    return o;
}

static int mesh_shape(const ColMesh *m, M4 Tm, const Shape *sw, double margin) {
    Shape s = shape_in(sw, m4_inv_rigid(Tm));
    double lo[3], hi[3], g = s.r + margin;
    for (int k = 0; k < 3; k++) {
        V3 d = v3(k == 0, k == 1, k == 2), a = support(&s, d), b = support(&s, v3_scale(d, -1));
        hi[k] = v3_dot(a, d) + g; lo[k] = v3_dot(b, d) - g;
    }
    int st[128], n = 0;
    st[n++] = 0;
    while (n) {
        const BvhNode *b = &m->node[st[--n]];
        if (b->lo[0] > hi[0] || b->hi[0] < lo[0] || b->lo[1] > hi[1] || b->hi[1] < lo[1] || b->lo[2] > hi[2] || b->hi[2] < lo[2]) continue;
        if (b->count) {
            for (int t = b->start; t < b->start + b->count; t++) {
                Shape tr = tri_shape(m, t);
                if (touch(&tr, &s, margin)) return 1;
            }
        } else if (n < 126) { st[n++] = b->left; st[n++] = b->left + 1; }
    }
    return 0;
}

/* rozłączność pudełek węzłów (test osi rozdzielających); R,t: układ B w układzie A */
static int nodes_apart(const BvhNode *a, const BvhNode *b, const double R[3][3], const double t[3], double margin) {
    double ea[3], eb[3], ca[3], cb[3], d[3], Q[3][3];
    for (int k = 0; k < 3; k++) {
        ea[k] = 0.5 * (a->hi[k] - a->lo[k]) + margin; ca[k] = 0.5 * (a->hi[k] + a->lo[k]);
        eb[k] = 0.5 * (b->hi[k] - b->lo[k]); cb[k] = 0.5 * (b->hi[k] + b->lo[k]);
    }
    for (int i = 0; i < 3; i++) {
        d[i] = t[i] - ca[i];
        for (int j = 0; j < 3; j++) { d[i] += R[i][j] * cb[j]; Q[i][j] = fabs(R[i][j]) + 1e-9; }
    }
    for (int i = 0; i < 3; i++) if (fabs(d[i]) > ea[i] + eb[0] * Q[i][0] + eb[1] * Q[i][1] + eb[2] * Q[i][2]) return 1;
    for (int j = 0; j < 3; j++)
        if (fabs(d[0] * R[0][j] + d[1] * R[1][j] + d[2] * R[2][j]) > eb[j] + ea[0] * Q[0][j] + ea[1] * Q[1][j] + ea[2] * Q[2][j]) return 1;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            int i1 = (i + 1) % 3, i2 = (i + 2) % 3, j1 = (j + 1) % 3, j2 = (j + 2) % 3;
            if (fabs(d[i2] * R[i1][j] - d[i1] * R[i2][j]) > ea[i1] * Q[i2][j] + ea[i2] * Q[i1][j] + eb[j1] * Q[i][j2] + eb[j2] * Q[i][j1]) return 1;
        }
    return 0;
}

static double node_size(const BvhNode *b) { return (b->hi[0] - b->lo[0]) + (b->hi[1] - b->lo[1]) + (b->hi[2] - b->lo[2]); }

/* trójkąt b w całości po jednej stronie płaszczyzny trójkąta a (dalej niż margines) */
static int plane_apart(const V3 *a, const V3 *b, double margin) {
    double ux = a[1].x - a[0].x, uy = a[1].y - a[0].y, uz = a[1].z - a[0].z, vx = a[2].x - a[0].x, vy = a[2].y - a[0].y, vz = a[2].z - a[0].z;
    double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx, m = margin * sqrt(nx * nx + ny * ny + nz * nz) + 1e-15, d[3];
    for (int i = 0; i < 3; i++) d[i] = (b[i].x - a[0].x) * nx + (b[i].y - a[0].y) * ny + (b[i].z - a[0].z) * nz;
    return (d[0] > m && d[1] > m && d[2] > m) || (d[0] < -m && d[1] < -m && d[2] < -m);
}

static int mesh_mesh(const ColMesh *a, M4 Ta, const ColMesh *b, M4 Tb, double margin) {
    M4 X = m4_mul(m4_inv_rigid(Ta), Tb);
    double R[3][3], t[3];
    for (int i = 0; i < 3; i++) { for (int j = 0; j < 3; j++) R[i][j] = X.m[4 * i + j]; t[i] = X.m[4 * i + 3]; }
    int st[512][2], n = 0;
    st[0][0] = st[0][1] = 0; n = 1;
    while (n) {
        n--;
        const BvhNode *x = &a->node[st[n][0]], *y = &b->node[st[n][1]];
        int ix = st[n][0], iy = st[n][1];
        if (nodes_apart(x, y, R, t, margin)) continue;
        if (x->count && y->count) {
            for (int j = y->start; j < y->start + y->count; j++) {
                Shape sb = tri_shape(b, j);
                sb = shape_in(&sb, X);
                for (int i = x->start; i < x->start + x->count; i++) {
                    Shape sa = tri_shape(a, i);
                    if (plane_apart(sa.p, sb.p, margin) || plane_apart(sb.p, sa.p, margin)) continue;
                    if (touch(&sa, &sb, margin)) return 1;
                }
            }
        } else if (n < 509) {
            if (y->count || (!x->count && node_size(x) >= node_size(y))) {
                st[n][0] = x->left; st[n++][1] = iy; st[n][0] = x->left + 1; st[n++][1] = iy;
            } else {
                st[n][0] = ix; st[n++][1] = y->left; st[n][0] = ix; st[n++][1] = y->left + 1;
            }
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ obiekty */
void cell_init(Cell *c) { memset(c, 0, sizeof *c); c->held = -1; }

CellObj *cell_add(Cell *c, int kind, int movable, V3 size, M4 T, unsigned color, const char *name) {
    if (c->n >= MAX_OBJ) return NULL;
    CellObj *o = &c->o[c->n++];
    memset(o, 0, sizeof *o);
    o->kind = kind; o->movable = movable; o->size = size; o->home = o->T = T; o->color = color; o->scale = 0.001;
    snprintf(o->name, sizeof o->name, "%s", name);
    return o;
}

void cell_remove(Cell *c, int i) {
    if (i < 0 || i >= c->n) return;
    memmove(&c->o[i], &c->o[i + 1], sizeof(CellObj) * (c->n - i - 1));
    c->n--;
    if (c->held == i) c->held = -1; else if (c->held > i) c->held--;
}

void cell_reset(Cell *c) { for (int i = 0; i < c->n; i++) c->o[i].T = c->o[i].home; c->held = -1; }

Shape obj_shape(const CellObj *o) {
    Shape s = {.T = o->T};
    switch (o->kind) {
    case OBJ_CYL: s.kind = SH_CYL; s.h = v3(o->size.x / 2, 0, o->size.z / 2); break;
    case OBJ_SPHERE: s.kind = SH_SPHERE; s.r = o->size.x / 2; break;
    default: s.kind = SH_BOX; s.h = v3_scale(o->size, 0.5); s.T = m4_mul(o->T, m4_trans(o->center.x, o->center.y, o->center.z));
    }
    return s;
}

/* lekko pomniejszona bryła: detal stojący na stole nie jest kolizją */
static Shape shrunk(Shape s) {
    double m = 0.001;
    if (s.kind == SH_SPHERE) { s.r = fmax(s.r - m, s.r * 0.9); return s; }
    s.h = v3(fmax(s.h.x - m, s.h.x * 0.9), fmax(s.h.y - m, s.h.y * 0.9), fmax(s.h.z - m, s.h.z * 0.9));
    return s;
}

double grab_tol(const Robot *r) { return fmax(0.004, r->reach * 0.012); }

int cell_grab(Cell *c, M4 tcp, double tol) {
    Shape p = {.kind = SH_SPHERE, .T = tcp};
    int best = -1;
    double bd = tol;
    if (c->held >= 0) return c->held;
    for (int i = 0; i < c->n; i++) {
        if (!c->o[i].movable) continue;
        Shape s = obj_shape(&c->o[i]);
        double d = shape_dist(&p, &s);
        if (d <= bd && (best < 0 || d < bd)) { bd = d; best = i; }
    }
    if (best >= 0) { c->held = best; c->rel = m4_mul(m4_inv_rigid(tcp), c->o[best].T); }
    return best;
}

int cell_release(Cell *c) {
    int h = c->held;
    if (h < 0) return -1;
    c->held = -1;
    CellObj *o = &c->o[h];
    /* opadanie: przesuwanie w dół o bezpieczną odległość aż do zetknięcia z inną bryłą lub podłogą */
    for (int it = 0; it < 4000; it++) {
        Shape s = obj_shape(o);
        double low = support(&s, v3(0, 0, -1)).z - s.r, d = low;
        if (low <= 1e-4) break;
        Shape in = shrunk(s);
        for (int i = 0; i < c->n; i++) {
            if (i == h) continue;
            Shape q = obj_shape(&c->o[i]);
            if (c->o[i].mesh ? mesh_shape(c->o[i].mesh, c->o[i].T, &in, 0) : touch(&in, &q, 0)) d = -1;
            else if (d > 0) d = fmin(d, fmax(shape_dist(&s, &q), 0.0005));
        }
        if (d < 0) break;
        o->T.m[11] -= d;
    }
    return h;
}

void cell_follow(Cell *c, M4 tcp) { if (c->held >= 0) c->o[c->held].T = m4_mul(tcp, c->rel); }

/* ------------------------------------------------------------------ symulacja chwytania */
static void ev_push(CellSim *s, GripEvent e) {
    if (s->n == s->cap) { s->cap = s->cap ? s->cap * 2 : 16; s->e = (GripEvent *)realloc(s->e, sizeof(GripEvent) * s->cap); }
    s->e[s->n++] = e;
}

void cellsim_build(CellSim *s, const Cell *start, const Robot *r, const Traj *t) {
    s->start = *start;
    s->n = 0;
    Cell *w = (Cell *)malloc(sizeof(Cell));
    *w = *start;
    for (int k = 1; k < t->n; k++) {
        int was = t->s[k - 1].grip < 0.5f, is = t->s[k].grip < 0.5f;
        if (was == is) continue;
        M4 tcp = robot_fk_tcp(r, t->s[k].q);
        cell_follow(w, tcp);
        if (is) { int i = cell_grab(w, tcp, grab_tol(r)); if (i >= 0) ev_push(s, (GripEvent){t->s[k].t, i, 1, w->rel}); }
        else { int i = cell_release(w); if (i >= 0) ev_push(s, (GripEvent){t->s[k].t, i, 0, w->o[i].T}); }
    }
    free(w);
}

void cellsim_state(const CellSim *s, double t, M4 tcp, Cell *out) {
    *out = s->start;
    for (int i = 0; i < s->n && s->e[i].t <= t + 1e-9; i++) {
        const GripEvent *e = &s->e[i];
        if (e->grab) { out->held = e->obj; out->rel = e->M; }
        else { out->held = -1; out->o[e->obj].T = e->M; }
    }
    cell_follow(out, tcp);
}

void cellsim_free(CellSim *s) { free(s->e); s->e = NULL; s->n = s->cap = 0; }

/* ------------------------------------------------------------------ robot */
double link_radius(const Robot *r) { return r->linkRadius > 0 ? r->linkRadius : fmax(0.012, r->reach * 0.03); }

void gripper_boxes(const Robot *r, M4 F, float grip, M4 T[3], V3 size[3]) {
    double rr = link_radius(r);
    double stroke = r->hasGripper ? r->gripStroke : fmax(0.02, r->reach * 0.05);
    double len = r->hasGripper ? r->gripLength : fmax(0.02, r->reach * 0.06);
    double tl = v3_norm(m4_pos(r->tool));
    if (tl > 1e-4 && tl < len) len = tl;
    T[0] = m4_mul(F, m4_trans(0, 0, rr * 0.4));
    size[0] = v3(rr * 1.4, stroke + rr * 1.2, rr * 0.8);
    for (int k = 0; k < 2; k++) {
        double s = k ? 1 : -1;
        T[k + 1] = m4_mul(F, m4_trans(0, s * (stroke / 2 * grip + rr * 0.175), rr * 0.8 + len / 2));
        size[k + 1] = v3(rr * 0.9, rr * 0.35, len);
    }
}

void robot_fit_gripper(Robot *r, double stroke, double len) {
    r->hasGripper = stroke > 0;
    if (stroke > 0) {
        r->gripStroke = stroke; r->gripLength = len;
        r->tool = m4_trans(0, 0, link_radius(r) * 0.8 + len * 0.85);
    } else r->tool = m4_identity();
    robot_build(r);
}

void colrobot_free(ColRobot *cr) { for (int i = 0; i < cr->n; i++) colmesh_free(cr->mesh[i]); memset(cr, 0, sizeof *cr); }

/* człony robota w bieżącej pozie: siatki albo kapsuły szkieletu, na końcu pudełka chwytaka */
typedef struct { int frame; const ColMesh *m; M4 T; Shape s; } Part;
#define MAX_PART (MAX_MESH + (MAXJ + 1) * MAX_ET * 2 + 4)

static int parts_build(const ColRobot *cr, const Robot *r, const double *q, float grip, Part *p) {
    FK f;
    robot_fk(r, q, &f, 1);
    int n = 0, moving = 0;
    for (int i = 0; i < cr->n; i++) {
        if (!cr->mesh[i]) continue;
        const MeshDef *d = &r->mesh[i];
        if (mesh_moves(d)) moving = 1;
        p[n++] = (Part){.frame = cr->frame[i], .m = cr->mesh[i], .T = m4_mul(f.T[cr->frame[i]], mesh_grip_T(r, d, cr->gripDir[i], grip))};
    }
    if (!n) {
        double rad = link_radius(r) * 0.75;
        for (int i = 0; i < r->n; i++)
            for (int k = 0; k + 1 < f.nskel[i]; k++) {
                V3 a = f.skel[i][k], b = f.skel[i][k + 1];
                if (v3_norm(v3_sub(a, b)) < 1e-6) continue;
                p[n++] = (Part){.frame = i, .s = {.kind = SH_SEG, .r = rad, .p = {a, b, b}}};
            }
    }
    if (r->hasGripper && !moving) {
        M4 T[3]; V3 sz[3];
        gripper_boxes(r, f.flange, grip, T, sz);
        for (int k = 0; k < 3; k++) p[n++] = (Part){.frame = r->n + 1, .s = {.kind = SH_BOX, .T = T[k], .h = v3_scale(sz[k], 0.5)}};
    }
    return n;
}

static int part_shape(const Part *a, const Shape *s, double margin) {
    return a->m ? mesh_shape(a->m, a->T, s, margin) : touch(&a->s, s, margin);
}
static int part_part(const Part *a, const Part *b, double margin) {
    if (a->m && b->m) return mesh_mesh(a->m, a->T, b->m, b->T, margin);
    return a->m ? mesh_shape(a->m, a->T, &b->s, margin) : part_shape(b, &a->s, margin);
}

void colrobot_learn(ColRobot *cr, const Robot *r) {
    memset(cr->allowed, 0, sizeof cr->allowed);
    double z[MAXJ] = {0};
    robot_clamp(r, z);
    Part *p = (Part *)malloc(sizeof(Part) * MAX_PART);
    for (int k = 0; k < 2; k++) {
        int n = parts_build(cr, r, k ? z : r->qHome, 1, p);
        for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n; j++) {
                int a = p[i].frame, b = p[j].frame;
                if (abs(a - b) < 2 || cr->allowed[a][b]) continue;
                if (part_part(&p[i], &p[j], 0.0005)) cr->allowed[a][b] = cr->allowed[b][a] = 1;
            }
    }
    free(p);
}

static int hit_add(ColHit *h, int n, int max, int link, int other, int self) {
    for (int i = 0; i < n; i++) if (h[i].link == link && h[i].other == other && h[i].self == self) return n;
    if (n < max) h[n++] = (ColHit){link, other, self};
    return n;
}

double cell_grip(const Cell *c, const Robot *r, M4 tcp, double grip) {
    if (c->held < 0 || r->gripStroke <= 0) return grip;
    const CellObj *o = &c->o[c->held];
    M4 L = m4_mul(m4_inv_rigid(tcp), o->T);
    double w = o->kind == OBJ_SPHERE ? o->size.x
             : o->kind == OBJ_CYL ? sqrt(fmax(0, 1 - L.m[6] * L.m[6])) * o->size.x + fabs(L.m[6]) * o->size.z
             : fabs(L.m[4]) * o->size.x + fabs(L.m[5]) * o->size.y + fabs(L.m[6]) * o->size.z;
    return fmax(grip, grip_for_width(r, w));
}

int cell_check(const ColRobot *cr, const Robot *r, const double *q, float grip, const Cell *c, const ColOpts *o, ColHit *hits, int maxHits) {
    static _Thread_local Part p[MAX_PART];
    if (c->held >= 0) grip = (float)cell_grip(c, r, robot_fk_tcp(r, q), grip);
    int np = parts_build(cr, r, q, grip, p), n = 0;
    Shape floor = {.kind = SH_BOX, .T = m4_trans(0, 0, -5.0005), .h = v3(100, 100, 5)};
    for (int i = 0; i < np; i++) {
        int fr = p[i].frame;
        if (fr == 0) continue; /* podstawa stoi na podłodze lub stole */
        if (o->floor && fr >= 2 && part_shape(&p[i], &floor, 0)) n = hit_add(hits, n, maxHits, fr, FLOOR_ID, 0);
        for (int k = 0; k < c->n; k++) {
            const CellObj *b = &c->o[k];
            /* detal wolno dotykać chwytakiem (ostatni człon), trzymany – także nadgarstkiem */
            if (b->movable && fr >= r->n - (k == c->held)) continue;
            Shape s = obj_shape(b);
            int hit;
            if (b->mesh) {
                Part ob = {.m = b->mesh, .T = b->T};
                hit = part_shape(&p[i], &s, o->margin) && part_part(&p[i], &ob, o->margin);
            } else hit = part_shape(&p[i], &s, o->margin);
            if (hit) n = hit_add(hits, n, maxHits, fr, k, 0);
        }
        if (o->self)
            for (int j = i + 1; j < np; j++) {
                int a = fr, b = p[j].frame;
                if (abs(a - b) < 2 || cr->allowed[a][b]) continue;
                if (part_part(&p[i], &p[j], 0)) n = hit_add(hits, n, maxHits, a < b ? a : b, a < b ? b : a, 1);
            }
    }
    if (c->held >= 0) {
        Shape s = shrunk(obj_shape(&c->o[c->held]));
        if (o->floor && touch(&s, &floor, 0)) n = hit_add(hits, n, maxHits, -1, FLOOR_ID, 0);
        for (int k = 0; k < c->n; k++) {
            if (k == c->held) continue;
            Shape b = obj_shape(&c->o[k]);
            if (c->o[k].mesh ? mesh_shape(c->o[k].mesh, c->o[k].T, &s, 0) : touch(&s, &b, 0)) n = hit_add(hits, n, maxHits, -1, k, 0);
        }
    }
    return n;
}

void hit_text(const ColHit *h, const Cell *c, const Robot *r, char *out, int cap) {
    char a[48], b[48];
    if (h->link < 0) snprintf(a, sizeof a, "trzymany detal");
    else if (h->link > r->n) snprintf(a, sizeof a, "chwytak");
    else snprintf(a, sizeof a, "człon %d", h->link);
    if (h->self) { if (h->other > r->n) snprintf(b, sizeof b, "chwytak"); else snprintf(b, sizeof b, "człon %d", h->other); }
    else snprintf(b, sizeof b, "%s", h->other == FLOOR_ID ? "podłoga" : c->o[h->other].name);
    snprintf(out, cap, "%s ↔ %s", a, b);
}

/* ------------------------------------------------------------------ przykład: paletyzacja */
/* Dwa układy: siatka 2×2 ze stałą orientacją chwytaka (program z przesunięciami SHIFT) albo – gdy robot nie potrafi
 * utrzymać orientacji, np. ma trzy osie równoległe – trzy detale na łuku, każdy z własnym nauczonym punktem. */
typedef struct {
    Robot *r; ColRobot *cr; Cell *c; const MotionLimits *lim;
    ProgResult *res; CellSim sim; Cell *st;
    double s, pitch, up; char *src;
} Demo;

static int demo_try(Demo *d, const V3 *at, const M3 *rot, int npt, const V3 *item, int nitem, TeachPoint *tp) {
    Robot *r = d->r;
    double s = d->s;
    memset(tp, 0, sizeof(TeachPoint) * npt);
    for (int k = 0; k < npt; k++) {
        IKRes ik = solve_ik(r, m4_from_rp(rot[k], at[k]), r->qHome, IK_AUTO, 200);
        if (!ik.ok) return 0;
        memcpy(tp[k].q, ik.q, sizeof ik.q);
        if (npt == 2) snprintf(tp[k].name, 32, "%s", k ? "place" : "pick");
        else snprintf(tp[k].name, 32, "%s%d", k < npt / 2 ? "pick" : "place", k % (npt / 2) + 1);
    }
    prog_run(r, d->src, r->qHome, tp, npt, d->lim, 1, d->res);
    if (d->res->nerr) return 0;
    Cell *c = d->c;
    cell_init(c);
    for (int k = 0; k < npt; k++) {
        double grid = npt == 2, top = at[k].z - s / 2, w = grid ? d->pitch + s * 1.9 : s * 1.8, th = fmin(top, s * 0.5);
        double x = at[k].x + (grid ? d->pitch / 2 : 0), y = at[k].y + (grid ? d->pitch / 2 : 0);
        int src = k < npt / 2;
        cell_add(c, OBJ_BOX, 0, v3(w, w, th), m4_trans(x, y, top - th / 2), src ? 0x94a3b8 : 0xb08968, src ? "Stół" : "Paleta");
        if (top - th > 0.002) cell_add(c, OBJ_CYL, 0, v3(s, 0, top - th), m4_trans(x, y, (top - th) / 2), 0x64748b, src ? "Noga stołu" : "Noga palety");
    }
    static const unsigned col[4] = {0xef4444, 0xf59e0b, 0x10b981, 0x3b82f6};
    for (int i = 0; i < nitem; i++) {
        char nm[32];
        snprintf(nm, sizeof nm, "Detal %d", i + 1);
        cell_add(c, npt == 2 ? OBJ_BOX : OBJ_CYL, 1, v3(s, s, s), m4_trans(item[i].x, item[i].y, item[i].z), col[i], nm);
    }
    cellsim_build(&d->sim, c, r, &d->res->traj);
    if (d->sim.n != 2 * nitem) return 0;
    ColHit hit[MAX_HITS];
    ColOpts co = {1, 1, 0};
    for (int k = 0; k < d->res->traj.n; k += 8) {
        Sample *sm = &d->res->traj.s[k];
        cellsim_state(&d->sim, sm->t, robot_fk_tcp(r, sm->q), d->st);
        if (cell_check(d->cr, r, sm->q, sm->grip, d->st, &co, hit, MAX_HITS) > 0) return 0;
    }
    return 1;
}

int cell_demo(Robot *r, ColRobot *cr, Cell *c, const MotionLimits *lim, TeachPoint *pts, int *npts, char *src, int cap) {
    Robot r0 = *r;
    double R = r->reach, s = clampd(R * 0.05, 0.012, 0.09);
    int own = 0, ok = 0;
    for (int i = 0; i < r->nMesh; i++) if (mesh_moves(&r->mesh[i])) own = 1;
    if (!own && v3_norm(m4_pos(r->tool)) < 1e-6) robot_fit_gripper(r, s * 1.5, s * 1.4); /* także ozdobny chwytak z TCP na kołnierzu */
    colrobot_learn(cr, r);
    M4 H = robot_fk_tcp(r, r->qHome);
    V3 h = m4_pos(H), b0 = m4_pos(r->base), tz = m4_col(H, 2);
    double f = atan2(h.y - b0.y, h.x - b0.x), hr = hypot(h.x - b0.x, h.y - b0.y), t0 = plat_time();
    double rad[] = {hr, hr * 0.85, R * 0.55, R * 0.45, R * 0.65, R * 0.35, hr * 0.7};
    /* układ na łuku: poza HOME obrócona wokół osi podstawy (fw – kierunek narzędzia w poziomie, lat – jego przesunięcie w bok) */
    V3 fw = hypot(tz.x, tz.y) > 0.2 ? v3_normalize(v3(tz.x, tz.y, 0)) : v3(cos(f), sin(f), 0), side = v3(-fw.y, fw.x, 0);
    double lat = v3_dot(v3_sub(h, b0), side), down0 = atan2(-tz.z, v3_dot(tz, fw));
    b0.z = 0;
    /* coraz wyższy przejazd nad stołem: ruch PTP z HOME schodzi po skosie i mógłby zahaczyć o detale */
    static const double lift[] = {2.2, 3.6, 5.5}, spread[] = {35, 25, 50}, near0[] = {0.6, 1, 1.5}, down[] = {90, 65, 45};
    Demo d = {.r = r, .cr = cr, .c = c, .lim = lim, .s = s, .pitch = s * 1.9, .src = src};
    d.res = (ProgResult *)calloc(1, sizeof *d.res);
    d.st = (Cell *)malloc(sizeof(Cell));
    traj_init(&d.res->traj, r->n);
    TeachPoint tp[6];
    for (int mode = 0; mode < 2 && !ok; mode++)
        for (int iu = 0; iu < 3 && !ok; iu++) {
            double up = s * lift[iu], u = up * 1000, ht[] = {h.z - up, h.z - up * 0.5, R * 0.12, h.z * 0.6, R * 0.25, s};
            if (mode == 0)
                snprintf(src, cap,
                         "; Paletyzacja: 4 detale ze stołu na paletę\n; pick, place - pierwsze gniazda, i - numer detalu\n"
                         "SPEED 80\nHOME\nOPENI\nFOR i = 0 TO 3\n  dx = (i MOD 2) * %.1f\n  dy = INT(i / 2) * %.1f\n"
                         "  JMOVE SHIFT(pick BY dx, dy, %.1f)\n  LMOVE SHIFT(pick BY dx, dy, 0)\n  CLOSEI\n  LMOVE SHIFT(pick BY dx, dy, %.1f)\n"
                         "  JMOVE SHIFT(place BY dx, dy, %.1f)\n  LMOVE SHIFT(place BY dx, dy, 0)\n  OPENI\n  LMOVE SHIFT(place BY dx, dy, %.1f)\n"
                         "NEXT\nSIGNAL 1\nPRINT \"paleta gotowa\"\nHOME\n", d.pitch * 1000, d.pitch * 1000, u, u, u, u);
            else {
                int n = snprintf(src, cap, "; Przenoszenie 3 detali; każde gniazdo ma własny punkt\nSPEED 80\nHOME\nOPENI\n");
                for (int i = 1; i <= 3; i++)
                    n += snprintf(src + n, cap - n, "; detal %d\nJMOVE pick%d + (0, 0, %.1f)\nLMOVE pick%d\nCLOSEI\nLMOVE pick%d + (0, 0, %.1f)\n"
                                  "JMOVE place%d + (0, 0, %.1f)\nLMOVE place%d\nOPENI\nLMOVE place%d + (0, 0, %.1f)\n", i, i, u, i, i, u, i, u, i, i, u);
                snprintf(src + n, cap - n, "SIGNAL 1\nPRINT \"gotowe\"\nHOME\n");
            }
            for (int iz = 0; iz < 6 && !ok; iz++)
                for (int ir = 0; ir < 7 && !ok; ir++)
                    for (int is = 0; is < 3 && !ok; is++)
                        for (int yaw = 0; yaw < 4 && !ok; yaw++) {
                            double z = ht[iz];
                            if (z < s * 0.6 || plat_time() - t0 > (mode + 1) * 4) continue;
                            V3 at[6], item[4];
                            M3 D[6];
                            if (mode == 0) {
                                for (int k = 0; k < 2; k++) {
                                    double az = f + (k ? -1 : 1) * spread[is] * DEG;
                                    at[k] = v3(b0.x + rad[ir] * cos(az) - d.pitch / 2, b0.y + rad[ir] * sin(az) - d.pitch / 2, z);
                                    D[k] = m3_mul(m3_rotz(f + yaw * PI_D / 2), m3_rotx(PI_D)); /* narzędzie w dół */
                                }
                                for (int i = 0; i < 4; i++) item[i] = v3(at[0].x + (i % 2) * d.pitch, at[0].y + (i / 2) * d.pitch, z);
                                ok = demo_try(&d, at, D, 2, item, 4, tp);
                            } else {
                                double gap = fmax(15 * DEG, s * 2.4 / rad[ir]);
                                for (int k = 0; k < 6; k++) {
                                    double dz = (k < 3 ? 1 : -1) * (gap * near0[is] + (k % 3) * gap);
                                    M3 Rz = m3_rotz(dz);
                                    V3 p = v3_add(b0, m3_mulv(Rz, v3_add(v3_scale(fw, rad[ir]), v3_scale(side, lat))));
                                    at[k] = v3(p.x, p.y, z);
                                    D[k] = m3_mul(Rz, m3_mul(m3_rotaxis(side, (yaw < 3 ? down[yaw] * DEG - down0 : 0)), m4_rot(H)));
                                    if (k < 3) item[k] = at[k];
                                }
                                ok = demo_try(&d, at, D, 6, item, 3, tp);
                            }
                            if (ok) { *npts = mode ? 6 : 2; memcpy(pts, tp, sizeof(TeachPoint) * *npts); }
                        }
        }
    if (!ok) { *r = r0; cell_init(c); colrobot_learn(cr, r); }
    cellsim_free(&d.sim);
    traj_free(&d.res->traj);
    free(d.st);
    free(d.res);
    return ok;
}

/* ------------------------------------------------------------------ plik .cela */
static const char *KN[] = {"box", "cyl", "sphere", "mesh"};

int cell_save(const char *path, const Cell *c, const Robot *r, const TeachPoint *pts, int npts, const char *program) {
    FILE *f = plat_fopen(path, "wb");
    if (!f) return 0;
    fprintf(f, "# Stanowisko symulatora kinematyki; mm, stopnie\nrobot: %s\n", r->name);
    if (r->hasGripper) fprintf(f, "gripper: %.6g %.6g\n", r->gripStroke * 1000, r->gripLength * 1000);
    fprintf(f, "# object: typ detal x y z R P Y wymiary(3) kolor skala \"plik\" nazwa\n");
    for (int i = 0; i < c->n; i++) {
        const CellObj *o = &c->o[i];
        V3 p = m4_pos(o->home), e = r_to_rpy(m4_rot(o->home));
        fprintf(f, "object: %s %d %.15g %.15g %.15g %.15g %.15g %.15g %.15g %.15g %.15g %06x %.15g \"%s\" %s\n", KN[o->kind], o->movable, p.x * 1000, p.y * 1000,
                p.z * 1000, e.x / DEG, e.y / DEG, e.z / DEG, o->size.x * 1000, o->size.y * 1000, o->size.z * 1000, o->color, o->scale, o->file, o->name);
    }
    for (int k = 0; k < npts; k++) {
        fprintf(f, "point: %s", pts[k].name);
        for (int i = 0; i < r->n; i++) fprintf(f, " %.15g", r->L[i].type == JR ? pts[k].q[i] / DEG : pts[k].q[i] * 1000);
        fprintf(f, "\n");
    }
    fprintf(f, "program:\n%s", program);
    int ok = !ferror(f);
    return fclose(f) == 0 && ok;
}

int cell_load(const char *path, Cell *c, CellFile *cf, TeachPoint *pts, int *npts, char *err, int cap) {
    FILE *f = plat_fopen(path, "rb");
    if (!f) { snprintf(err, cap, "Nie można otworzyć pliku"); return 0; }
    char line[1024];
    int ln = 0, np = 0;
    cell_init(c);
    memset(cf, 0, sizeof *cf);
    while (fgets(line, sizeof line, f)) {
        ln++;
        line[strcspn(line, "\r\n")] = 0;
        if (!strncmp(line, "robot: ", 7)) snprintf(cf->robot, sizeof cf->robot, "%s", line + 7);
        else if (!strncmp(line, "gripper: ", 9)) {
            if (sscanf(line + 9, "%lf %lf", &cf->stroke, &cf->len) != 2) goto bad;
            cf->hasGripper = 1;
        } else if (!strncmp(line, "object: ", 8)) {
            char k[16];
            int mv, off = 0, kind = -1;
            double v[9], sc;
            unsigned col;
            if (sscanf(line + 8, "%15s %d %lf %lf %lf %lf %lf %lf %lf %lf %lf %x %lf \"%n", k, &mv, v, v + 1, v + 2, v + 3, v + 4, v + 5, v + 6, v + 7, v + 8, &col, &sc, &off) != 13 || !off) goto bad;
            for (int i = 0; i < 4; i++) if (!strcmp(k, KN[i])) kind = i;
            char *fn = line + 8 + off, *q = strchr(fn, '"');
            if (kind < 0 || !q) goto bad;
            *q = 0;
            M4 T = m4_xyz_rpy(v3(v[0] / 1000, v[1] / 1000, v[2] / 1000), v3(v[3] * DEG, v[4] * DEG, v[5] * DEG));
            CellObj *o = cell_add(c, kind, mv != 0, v3(v[6] / 1000, v[7] / 1000, v[8] / 1000), T, col, q[1] ? q + 2 : "obiekt");
            if (!o) goto bad;
            o->scale = sc;
            snprintf(o->file, sizeof o->file, "%s", fn);
        } else if (!strncmp(line, "point: ", 7) && np < MAX_POINTS) {
            int off = 0;
            TeachPoint tp;
            memset(&tp, 0, sizeof tp);
            if (sscanf(line + 7, "%31s%n", tp.name, &off) != 1) goto bad;
            char *s = line + 7 + off, *e;
            for (int i = 0; i < MAXJ; i++) { tp.q[i] = strtod(s, &e); if (e == s) break; s = e; }
            pts[np++] = tp;
        } else if (!strcmp(line, "program:")) {
            size_t n = fread(cf->program, 1, sizeof cf->program - 1, f);
            cf->program[n] = 0;
            break;
        } else if (line[0] && line[0] != '#') goto bad;
    }
    fclose(f);
    *npts = np;
    if (!cf->robot[0]) { snprintf(err, cap, "To nie jest plik stanowiska (brak linii robot:)"); return 0; }
    return 1;
bad:
    fclose(f);
    snprintf(err, cap, "Błąd w linii %d pliku stanowiska", ln);
    return 0;
}
