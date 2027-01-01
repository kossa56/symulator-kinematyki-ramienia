#include "modelio.h"
#include "platform.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void robot_defaults(Robot *r) {
    memset(r, 0, sizeof *r);
    r->base = r->tool = r->flange = m4_identity();
    r->colLink = 0xc8ccd2; r->colJoint = 0x454b55; r->colAccent = 0x338ced;
    r->linkRadius = 0;
    r->drawSkeleton = 1;
    r->order = 1000;
}

static char *trim(char *s) {
    while (*s && isspace((unsigned char)*s)) s++;
    char *e = s + strlen(s);
    while (e > s && isspace((unsigned char)e[-1])) *--e = 0;
    return s;
}

static void dir_of(const char *path, char *dir, int cap) {
    snprintf(dir, cap, "%s", path);
    char *a = strrchr(dir, '\\'), *b = strrchr(dir, '/');
    char *s = a > b ? a : b;
    if (s) *s = 0; else snprintf(dir, cap, ".");
}

static int is_abs(const char *p) { return (p[0] && p[1] == ':') || p[0] == '\\' || p[0] == '/'; }

static unsigned parse_color(const char *s) {
    if (*s == '#') s++;
    return (unsigned)strtoul(s, NULL, 16) & 0xffffff;
}

/* czyta do max liczb; zwraca liczbę przeczytanych i ustawia *rest na resztę tekstu */
static int read_nums(char *s, double *v, int max, char **rest) {
    int n = 0;
    char *p = s, *end;
    while (n < max) {
        while (isspace((unsigned char)*p)) p++;
        double x = strtod(p, &end);
        if (end == p) break;
        v[n++] = x;
        p = end;
    }
    if (rest) *rest = trim(p);
    return n;
}

/* następny token: "w cudzysłowie" lub do spacji */
static char *next_tok(char **ps) {
    char *p = *ps;
    while (isspace((unsigned char)*p)) p++;
    if (!*p) { *ps = p; return NULL; }
    char *t;
    if (*p == '"') {
        t = ++p;
        while (*p && *p != '"') p++;
    } else {
        t = p;
        while (*p && !isspace((unsigned char)*p)) p++;
    }
    if (*p) *p++ = 0;
    *ps = p;
    return t;
}

static M4 pose6(const double *v, double L, double A) {
    return m4_xyz_rpy(v3(v[0] * L, v[1] * L, v[2] * L), v3(v[3] * A, v[4] * A, v[5] * A));
}

int robot_load(const char *path, Robot *r, char *err, int errCap) {
    FILE *f = plat_fopen(path, "rb");
    if (!f) { snprintf(err, errCap, "nie można otworzyć pliku %s", path); return 0; }
    robot_defaults(r);
    snprintf(r->path, sizeof r->path, "%s", path);
    char dir[260];
    dir_of(path, dir, sizeof dir);
    double Lu = 1, Au = 1; /* jednostki → SI */
    char line[1024];
    int lineNo = 0, nHome = 0;
    double home[MAXJ] = {0};
    while (fgets(line, sizeof line, f)) {
        lineNo++;
        char *s = line;
        if (lineNo == 1 && (unsigned char)s[0] == 0xEF) s += 3; /* BOM */
        s = trim(s);
        if (!*s || *s == '#') continue;
        char *colon = strchr(s, ':');
        if (!colon) { snprintf(err, errCap, "linia %d: brak ':'", lineNo); fclose(f); return 0; }
        *colon = 0;
        char *key = trim(s), *val = trim(colon + 1);
        double v[16];
        char *rest;
        if (!strcmp(key, "name")) snprintf(r->name, sizeof r->name, "%s", val);
        else if (!strcmp(key, "id")) snprintf(r->id, sizeof r->id, "%s", val);
        else if (!strcmp(key, "manufacturer")) snprintf(r->manufacturer, sizeof r->manufacturer, "%s", val);
        else if (!strcmp(key, "group")) snprintf(r->group, sizeof r->group, "%s", val);
        else if (!strcmp(key, "description")) snprintf(r->description, sizeof r->description, "%s", val);
        else if (!strcmp(key, "order")) r->order = atoi(val);
        else if (!strcmp(key, "approximate")) r->approximate = atoi(val);
        else if (!strcmp(key, "skeleton")) r->drawSkeleton = atoi(val);
        else if (!strcmp(key, "linkradius")) r->linkRadius = atof(val) * Lu;
        else if (!strcmp(key, "convention")) r->modified = !strncmp(val, "mod", 3);
        else if (!strcmp(key, "units")) {
            Lu = strstr(val, "mm") ? 0.001 : 1;
            Au = strstr(val, "deg") ? DEG : 1;
        } else if (!strcmp(key, "joint") || !strcmp(key, "urdfjoint")) {
            int urdf = key[0] == 'u';
            if (r->n >= MAXJ) { snprintf(err, errCap, "linia %d: za dużo przegubów (maks. %d)", lineNo, MAXJ); fclose(f); return 0; }
            char t = (char)toupper((unsigned char)val[0]);
            if (t != 'R' && t != 'P') { snprintf(err, errCap, "linia %d: typ przegubu R lub P", lineNo); fclose(f); return 0; }
            int need = urdf ? 11 : 6;
            int n = read_nums(val + 1, v, urdf ? 12 : 7, &rest);
            if (n < need) { snprintf(err, errCap, "linia %d: za mało liczb (%d/%d)", lineNo, n, need); fclose(f); return 0; }
            int i = r->n++;
            int type = t == 'R' ? JR : JP;
            double qu = type == JR ? Au : Lu;
            if (urdf) {
                r->kind = KIND_URDF;
                UrdfJoint *u = &r->uj[i];
                u->type = type;
                u->origin = pose6(v, Lu, Au);
                u->axis = v3_normalize(v3(v[6], v[7], v[8]));
                u->qlim[0] = v[9] * qu; u->qlim[1] = v[10] * qu;
                if (n > 11) r->vmax[i] = v[11] * qu;
                snprintf(u->name, sizeof u->name, "%s", *rest ? rest : "");
                if (!*rest) snprintf(u->name, sizeof u->name, "J%d", i + 1);
            } else {
                DHRow *d = &r->dh[i];
                d->type = type;
                d->theta = v[0] * Au; d->d = v[1] * Lu; d->a = v[2] * Lu; d->alpha = v[3] * Au;
                d->qlim[0] = v[4] * qu; d->qlim[1] = v[5] * qu;
                if (n > 6) r->vmax[i] = v[6] * qu;
                snprintf(d->name, sizeof d->name, "%s", rest);
            }
        } else if (!strcmp(key, "base") || !strcmp(key, "tool") || !strcmp(key, "flange")) {
            if (read_nums(val, v, 6, NULL) != 6) { snprintf(err, errCap, "linia %d: %s wymaga 6 liczb", lineNo, key); fclose(f); return 0; }
            M4 m = pose6(v, Lu, Au);
            if (key[0] == 'b') r->base = m; else if (key[0] == 't') r->tool = m; else r->flange = m;
        } else if (!strcmp(key, "home")) {
            nHome = read_nums(val, home, MAXJ, NULL);
        } else if (!strcmp(key, "mask")) {
            double m[6];
            if (read_nums(val, m, 6, NULL) == 6) { r->hasTaskMask = 1; for (int i = 0; i < 6; i++) r->taskMask[i] = m[i] != 0; }
        } else if (!strcmp(key, "colors")) {
            char *p = val, *t1 = next_tok(&p), *t2 = next_tok(&p), *t3 = next_tok(&p);
            if (t1) r->colLink = parse_color(t1);
            if (t2) r->colJoint = parse_color(t2);
            if (t3) r->colAccent = parse_color(t3);
        } else if (!strcmp(key, "fourbar")) {
            double g[14];
            int id = read_nums(val, g, 14, NULL) == 14 ? (int)g[0] : 0;
            if (id < 1 || id > MAX_BAR) { snprintf(err, errCap, "linia %d: fourbar: oczekiwano: nr (1–%d), 4 punkty x y z, kąt", lineNo, MAX_BAR); fclose(f); return 0; }
            FourBar *b = &r->bar[id - 1];
            V3 *pt[4] = {&b->A, &b->B, &b->C, &b->D};
            for (int k = 0; k < 4; k++) *pt[k] = v3(g[1 + 3 * k] * 1e-3, g[2 + 3 * k] * 1e-3, g[3 + 3 * k] * 1e-3);
            b->open = g[13] * DEG;
            if (id > r->nBar) r->nBar = id;
        } else if (!strcmp(key, "gripper")) {
            if (read_nums(val, v, 2, NULL) == 2) { r->hasGripper = 1; r->gripStroke = v[0] * Lu; r->gripLength = v[1] * Lu; }
        } else if (!strcmp(key, "mesh")) {
            if (r->nMesh >= MAX_MESH) continue;
            MeshDef *m = &r->mesh[r->nMesh];
            memset(m, 0, sizeof *m);
            char *p = val, *file = next_tok(&p);
            if (!file) continue;
            if (!strncmp(file, "prim:", 5) || is_abs(file)) snprintf(m->file, sizeof m->file, "%s", file);
            else snprintf(m->file, sizeof m->file, "%s\\%s", dir, file);
            char *fr = next_tok(&p), *pl = next_tok(&p);
            if (!fr || !pl) { snprintf(err, errCap, "linia %d: mesh: brak ramki/umieszczenia", lineNo); fclose(f); return 0; }
            m->frame = atoi(fr);
            m->placementZero = !strcmp(pl, "zero");
            double mv[7];
            int n = read_nums(p, mv, 7, &rest);
            if (n < 7) { snprintf(err, errCap, "linia %d: mesh: oczekiwano x y z r p y skala", lineNo); fclose(f); return 0; }
            m->xyz = v3(mv[0], mv[1], mv[2]);
            m->rpy = v3(mv[3], mv[4], mv[5]);
            m->scale = mv[6];
            m->color = 0xc8c8c8;
            p = rest;
            char *tk;
            while ((tk = next_tok(&p))) {
                if (tk[0] == '#') m->color = parse_color(tk);
                else if (!strcmp(tk, "move")) {
                    double g[3];
                    if (read_nums(p, g, 3, &rest) == 3) { m->hasGripperMove = 1; m->gripperMove = v3(g[0], g[1], g[2]); p = rest; }
                } else if (!strcmp(tk, "fourbar")) {
                    char *id = next_tok(&p), *pt = next_tok(&p);
                    m->bar = id ? atoi(id) : 0;
                    m->barPart = !pt ? -1 : !strcmp(pt, "crank") ? BAR_CRANK : !strcmp(pt, "rocker") ? BAR_ROCKER : !strcmp(pt, "coupler") ? BAR_COUPLER : -1;
                    if (m->bar < 1 || m->bar > MAX_BAR || m->barPart < 0) { snprintf(err, errCap, "linia %d: mesh: oczekiwano fourbar nr crank|rocker|coupler", lineNo); fclose(f); return 0; }
                } else snprintf(m->name, sizeof m->name, "%s", tk);
            }
            r->nMesh++;
        } else {
            /* nieznane klucze są ignorowane (zgodność w przód) */
        }
    }
    fclose(f);
    if (r->n == 0) { snprintf(err, errCap, "model nie ma przegubów"); return 0; }
    for (int i = 0; i < r->n; i++) {
        double qu = (r->kind == KIND_DH ? r->dh[i].type : r->uj[i].type) == JR ? Au : Lu;
        double lo = r->kind == KIND_DH ? r->dh[i].qlim[0] : r->uj[i].qlim[0];
        double hi = r->kind == KIND_DH ? r->dh[i].qlim[1] : r->uj[i].qlim[1];
        r->qHome[i] = i < nHome ? home[i] * qu : clampd(0, lo, hi);
    }
    if (!r->name[0]) snprintf(r->name, sizeof r->name, "robot");
    if (!r->group[0]) snprintf(r->group, sizeof r->group, "Inne");
    robot_build(r);
    return 1;
}

static void fmt_pose(FILE *f, const char *key, M4 m, int mm) {
    V3 p = m4_pos(m), e = r_to_rpy(m4_rot(m));
    double L = mm ? 1000 : 1, A = mm ? 1 / DEG : 1;
    fprintf(f, "%s: %.10g %.10g %.10g %.10g %.10g %.10g\n", key, p.x * L, p.y * L, p.z * L, e.x * A, e.y * A, e.z * A);
}

static int is_identity(M4 m) { return m4_maxdiff(m, m4_identity()) < 1e-12; }

int robot_save(const char *path, const Robot *r) {
    FILE *f = plat_fopen(path, "wb");
    if (!f) return 0;
    char dir[260];
    dir_of(path, dir, sizeof dir);
    size_t dl = strlen(dir);
    fprintf(f, "# Model robota – symulator kinematyki ramienia\n");
    fprintf(f, "name: %s\n", r->name);
    if (r->manufacturer[0]) fprintf(f, "manufacturer: %s\n", r->manufacturer);
    fprintf(f, "group: %s\norder: %d\n", r->group[0] ? r->group : "Własne", r->order);
    if (r->description[0]) fprintf(f, "description: %s\n", r->description);
    if (r->approximate) fprintf(f, "approximate: 1\n");
    fprintf(f, "convention: %s\nunits: mm deg\n", r->modified ? "modified" : "standard");
    for (int i = 0; i < r->n; i++) {
        double vm = r->vmax[i];
        if (r->kind == KIND_DH) {
            const DHRow *d = &r->dh[i];
            double qu = d->type == JR ? 1 / DEG : 1000;
            fprintf(f, "joint: %c %.10g %.10g %.10g %.10g %.10g %.10g %.10g %s\n", d->type == JR ? 'R' : 'P',
                    d->theta / DEG, d->d * 1000, d->a * 1000, d->alpha / DEG, d->qlim[0] * qu, d->qlim[1] * qu,
                    (vm > 0 ? vm : r->L[i].vmax) * qu, d->name);
        } else {
            const UrdfJoint *u = &r->uj[i];
            double qu = u->type == JR ? 1 / DEG : 1000;
            V3 p = m4_pos(u->origin), e = r_to_rpy(m4_rot(u->origin));
            fprintf(f, "urdfjoint: %c %.10g %.10g %.10g %.10g %.10g %.10g %.10g %.10g %.10g %.10g %.10g %.10g %s\n",
                    u->type == JR ? 'R' : 'P', p.x * 1000, p.y * 1000, p.z * 1000, e.x / DEG, e.y / DEG, e.z / DEG,
                    u->axis.x, u->axis.y, u->axis.z, u->qlim[0] * qu, u->qlim[1] * qu,
                    (vm > 0 ? vm : r->L[i].vmax) * qu, u->name);
        }
    }
    if (!is_identity(r->base)) fmt_pose(f, "base", r->base, 1);
    if (!is_identity(r->flange)) fmt_pose(f, "flange", r->flange, 1);
    if (!is_identity(r->tool)) fmt_pose(f, "tool", r->tool, 1);
    fprintf(f, "home:");
    for (int i = 0; i < r->n; i++) fprintf(f, " %.10g", r->qHome[i] * (r->L[i].type == JR ? 1 / DEG : 1000));
    fprintf(f, "\n");
    if (r->hasTaskMask) {
        fprintf(f, "mask:");
        for (int i = 0; i < 6; i++) fprintf(f, " %d", r->taskMask[i]);
        fprintf(f, "\n");
    }
    fprintf(f, "colors: #%06x #%06x #%06x\n", r->colLink, r->colJoint, r->colAccent);
    if (r->hasGripper) fprintf(f, "gripper: %.10g %.10g\n", r->gripStroke * 1000, r->gripLength * 1000);
    for (int k = 0; k < r->nBar; k++) {
        const FourBar *b = &r->bar[k];
        const V3 *pt[4] = {&b->A, &b->B, &b->C, &b->D};
        fprintf(f, "fourbar: %d", k + 1);
        for (int i = 0; i < 4; i++) fprintf(f, "  %.10g %.10g %.10g", pt[i]->x * 1000, pt[i]->y * 1000, pt[i]->z * 1000);
        fprintf(f, "  %.10g\n", b->open / DEG);
    }
    if (r->linkRadius > 0) fprintf(f, "linkradius: %.10g\n", r->linkRadius * 1000);
    fprintf(f, "skeleton: %d\n", r->drawSkeleton);
    for (int k = 0; k < r->nMesh; k++) {
        const MeshDef *m = &r->mesh[k];
        const char *file = m->file;
        if (!strncmp(file, dir, dl) && (file[dl] == '\\' || file[dl] == '/')) file += dl + 1;
        fprintf(f, "mesh: \"%s\" %d %s %.6g %.6g %.6g %.6g %.6g %.6g %.6g #%06x", file, m->frame,
                m->placementZero ? "zero" : "link", m->xyz.x, m->xyz.y, m->xyz.z, m->rpy.x, m->rpy.y, m->rpy.z,
                m->scale, m->color);
        if (m->hasGripperMove) fprintf(f, " move %g %g %g", m->gripperMove.x, m->gripperMove.y, m->gripperMove.z);
        static const char *const BP[] = {"crank", "rocker", "coupler"};
        if (m->bar) fprintf(f, " fourbar %d %s", m->bar, BP[m->barPart]);
        if (m->name[0]) fprintf(f, " \"%s\"", m->name);
        fprintf(f, "\n");
    }
    fclose(f);
    return 1;
}

/* ====================================================================== XML (minimalny parser) */
typedef struct XNode {
    char tag[48];
    char *an[24], *av[24];
    int na;
    struct XNode **ch;
    int nch, cap;
} XNode;

static XNode *xnew(const char *tag, size_t len) {
    XNode *n = (XNode *)calloc(1, sizeof(XNode));
    if (len >= sizeof n->tag) len = sizeof n->tag - 1;
    memcpy(n->tag, tag, len);
    return n;
}
static void xadd(XNode *p, XNode *c) {
    if (p->nch == p->cap) { p->cap = p->cap ? p->cap * 2 : 8; p->ch = (XNode **)realloc(p->ch, sizeof(XNode *) * p->cap); }
    p->ch[p->nch++] = c;
}
static void xfree(XNode *n) {
    if (!n) return;
    for (int i = 0; i < n->nch; i++) xfree(n->ch[i]);
    for (int i = 0; i < n->na; i++) { free(n->an[i]); free(n->av[i]); }
    free(n->ch);
    free(n);
}
static const char *xattr(const XNode *n, const char *name) {
    if (!n) return NULL;
    for (int i = 0; i < n->na; i++) if (!strcmp(n->an[i], name)) return n->av[i];
    return NULL;
}
static XNode *xchild(const XNode *n, const char *tag) {
    if (!n) return NULL;
    for (int i = 0; i < n->nch; i++) if (!strcmp(n->ch[i]->tag, tag)) return n->ch[i];
    return NULL;
}
static char *xstrndup(const char *s, size_t n) {
    char *r = (char *)malloc(n + 1);
    memcpy(r, s, n); r[n] = 0;
    return r;
}

static XNode *xml_parse(const char *s) {
    XNode *root = xnew("#root", 5);
    XNode *stack[256];
    int sp = 0;
    stack[sp++] = root;
    const char *p = s;
    while ((p = strchr(p, '<'))) {
        if (!strncmp(p, "<!--", 4)) { const char *e = strstr(p, "-->"); if (!e) break; p = e + 3; continue; }
        if (p[1] == '?' || p[1] == '!') { const char *e = strchr(p, '>'); if (!e) break; p = e + 1; continue; }
        p++;
        int closing = 0;
        while (isspace((unsigned char)*p)) p++;
        if (*p == '/') { closing = 1; p++; }
        const char *t0 = p;
        while (*p && !isspace((unsigned char)*p) && *p != '>' && *p != '/') p++;
        size_t tl = (size_t)(p - t0);
        if (closing) {
            while (sp > 1) {
                XNode *top = stack[--sp];
                if (strlen(top->tag) == tl && !strncmp(top->tag, t0, tl)) break;
            }
            const char *e = strchr(p, '>');
            if (!e) break;
            p = e + 1;
            continue;
        }
        XNode *n = xnew(t0, tl);
        int selfClose = 0;
        for (;;) {
            while (isspace((unsigned char)*p)) p++;
            if (!*p) break;
            if (*p == '>') { p++; break; }
            if (*p == '/') { selfClose = 1; p++; continue; }
            const char *a0 = p;
            while (*p && *p != '=' && !isspace((unsigned char)*p) && *p != '>') p++;
            size_t al = (size_t)(p - a0);
            while (isspace((unsigned char)*p)) p++;
            if (*p != '=') continue;
            p++;
            while (isspace((unsigned char)*p)) p++;
            char q = *p;
            if (q != '"' && q != '\'') continue;
            const char *v0 = ++p;
            while (*p && *p != q) p++;
            if (n->na < 24) { n->an[n->na] = xstrndup(a0, al); n->av[n->na] = xstrndup(v0, (size_t)(p - v0)); n->na++; }
            if (*p) p++;
        }
        xadd(stack[sp - 1], n);
        if (!selfClose && sp < 256) stack[sp++] = n;
    }
    return root;
}

static V3 xvec(const char *s, V3 def) {
    if (!s) return def;
    double v[3] = {0, 0, 0};
    char buf[128];
    snprintf(buf, sizeof buf, "%s", s);
    read_nums(buf, v, 3, NULL);
    return v3(v[0], v[1], v[2]);
}

static M4 xorigin(const XNode *n) {
    XNode *o = xchild(n, "origin");
    if (!o) return m4_identity();
    return m4_xyz_rpy(xvec(xattr(o, "xyz"), v3(0, 0, 0)), xvec(xattr(o, "rpy"), v3(0, 0, 0)));
}

typedef struct {
    const char *name, *type, *parent, *child;
    M4 origin;
    V3 axis;
    double lo, hi, vel;
    int movable;
} UJ;

typedef struct {
    XNode *robot;
    UJ *j; int nj;
    Robot *r;
    char dir[260];
    /* ramki członów */
    const char *lname[512]; int lframe[512]; M4 lT[512]; int nl;
} UCtx;

static void set_link_frame(UCtx *c, const char *name, int frame, M4 T) {
    for (int i = 0; i < c->nl; i++) if (!strcmp(c->lname[i], name)) { c->lframe[i] = frame; c->lT[i] = T; return; }
    if (c->nl < 512) { c->lname[c->nl] = name; c->lframe[c->nl] = frame; c->lT[c->nl] = T; c->nl++; }
}
static int get_link_frame(UCtx *c, const char *name, int *frame, M4 *T) {
    for (int i = 0; i < c->nl; i++) if (!strcmp(c->lname[i], name)) { *frame = c->lframe[i]; *T = c->lT[i]; return 1; }
    return 0;
}

static const char *base_name(const char *f) {
    const char *a = strrchr(f, '/'), *b = strrchr(f, '\\');
    const char *s = a > b ? a : b;
    return s ? s + 1 : f;
}

static void add_visuals(UCtx *c, const char *linkName, int frame, M4 T) {
    XNode *L = NULL;
    for (int i = 0; i < c->robot->nch; i++)
        if (!strcmp(c->robot->ch[i]->tag, "link") && xattr(c->robot->ch[i], "name") && !strcmp(xattr(c->robot->ch[i], "name"), linkName))
            L = c->robot->ch[i];
    if (!L) return;
    int k = 0;
    for (int i = 0; i < L->nch; i++) {
        XNode *v = L->ch[i];
        if (strcmp(v->tag, "visual")) continue;
        if (c->r->nMesh >= MAX_MESH) return;
        M4 M = m4_mul(T, xorigin(v));
        XNode *g = xchild(v, "geometry");
        MeshDef *m = &c->r->mesh[c->r->nMesh];
        memset(m, 0, sizeof *m);
        m->frame = frame;
        m->placementZero = 0;
        m->xyz = v3_scale(m4_pos(M), 1000);
        m->rpy = v3_scale(r_to_rpy(m4_rot(M)), 1 / DEG);
        m->scale = 1;
        m->color = c->r->colLink;
        XNode *col = xchild(xchild(v, "material"), "color");
        if (col && xattr(col, "rgba")) {
            V3 rgb = xvec(xattr(col, "rgba"), v3(0.8, 0.8, 0.8));
            m->color = ((unsigned)(clampd(rgb.x, 0, 1) * 255) << 16) | ((unsigned)(clampd(rgb.y, 0, 1) * 255) << 8) |
                       (unsigned)(clampd(rgb.z, 0, 1) * 255);
        }
        snprintf(m->name, sizeof m->name, k ? "%s #%d" : "%s", linkName, k + 1);
        k++;
        XNode *mesh = xchild(g, "mesh"), *box = xchild(g, "box"), *cyl = xchild(g, "cylinder"), *sph = xchild(g, "sphere");
        if (mesh) {
            const char *fn = xattr(mesh, "filename");
            if (!fn) continue;
            V3 sc = xvec(xattr(mesh, "scale"), v3(1, 1, 1));
            m->scale = sc.x;
            /* package://pakiet/meshes/x.stl → szukamy pliku obok URDF (także w podkatalogach meshes/) */
            const char *bn = base_name(fn);
            char cand[4][300];
            snprintf(cand[0], 300, "%s\\%s", c->dir, bn);
            snprintf(cand[1], 300, "%s\\meshes\\%s", c->dir, bn);
            snprintf(cand[2], 300, "%s\\meshes\\visual\\%s", c->dir, bn);
            snprintf(cand[3], 300, "%s\\..\\meshes\\%s", c->dir, bn);
            snprintf(m->file, sizeof m->file, "%s", cand[0]);
            for (int q = 0; q < 4; q++) if (plat_file_exists(cand[q])) { snprintf(m->file, sizeof m->file, "%s", cand[q]); break; }
        } else if (box) {
            V3 s = xvec(xattr(box, "size"), v3(0.1, 0.1, 0.1));
            snprintf(m->file, sizeof m->file, "prim:box:%g,%g,%g", s.x, s.y, s.z);
        } else if (cyl) {
            snprintf(m->file, sizeof m->file, "prim:cylinder:%s,%s", xattr(cyl, "radius") ? xattr(cyl, "radius") : "0.05",
                     xattr(cyl, "length") ? xattr(cyl, "length") : "0.1");
        } else if (sph) {
            snprintf(m->file, sizeof m->file, "prim:sphere:%s", xattr(sph, "radius") ? xattr(sph, "radius") : "0.05");
        } else continue;
        c->r->nMesh++;
    }
}

static int on_path(const char *link, const UJ **path, int np, const char *root) {
    if (!strcmp(link, root)) return 1;
    for (int i = 0; i < np; i++) if (!strcmp(path[i]->child, link)) return 1;
    return 0;
}

static void attach_branch(UCtx *c, const char *link, const UJ **path, int np, const char *root, int depth) {
    if (depth > 64) return;
    for (int i = 0; i < c->nj; i++) {
        UJ *j = &c->j[i];
        if (strcmp(j->parent, link) || on_path(j->child, path, np, root)) continue;
        int fr; M4 T;
        if (!get_link_frame(c, j->parent, &fr, &T)) continue;
        T = m4_mul(T, j->origin);
        set_link_frame(c, j->child, fr, T);
        add_visuals(c, j->child, fr, T);
        attach_branch(c, j->child, path, np, root, depth + 1);
    }
}

/* najdłuższa (najwięcej ruchomych przegubów) ścieżka od korzenia do liścia */
static int best_path(UCtx *c, const char *link, const UJ **cur, int nc, const UJ **best, int *nb, int *bestMov, int depth) {
    int leaf = 1;
    if (depth < 64)
        for (int i = 0; i < c->nj; i++) {
            if (strcmp(c->j[i].parent, link)) continue;
            leaf = 0;
            cur[nc] = &c->j[i];
            best_path(c, c->j[i].child, cur, nc + 1, best, nb, bestMov, depth + 1);
        }
    if (leaf) {
        int mov = 0;
        for (int i = 0; i < nc; i++) mov += cur[i]->movable;
        if (mov > *bestMov || (mov == *bestMov && nc > *nb)) {
            *bestMov = mov; *nb = nc;
            for (int i = 0; i < nc; i++) best[i] = cur[i];
        }
    }
    return 0;
}

int urdf_import(const char *path, Robot *r, char *err, int errCap) {
    FILE *f = plat_fopen(path, "rb");
    if (!f) { snprintf(err, errCap, "nie można otworzyć %s", path); return 0; }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *src = (char *)malloc((size_t)sz + 1);
    size_t rd = fread(src, 1, (size_t)sz, f);
    src[rd] = 0;
    fclose(f);
    XNode *doc = xml_parse(src);
    XNode *robot = xchild(doc, "robot");
    if (!robot) { snprintf(err, errCap, "brak elementu <robot>"); xfree(doc); free(src); return 0; }
    UCtx c;
    memset(&c, 0, sizeof c);
    c.robot = robot;
    c.r = r;
    dir_of(path, c.dir, sizeof c.dir);
    robot_defaults(r);
    r->kind = KIND_URDF;
    snprintf(r->path, sizeof r->path, "%s", path);
    c.j = (UJ *)calloc((size_t)robot->nch + 1, sizeof(UJ));
    for (int i = 0; i < robot->nch; i++) {
        XNode *jn = robot->ch[i];
        if (strcmp(jn->tag, "joint")) continue;
        UJ *j = &c.j[c.nj++];
        j->name = xattr(jn, "name") ? xattr(jn, "name") : "joint";
        j->type = xattr(jn, "type") ? xattr(jn, "type") : "fixed";
        j->parent = xattr(xchild(jn, "parent"), "link") ? xattr(xchild(jn, "parent"), "link") : "";
        j->child = xattr(xchild(jn, "child"), "link") ? xattr(xchild(jn, "child"), "link") : "";
        j->origin = xorigin(jn);
        j->axis = xvec(xattr(xchild(jn, "axis"), "xyz"), v3(1, 0, 0));
        int pris = !strcmp(j->type, "prismatic");
        XNode *lim = xchild(jn, "limit");
        j->lo = xattr(lim, "lower") ? atof(xattr(lim, "lower")) : pris ? 0 : -PI_D;
        j->hi = xattr(lim, "upper") ? atof(xattr(lim, "upper")) : pris ? 0.5 : PI_D;
        j->vel = xattr(lim, "velocity") ? atof(xattr(lim, "velocity")) : pris ? 0.5 : 2;
        j->movable = pris || !strcmp(j->type, "revolute") || !strcmp(j->type, "continuous");
    }
    /* korzeń: człon, który nie jest dzieckiem żadnego przegubu */
    const char *root = NULL;
    for (int i = 0; i < robot->nch && !root; i++) {
        if (strcmp(robot->ch[i]->tag, "link") || !xattr(robot->ch[i], "name")) continue;
        const char *nm = xattr(robot->ch[i], "name");
        int isChild = 0;
        for (int k = 0; k < c.nj; k++) if (!strcmp(c.j[k].child, nm)) isChild = 1;
        if (!isChild) root = nm;
    }
    if (!root) { snprintf(err, errCap, "nie znaleziono członu bazowego"); free(c.j); xfree(doc); free(src); return 0; }
    const UJ *cur[64], *chain[64];
    int np = 0, bestMov = -1;
    best_path(&c, root, cur, 0, chain, &np, &bestMov, 0);
    if (bestMov > MAXJ) { snprintf(err, errCap, "łańcuch ma %d przegubów ruchomych (maks. %d)", bestMov, MAXJ); free(c.j); xfree(doc); free(src); return 0; }
    if (bestMov <= 0) { snprintf(err, errCap, "brak przegubów ruchomych"); free(c.j); xfree(doc); free(src); return 0; }
    M4 acc = m4_identity();
    int frame = 0;
    set_link_frame(&c, root, 0, m4_identity());
    add_visuals(&c, root, 0, m4_identity());
    for (int i = 0; i < np; i++) {
        const UJ *j = chain[i];
        if (j->movable) {
            UrdfJoint *u = &r->uj[r->n];
            snprintf(u->name, sizeof u->name, "%s", j->name);
            u->type = !strcmp(j->type, "prismatic") ? JP : JR;
            u->origin = m4_mul(acc, j->origin);
            u->axis = v3_normalize(j->axis);
            if (!strcmp(j->type, "continuous")) { u->qlim[0] = -2 * PI_D; u->qlim[1] = 2 * PI_D; }
            else { u->qlim[0] = j->lo; u->qlim[1] = j->hi; }
            r->vmax[r->n] = j->vel;
            r->qHome[r->n] = clampd(0, u->qlim[0], u->qlim[1]);
            r->n++;
            frame++;
            acc = m4_identity();
            set_link_frame(&c, j->child, frame, m4_identity());
            add_visuals(&c, j->child, frame, m4_identity());
        } else {
            acc = m4_mul(acc, j->origin);
            set_link_frame(&c, j->child, frame, acc);
            add_visuals(&c, j->child, frame, acc);
        }
    }
    attach_branch(&c, root, chain, np, root, 0);
    for (int i = 0; i < np; i++) attach_branch(&c, chain[i]->child, chain, np, root, 0);
    r->flange = acc;
    const char *nm = xattr(robot, "name") ? xattr(robot, "name") : "robot_urdf";
    snprintf(r->name, sizeof r->name, "%s (URDF)", nm);
    snprintf(r->id, sizeof r->id, "urdf-%.26s", nm);
    snprintf(r->manufacturer, sizeof r->manufacturer, "import URDF");
    snprintf(r->group, sizeof r->group, "Zaimportowane");
    snprintf(r->description, sizeof r->description, "Zaimportowano z URDF: %d przegubów ruchomych, %d elementów wizualnych.",
             r->n, r->nMesh);
    r->drawSkeleton = r->nMesh == 0;
    robot_build(r);
    free(c.j);
    xfree(doc);
    free(src);
    return 1;
}

int urdf_export(const char *path, const Robot *r) {
    FILE *f = plat_fopen(path, "wb");
    if (!f) return 0;
    char nm[96];
    snprintf(nm, sizeof nm, "%s", r->name);
    for (char *p = nm; *p; p++) if (!isalnum((unsigned char)*p) && *p != '-') *p = '_';
    fprintf(f, "<?xml version=\"1.0\"?>\n<robot name=\"%s\">\n  <link name=\"base_link\"/>\n", nm);
    char prev[32] = "base_link";
    M4 post = r->base;
    for (int i = 0; i < r->n; i++) {
        const Link *L = &r->L[i];
        M4 pre = m4_identity(), pst = m4_identity();
        for (int k = 0; k < L->npre; k++) {
            ET e = L->pre[k];
            M4 m = e.k == ET_MAT ? e.m : e.k == ET_TX ? m4_trans(e.v, 0, 0) : e.k == ET_TY ? m4_trans(0, e.v, 0)
                 : e.k == ET_TZ ? m4_trans(0, 0, e.v) : e.k == ET_RX ? m4_rotx(e.v) : e.k == ET_RY ? m4_roty(e.v) : m4_rotz(e.v);
            pre = m4_mul(pre, m);
        }
        for (int k = 0; k < L->npost; k++) {
            ET e = L->post[k];
            M4 m = e.k == ET_TX ? m4_trans(e.v, 0, 0) : e.k == ET_TY ? m4_trans(0, e.v, 0) : e.k == ET_TZ ? m4_trans(0, 0, e.v)
                 : e.k == ET_RX ? m4_rotx(e.v) : e.k == ET_RY ? m4_roty(e.v) : e.k == ET_RZ ? m4_rotz(e.v) : e.m;
            pst = m4_mul(pst, m);
        }
        /* przesunięcie offsetu: ruch przegubu z offsetem → stały obrót/przesunięcie wliczony w origin */
        M4 off = L->type == JR ? m4_from_rp(m3_rotaxis(L->axis, L->offset), v3(0, 0, 0))
                               : m4_trans(L->axis.x * L->offset, L->axis.y * L->offset, L->axis.z * L->offset);
        M4 org = m4_mul(m4_mul(post, pre), m4_identity());
        V3 p = m4_pos(org), e = r_to_rpy(m4_rot(org));
        fprintf(f, "  <joint name=\"joint_%d\" type=\"%s\">\n    <parent link=\"%s\"/>\n    <child link=\"link_%d\"/>\n", i + 1,
                L->type == JP ? "prismatic" : "revolute", prev, i + 1);
        fprintf(f, "    <origin xyz=\"%.15g %.15g %.15g\" rpy=\"%.15g %.15g %.15g\"/>\n", p.x, p.y, p.z, e.x, e.y, e.z);
        fprintf(f, "    <axis xyz=\"%g %g %g\"/>\n", L->axis.x, L->axis.y, L->axis.z);
        fprintf(f, "    <limit lower=\"%.15g\" upper=\"%.15g\" effort=\"10\" velocity=\"%.6g\"/>\n  </joint>\n", L->qlim[0], L->qlim[1], L->vmax);
        fprintf(f, "  <link name=\"link_%d\"/>\n", i + 1);
        snprintf(prev, sizeof prev, "link_%d", i + 1);
        post = m4_mul(off, pst);
    }
    M4 fl = m4_mul(m4_mul(post, r->flange), r->tool);
    V3 p = m4_pos(fl), e = r_to_rpy(m4_rot(fl));
    fprintf(f, "  <joint name=\"flange\" type=\"fixed\">\n    <parent link=\"%s\"/>\n    <child link=\"tool0\"/>\n", prev);
    fprintf(f, "    <origin xyz=\"%.15g %.15g %.15g\" rpy=\"%.15g %.15g %.15g\"/>\n  </joint>\n  <link name=\"tool0\"/>\n</robot>\n",
            p.x, p.y, p.z, e.x, e.y, e.z);
    fclose(f);
    return 1;
}

/* ------------------------------------------------------------------ STL (binarny i ASCII) */
float *stl_read(const char *path, int *nt, char *err, int cap) {
    *nt = 0;
    FILE *f = plat_fopen(path, "rb");
    if (!f) { snprintf(err, cap, "brak pliku %s", path); return NULL; }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    unsigned char *buf = (unsigned char *)malloc((size_t)sz + 1);
    size_t rd = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    buf[rd] = 0;
    float *tri = NULL;
    int ntri = 0;
    unsigned int nb = 0;
    if (rd >= 84) memcpy(&nb, buf + 80, 4);
    if (rd >= 84 && (size_t)84 + (size_t)nb * 50 == rd) {
        ntri = (int)nb;
        tri = (float *)malloc(sizeof(float) * 9 * (size_t)(ntri ? ntri : 1));
        for (int i = 0; i < ntri; i++) memcpy(tri + 9 * i, buf + 84 + 50 * (size_t)i + 12, 36);
    } else {
        /* ASCII: zbieramy wszystkie "vertex x y z" */
        int vcap = 1024, nv = 0;
        tri = (float *)malloc(sizeof(float) * 3 * vcap);
        char *p = (char *)buf;
        while ((p = strstr(p, "vertex"))) {
            p += 6;
            char *e;
            float v[3];
            int ok = 1;
            for (int k = 0; k < 3; k++) {
                v[k] = strtof(p, &e);
                if (e == p) ok = 0;
                p = e;
            }
            if (!ok) continue;
            if (nv == vcap) { vcap *= 2; tri = (float *)realloc(tri, sizeof(float) * 3 * vcap); }
            memcpy(tri + 3 * nv++, v, sizeof v);
        }
        ntri = nv / 3;
    }
    free(buf);
    if (ntri <= 0) { free(tri); snprintf(err, cap, "pusty lub uszkodzony STL: %s", path); return NULL; }
    *nt = ntri;
    return tri;
}
