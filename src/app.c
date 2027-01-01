/*
 * Symulator kinematyki ramienia robota – aplikacja okienkowa (raylib + raygui).
 * Zakładki: Robot (DH/siatki), Sterowanie (JOG), IK, Analiza, Trajektoria, Program, Stanowisko, Połączenie.
 * Fragmenty: app_cell.inc (stanowisko i kolizje), app_pendant.inc (teach pendant).
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"
#define RAYGUI_IMPLEMENTATION
#include "raygui.h"

#include "cell.h"
#include "modelio.h"
#include "platform.h"
#include "prog.h"
#include "render.h"
#include "ui.h"

#define TOP_H 44
#define STATUS_H 28
#define PANEL_W 560
#define MAX_LIB 512
#define CLOUD_MAX 12000
#define MAX_SCAN 1600

enum { TAB_ROBOT, TAB_JOG, TAB_IK, TAB_ANALYSIS, TAB_TRAJ, TAB_PROG, TAB_CELL, TAB_SERIAL, TAB_COUNT };
static const char *TAB_NAMES[TAB_COUNT] = {"Robot", "Sterowanie", "IK", "Analiza", "Trajektoria", "Program", "Stanowisko", "Połączenie"};

typedef struct {
    /* biblioteka i bieżący robot */
    Robot lib[MAX_LIB];
    int nlib, libSel;
    Robot rob;
    RobotMeshes rm;
    double q[MAXJ];
    float grip;
    double wRef;
    /* kamera */
    float yaw, pitch, dist;
    Vector3 target;
    Camera3D cam;
    Rectangle view;
    /* widok */
    bool showMeshes, showSkel, showFrames, showAxes, showCloud, showEllipsoid, showPath, showGizmo, showGhost;
    int tab;
    float panelScroll[TAB_COUNT];
    float panelContentH;
    /* model popup */
    int libOpen;
    float libScroll;
    int libReveal;                          /* po otwarciu listy pokaż bieżący model */
    unsigned char libTop[MAX_LIB], libSub[MAX_LIB]; /* rozwinięte grupy, indeks = pierwszy model grupy */
    char libFilter[48];
    /* edycja siatek */
    int meshSel;
    /* IK */
    double ikT[6]; /* x y z [mm], R P Y [deg] */
    int ikMethod;
    IKSol sols[8];
    int nsols, solSel;
    char ikMsg[200];
    double numSols[16][MAXJ];
    int nNum;
    /* gizmo */
    int gizHover, gizDrag, gizObj;
    V3 gizStartPos, gizAxis;
    double gizT0;
    M4 gizStartT;
    double gizQ0[MAXJ];
    int gizFail;
    /* jog */
    int jogFrame, jogStep;
    /* analiza */
    int matSel;
    int cloudN;
    V3 *cloudP;
    float *cloudW;
    int ncloud;
    float cloudWmax;
    /* trajektoria */
    Traj traj;
    MotionLimits lim;
    int playing, loop;
    double playT;
    float playSpeed;
    int trajFromProgram, scrub, execLine;
    char trajMsg[220];
    /* program */
    TextEd ed;
    ProgResult *pres;
    TeachPoint pts[MAX_POINTS];
    int npts, ptSel;
    char ptName[32];
    char progPath[260];
    unsigned progHash;
    int in[64];          /* wejścia symulowane */
    /* odtwarzanie krokowe */
    int stepping, playDir;
    double stepStop;
    /* stanowisko i kolizje */
    Cell cell;
    StlMesh objMesh[MAX_OBJ];
    CellSim sim;
    ColRobot cr;
    int crVer, objSel, demoReq;
    float gripPrev;
    bool colOn, colStop;
    ColOpts copt;
    ColHit hits[MAX_HITS];
    int nhit;
    unsigned hitMask;
    unsigned long long colHash;
    int scanK, nscan;
    float scanT[MAX_SCAN];
    char scanText[200];
    /* pendant */
    bool pendOpen;
    int pendDrag, pendHeld, pendMode, pendCoord, pendSpeed, pendJogging;
    Vector2 pendPos;
    char pendAlarm[80];
    double jogV[MAXJ];
    int estop, servo;
    double holdQ[MAXJ];
    float holdGrip;
    /* port szeregowy */
    char ports[32][32];
    int nports, portSel, baudSel, fmtSel;
    bool live, invert[MAXJ];
    float rateHz;
    double lastSend;
    char lastFrame[256];
    char rxLog[4096];
    char rxLine[256];
    int rxLen;
    /* status */
    char status[256];
    double statusT;
    int statusKind;
} App;

static App A;

static void status(int kind, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(A.status, sizeof A.status, fmt, ap);
    va_end(ap);
    A.statusT = GetTime();
    A.statusKind = kind;
}

static int is_rev(int i) { return A.rob.L[i].type == JR; }
static double to_disp(int i, double v) { return is_rev(i) ? v / DEG : v * 1000; }
static double from_disp(int i, double v) { return is_rev(i) ? v * DEG : v / 1000; }
static const char *unit_of(int i) { return is_rev(i) ? "°" : "mm"; }

/* ------------------------------------------------------------------ model */
static void compute_wref(void) {
    double w[400];
    unsigned seed = 4242;
    for (int k = 0; k < 400; k++) {
        double q[MAXJ];
        robot_random_q(&A.rob, q, &seed);
        w[k] = robot_manip(&A.rob, q);
    }
    for (int i = 0; i < 400; i++)
        for (int j = i + 1; j < 400; j++)
            if (w[j] < w[i]) { double t = w[i]; w[i] = w[j]; w[j] = t; }
    A.wRef = w[360] > 1e-12 ? w[360] : 1;
}

static void default_points(void) {
    static const double dq[3][MAXJ] = {{25, 15, -15, 10, 20, 15, 10}, {-30, 20, -25, -10, 15, -20, -10}, {5, -10, 10, 20, -15, 30, 5}};
    A.npts = 3;
    for (int k = 0; k < 3; k++) {
        snprintf(A.pts[k].name, sizeof A.pts[k].name, "p%d", k + 1);
        for (int i = 0; i < A.rob.n; i++) {
            double d = is_rev(i) ? dq[k][i] * DEG : dq[k][i] * 0.001;
            A.pts[k].q[i] = clampd(A.rob.qHome[i] + d, A.rob.L[i].qlim[0], A.rob.L[i].qlim[1]);
        }
    }
}

/* Odległość i cel kamery dobrane tak, żeby cały robot w bieżącej pozie mieścił się w widoku. */
static void fit_dist(void) {
    enum { PER_MESH = 300, MAXP = MAX_MESH * PER_MESH + 2 * MAXJ + 4 };
    static Vector3 P[MAXP];
    int n = 0;
    FK f;
    robot_fk(&A.rob, A.q, &f, 0);
    for (int i = 0; i <= A.rob.n; i++) P[n++] = vrl(m4_pos(f.T[i]));
    P[n++] = vrl(m4_pos(f.tcp));
    for (int i = 0; i < A.rob.nMesh; i++) {
        const Mesh *m = &A.rm.m[i].mesh;
        if (!A.rm.m[i].ok || !m->vertices || m->vertexCount < 1) continue;
        int fr = A.rob.mesh[i].frame < 0 ? 0 : A.rob.mesh[i].frame > A.rob.n ? A.rob.n : A.rob.mesh[i].frame;
        Matrix T = MatrixMultiply(A.rm.local[i], to_rl(f.T[fr]));
        int step = m->vertexCount / PER_MESH + 1;
        for (int k = 0; k < m->vertexCount; k += step)
            P[n++] = Vector3Transform((Vector3){m->vertices[3 * k], m->vertices[3 * k + 1], m->vertices[3 * k + 2]}, T);
    }
    Vector3 lo = P[0], hi = P[0];
    for (int k = 1; k < n; k++) { lo = Vector3Min(lo, P[k]); hi = Vector3Max(hi, P[k]); }
    A.target = Vector3Scale(Vector3Add(lo, hi), 0.5f);
    float vw = (float)(GetScreenWidth() - PANEL_W), vh = (float)(GetScreenHeight() - TOP_H - STATUS_H);
    float tv = tanf(20 * DEG2RAD), th = tv * vw / fmaxf(vh, 1);
    Vector3 back = {cosf(A.pitch) * cosf(A.yaw), cosf(A.pitch) * sinf(A.yaw), sinf(A.pitch)};
    Vector3 right = {-sinf(A.yaw), cosf(A.yaw), 0}, up = Vector3CrossProduct(back, right);
    float d = 0;
    for (int k = 0; k < n; k++) {
        Vector3 v = Vector3Subtract(P[k], A.target);
        float side = fmaxf(fabsf(Vector3DotProduct(v, right)) / th, fabsf(Vector3DotProduct(v, up)) / tv);
        d = fmaxf(d, Vector3DotProduct(v, back) + side * 1.3f); /* 30% zapasu wokół robota */
    }
    A.dist = fmaxf(d, (float)A.rob.reach * 1.5f);
}

static void fit_view(void) {
    /* widok z przodu z boku względem kierunku, w którym sięga robot (Kawasaki: +Y, MELFA: +X) */
    V3 b = m4_pos(A.rob.base), t = m4_pos(robot_fk_tcp(&A.rob, A.q));
    double dx = t.x - b.x, dy = t.y - b.y;
    A.yaw = (hypot(dx, dy) > 0.1 * A.rob.reach ? (float)atan2(dy, dx) : 0) - 0.9f;
    A.pitch = 0.42f;
    fit_dist();
}

static void ik_target_from_current(void) {
    M4 T = robot_fk_tcp(&A.rob, A.q);
    V3 p = m4_pos(T), e = r_to_rpy(m4_rot(T));
    A.ikT[0] = p.x * 1000; A.ikT[1] = p.y * 1000; A.ikT[2] = p.z * 1000;
    A.ikT[3] = e.x / DEG; A.ikT[4] = e.y / DEG; A.ikT[5] = e.z / DEG;
}

static M4 ik_target(void) {
    return m4_xyz_rpy(v3(A.ikT[0] / 1000, A.ikT[1] / 1000, A.ikT[2] / 1000), v3(A.ikT[3] * DEG, A.ikT[4] * DEG, A.ikT[5] * DEG));
}

static void robot_changed(int geometryOnly) {
    robot_build(&A.rob);
    meshes_place(&A.rm, &A.rob);
    colrobot_from_meshes(&A.cr, &A.rm, &A.rob);
    A.crVer++;
    A.scanK = -1;
    robot_clamp(&A.rob, A.q);
    compute_wref();
    A.nsols = 0; A.nNum = 0; A.solSel = -1;
    A.ncloud = 0;
    if (!geometryOnly) traj_clear(&A.traj);
}

/* zakłada chwytak (stroke > 0) albo go zdejmuje; TCP przechodzi na końce palców lub na kołnierz */
static void fit_gripper(double stroke, double len) {
    robot_fit_gripper(&A.rob, stroke, len);
    colrobot_learn(&A.cr, &A.rob);
    A.crVer++;
    traj_clear(&A.traj);
    A.playing = 0;
    A.scanK = -1;
    A.ncloud = 0;
    compute_wref();
    ik_target_from_current();
}

static void set_robot(const Robot *r) {
    A.rob = *r;
    robot_build(&A.rob);
    meshes_load(&A.rm, &A.rob);
    colrobot_from_meshes(&A.cr, &A.rm, &A.rob);
    A.crVer++;
    A.scanK = -1;
    cell_reset(&A.cell);
    A.pendAlarm[0] = 0;
    memset(A.jogV, 0, sizeof A.jogV);
    memcpy(A.q, A.rob.qHome, sizeof A.q);
    memcpy(A.holdQ, A.q, sizeof A.q);
    A.grip = A.gripPrev = 1;
    compute_wref();
    A.nsols = 0; A.nNum = 0; A.solSel = -1; A.ncloud = 0; A.meshSel = 0;
    traj_free(&A.traj);
    traj_init(&A.traj, A.rob.n);
    A.playing = 0;
    A.execLine = 0;
    A.trajMsg[0] = 0;
    default_points();
    ik_target_from_current();
    fit_view();
    if (A.rm.nErr) status(2, "Nie wczytano %d siatek: %s", A.rm.nErr, A.rm.firstErr);
    else status(0, "Wczytano model: %s", A.rob.name);
}

/* porównanie z liczbami wg wartości: RH-3FH przed RH-12FH */
static int nat_cmp(const char *a, const char *b) {
    while (*a && *b) {
        if (*a >= '0' && *a <= '9' && *b >= '0' && *b <= '9') {
            char *ea, *eb;
            long x = strtol(a, &ea, 10), y = strtol(b, &eb, 10);
            if (x != y) return x < y ? -1 : 1;
            a = ea; b = eb;
        } else if (*a != *b) return (unsigned char)*a - (unsigned char)*b;
        else { a++; b++; }
    }
    return (unsigned char)*a - (unsigned char)*b;
}
static int lib_cmp(const void *a, const void *b) {
    const Robot *x = (const Robot *)a, *y = (const Robot *)b;
    if (x->order != y->order) return x->order - y->order;
    int g = nat_cmp(x->group, y->group);
    if (g) return g;
    g = nat_cmp(x->name, y->name);
    return g ? g : strcmp(x->path, y->path);
}

static void load_library(void) {
    static char files[MAX_LIB][260];
    char dir[300];
    snprintf(dir, sizeof dir, "%smodels", GetApplicationDirectory());
    int n = plat_list_files(dir, ".robot", files, MAX_LIB);
    if (n == 0) { /* uruchomienie z innego katalogu roboczego */
        n = plat_list_files("models", ".robot", files, MAX_LIB);
    }
    A.nlib = 0;
    for (int i = 0; i < n; i++) {
        char err[200];
        if (robot_load(files[i], &A.lib[A.nlib], err, sizeof err)) A.nlib++;
        else status(2, "%s", err);
    }
    qsort(A.lib, (size_t)A.nlib, sizeof(Robot), lib_cmp);
}

/* ------------------------------------------------------------------ IK */
static void solve_all_ik(void) {
    M4 T = ik_target();
    A.nsols = 0; A.nNum = 0; A.solSel = -1;
    const char *why = "";
    int an = ik_analytic_support(&A.rob, &why);
    if ((A.ikMethod == 0 || A.ikMethod == 1) && an) {
        A.nsols = ik_analytic(&A.rob, T, A.q, A.sols);
        int inl = 0;
        for (int i = 0; i < A.nsols; i++) inl += A.sols[i].within;
        if (A.nsols) snprintf(A.ikMsg, sizeof A.ikMsg, "IK analityczna: %d rozwiązań (%d w ograniczeniach przegubów)", A.nsols, inl);
        else snprintf(A.ikMsg, sizeof A.ikMsg, "IK analityczna: poza przestrzenią roboczą");
        return;
    }
    if (A.ikMethod == 1 && !an) { snprintf(A.ikMsg, sizeof A.ikMsg, "IK analityczna niedostępna: %s", why); return; }
    /* numeryczna z wielu punktów startowych */
    unsigned seed = 99;
    double lmax = 0;
    int iters = 0;
    double err = 0;
    for (int s = 0; s < 24 && A.nNum < 16; s++) {
        double q0[MAXJ];
        if (s == 0) memcpy(q0, A.q, sizeof q0);
        else robot_random_q(&A.rob, q0, &seed);
        IKNumRes r = ik_numeric(&A.rob, T, q0, NULL);
        if (s == 0) { lmax = r.lambdaMax; iters = r.iterations; err = r.error; }
        if (!r.success) continue;
        int dup = 0;
        for (int k = 0; k < A.nNum && !dup; k++) {
            double mx = 0;
            for (int i = 0; i < A.rob.n; i++) mx = fmax(mx, fabs(A.numSols[k][i] - r.q[i]));
            if (mx < 1e-3) dup = 1;
        }
        if (!dup) memcpy(A.numSols[A.nNum++], r.q, sizeof r.q);
    }
    for (int k = 0; k < A.nNum && k < 8; k++) {
        memset(&A.sols[k], 0, sizeof A.sols[k]);
        memcpy(A.sols[k].q, A.numSols[k], sizeof A.sols[k].q);
        A.sols[k].within = robot_within(&A.rob, A.sols[k].q, 1e-9);
        A.sols[k].err = m4_maxdiff(robot_fk_tcp(&A.rob, A.sols[k].q), T);
        snprintf(A.sols[k].label, sizeof A.sols[k].label, "N%d", k + 1);
    }
    A.nsols = A.nNum < 8 ? A.nNum : 8;
    snprintf(A.ikMsg, sizeof A.ikMsg, "IK numeryczna (DLS/LM): %d różnych rozwiązań z 24 startów; start z bieżącej: %d iter., błąd %.1e, λmax %.3f",
             A.nNum, iters, err, lmax);
}

/* ------------------------------------------------------------------ trajektorie */
static void start_play(int fromProgram) {
    A.trajFromProgram = fromProgram;
    A.playT = 0;
    A.execLine = 0;
    A.stepping = 0;
    A.playDir = 1;
    if (fromProgram) cell_reset(&A.cell); /* program zawsze zaczyna od tego samego ustawienia detali */
    cellsim_build(&A.sim, &A.cell, &A.rob, &A.traj);
    A.scanK = A.colOn && A.traj.n > 1 ? 0 : -1;
    A.nscan = 0;
    A.scanText[0] = 0;
    A.playing = A.traj.n > 1;
    if (A.estop || !A.servo) { A.playing = 0; status(2, A.estop ? "E-STOP aktywny – zwolnij go na pendancie" : "Silniki wyłączone – włącz MOTOR na pendancie"); }
}

static void plan_to_q(const double *qt) {
    traj_clear(&A.traj);
    A.traj.nj = A.rob.n;
    plan_ptp(&A.rob, A.q, qt, &A.lim, 0, &A.traj, -1, A.grip);
    snprintf(A.trajMsg, sizeof A.trajMsg, "PTP: czas ruchu %.2f s (wielomian 5. stopnia, synchronizacja osi)", traj_duration(&A.traj));
    start_play(0);
}

static void plan_lin_to(M4 T) {
    traj_clear(&A.traj);
    A.traj.nj = A.rob.n;
    int ok = plan_lin(&A.rob, A.q, T, &A.lim, &A.traj, -1, A.grip);
    if (ok) snprintf(A.trajMsg, sizeof A.trajMsg, "LIN: czas ruchu %.2f s (trapez + SLERP, IK w każdej próbce)", traj_duration(&A.traj));
    else snprintf(A.trajMsg, sizeof A.trajMsg, "LIN przerwany: %s", A.traj.err);
    if (!ok) status(2, "%s", A.traj.err);
    start_play(0);
}

static void plan_ptp_pose(M4 T) {
    IKRes r = solve_ik(&A.rob, T, A.q, IK_AUTO, 200);
    if (!r.ok) { status(2, "Cel nieosiągalny: %s", r.msg ? r.msg : "IK"); return; }
    plan_to_q(r.q);
}

/* ------------------------------------------------------------------ program */
static const char *EX_AS =
    "; Przykład w stylu Kawasaki AS (K-ROSET)\n"
    "; punkty p1, p2, p3 – zakładka Program, lista punktów\n"
    "SPEED 60\n"
    "HOME\n"
    "JAPPRO p1, 40\n"
    "LMOVE p1\n"
    "CLOSEI\n"
    "LDEPART 40\n"
    "JAPPRO p2, 40\n"
    "LMOVE p2\n"
    "OPENI\n"
    "LDEPART 40\n"
    "REPEAT 2\n"
    "  JMOVE p3\n"
    "  LMOVE p3 + (0, 30, 0)\n"
    "  TWAIT 0.3\n"
    "END\n"
    "HOME\n";

static const char *EX_MELFA =
    "' Przykład w stylu MELFA BASIC (RT ToolBox)\n"
    "OVRD 60\n"
    "MOV P1, -40\n"
    "MVS P1\n"
    "HCLOSE 1\n"
    "DLY 0.3\n"
    "MVS P1, -40\n"
    "MOV P2, -40\n"
    "MVS P2\n"
    "HOPEN 1\n"
    "MVS P2, -40\n"
    "FOR I=1 TO 2\n"
    "  MOV P3\n"
    "  MVS P3+(0,30,0)\n"
    "NEXT\n"
    "END\n";

/* skrót programu, punktów i wejść – wykrywa zmiany od ostatniego przeliczenia */
static unsigned prog_hash(void) {
    unsigned h = 2166136261u;
    for (int i = 0; i < A.ed.len; i++) h = (h ^ (unsigned char)A.ed.buf[i]) * 16777619u;
    const unsigned char *p = (const unsigned char *)A.pts;
    for (size_t i = 0; i < sizeof(TeachPoint) * A.npts; i++) h = (h ^ p[i]) * 16777619u;
    for (int i = 0; i < 64; i++) h = (h ^ (unsigned)A.in[i]) * 16777619u;
    return h;
}

static void run_program(void) {
    if (!A.pres) { A.pres = (ProgResult *)calloc(1, sizeof(ProgResult)); traj_init(&A.pres->traj, A.rob.n); }
    memcpy(A.pres->in, A.in, sizeof A.in);
    A.progHash = prog_hash();
    prog_run(&A.rob, A.ed.buf, A.q, A.pts, A.npts, &A.lim, A.grip, A.pres);
    A.ed.nErr = 0;
    for (int i = 0; i < A.pres->nerr && i < 32; i++) A.ed.errLines[A.ed.nErr++] = A.pres->err[i].line;
    /* trajektoria programu staje się bieżącą */
    traj_clear(&A.traj);
    A.traj.nj = A.rob.n;
    for (int k = 0; k < A.pres->traj.n; k++) *traj_push(&A.traj) = A.pres->traj.s[k];
    if (A.pres->nerr) status(2, "Program: linia %d: %s", A.pres->err[0].line, A.pres->err[0].msg);
    else status(0, "Program wykonany: czas cyklu %.2f s", A.pres->cycleTime);
    start_play(1);
}

static void export_csv(const char *path) {
    FILE *f = plat_fopen(path, "wb");
    if (!f) { status(2, "Nie można zapisać %s", path); return; }
    fprintf(f, "t[s]");
    for (int i = 0; i < A.rob.n; i++) fprintf(f, ";q%d[%s]", i + 1, is_rev(i) ? "deg" : "mm");
    for (int i = 0; i < A.rob.n; i++) fprintf(f, ";dq%d[%s/s]", i + 1, is_rev(i) ? "deg" : "mm");
    fprintf(f, ";x[mm];y[mm];z[mm];v[mm/s];chwytak;linia\n");
    for (int k = 0; k < A.traj.n; k++) {
        const Sample *s = &A.traj.s[k];
        fprintf(f, "%.4f", s->t);
        for (int i = 0; i < A.rob.n; i++) fprintf(f, ";%.5f", to_disp(i, s->q[i]));
        for (int i = 0; i < A.rob.n; i++) fprintf(f, ";%.5f", to_disp(i, s->qd[i]));
        fprintf(f, ";%.3f;%.3f;%.3f;%.3f;%.3f;%d\n", s->tcp.x * 1000, s->tcp.y * 1000, s->tcp.z * 1000, s->v * 1000, s->grip, s->line);
    }
    fclose(f);
    status(0, "Zapisano %d próbek: %s", A.traj.n, path);
}

static void save_program(const char *path) {
    FILE *f = plat_fopen(path, "wb");
    if (!f) { status(2, "Nie można zapisać %s", path); return; }
    fprintf(f, "; @robot %s\n", A.rob.name);
    for (int k = 0; k < A.npts; k++) {
        fprintf(f, "; @point %s", A.pts[k].name);
        for (int i = 0; i < A.rob.n; i++) fprintf(f, " %.6f", to_disp(i, A.pts[k].q[i]));
        fprintf(f, "\n");
    }
    /* program bez starych linii @ */
    const char *p = A.ed.buf;
    while (*p) {
        const char *e = strchr(p, '\n');
        size_t l = e ? (size_t)(e - p + 1) : strlen(p);
        if (strncmp(p, "; @", 3)) fwrite(p, 1, l, f);
        p += l;
    }
    fclose(f);
    status(0, "Zapisano program: %s", path);
}

static void load_program(const char *path) {
    FILE *f = plat_fopen(path, "rb");
    if (!f) { status(2, "Nie można otworzyć %s", path); return; }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *buf = (char *)malloc((size_t)sz + 1);
    size_t rd = fread(buf, 1, (size_t)sz, f);
    buf[rd] = 0;
    fclose(f);
    char *body = buf;
    if ((unsigned char)body[0] == 0xEF) body += 3;
    /* punkty z nagłówka */
    int np = 0;
    char *p = body;
    while (*p) {
        char *e = strchr(p, '\n');
        if (!strncmp(p, "; @point ", 9) && np < MAX_POINTS) {
            char name[32];
            int off = 0;
            if (sscanf(p + 9, "%31s%n", name, &off) == 1) {
                char *s = p + 9 + off;
                TeachPoint tp;
                memset(&tp, 0, sizeof tp);
                snprintf(tp.name, sizeof tp.name, "%s", name);
                for (int i = 0; i < A.rob.n; i++) {
                    char *end;
                    double v = strtod(s, &end);
                    if (end == s) break;
                    tp.q[i] = from_disp(i, v);
                    s = end;
                }
                A.pts[np++] = tp;
            }
        }
        if (!e) break;
        p = e + 1;
    }
    if (np) A.npts = np;
    ted_set(&A.ed, body);
    free(buf);
    snprintf(A.progPath, sizeof A.progPath, "%s", path);
    status(0, "Wczytano program (%d punktów)", np);
}

/* ------------------------------------------------------------------ port szeregowy */
static const int BAUDS[] = {9600, 57600, 115200, 230400, 500000, 1000000};

static void format_frame(char *out, int cap) {
    int fmt = A.fmtSel, n = A.rob.n, k = 0;
    double v[MAXJ];
    for (int i = 0; i < n; i++) v[i] = to_disp(i, A.q[i]) * (A.invert[i] ? -1 : 1);
    if (fmt == 2) {
        k += snprintf(out + k, cap - k, "{\"q\":[");
        for (int i = 0; i < n; i++) k += snprintf(out + k, cap - k, "%s%.2f", i ? "," : "", v[i]);
        snprintf(out + k, cap - k, "],\"g\":%.2f}\n", A.grip);
    } else if (fmt == 1) {
        k += snprintf(out + k, cap - k, "S");
        for (int i = 0; i < n; i++) {
            double s = 2048 + v[i] / 360 * 4096;
            s = s < 0 ? 0 : s > 4095 ? 4095 : s;
            k += snprintf(out + k, cap - k, " %d", (int)floor(s + 0.5));
        }
        snprintf(out + k, cap - k, " G%d\n", (int)floor(A.grip * 100 + 0.5));
    } else {
        k += snprintf(out + k, cap - k, "J");
        for (int i = 0; i < n; i++) k += snprintf(out + k, cap - k, " %.2f", v[i]);
        snprintf(out + k, cap - k, " G%.2f\n", A.grip);
    }
}

static void serial_tick(void) {
    if (!serial_is_open()) return;
    char buf[512];
    int n = serial_read(buf, sizeof buf);
    if (n < 0) { status(2, "Połączenie przerwane"); return; }
    for (int i = 0; i < n; i++) {
        char c = buf[i];
        if (c == '\n' || A.rxLen >= (int)sizeof A.rxLine - 1) {
            A.rxLine[A.rxLen] = 0;
            /* dopisz do logu (ostatnie linie) */
            size_t L = strlen(A.rxLog), add = strlen(A.rxLine) + 1;
            if (L + add >= sizeof A.rxLog) { memmove(A.rxLog, A.rxLog + L / 2, L - L / 2 + 1); L = strlen(A.rxLog); }
            snprintf(A.rxLog + L, sizeof A.rxLog - L, "%s\n", A.rxLine);
            A.rxLen = 0;
        } else if (c != '\r') A.rxLine[A.rxLen++] = c;
    }
    double now = GetTime();
    if (A.live && now - A.lastSend >= 1.0 / A.rateHz) {
        format_frame(A.lastFrame, sizeof A.lastFrame);
        if (serial_write(A.lastFrame, (int)strlen(A.lastFrame)) < 0) status(2, "Błąd zapisu do portu");
        A.lastSend = now;
    }
}

/* ------------------------------------------------------------------ kamera i scena */
static void update_camera(void) {
    Vector3 off = {cosf(A.pitch) * cosf(A.yaw), cosf(A.pitch) * sinf(A.yaw), sinf(A.pitch)};
    A.cam.position = Vector3Add(A.target, Vector3Scale(off, A.dist));
    A.cam.target = A.target;
    A.cam.up = (Vector3){0, 0, 1};
    A.cam.fovy = 40;
    A.cam.projection = CAMERA_PERSPECTIVE;
}

static void begin_view3d(void) {
    rlDrawRenderBatchActive();
    float sx = (float)GetRenderWidth() / GetScreenWidth(), sy = (float)GetRenderHeight() / GetScreenHeight();
    Rectangle v = A.view;
    rlViewport((int)(v.x * sx), (int)((GetScreenHeight() - v.y - v.height) * sy), (int)(v.width * sx), (int)(v.height * sy));
    rlMatrixMode(RL_PROJECTION);
    rlPushMatrix();
    rlLoadIdentity();
    double nearP = fmax(0.002, A.dist * 0.01), farP = A.dist * 50 + 10;
    double top = nearP * tan(A.cam.fovy * 0.5 * DEG2RAD), right = top * v.width / v.height;
    rlFrustum(-right, right, -top, top, nearP, farP);
    rlMatrixMode(RL_MODELVIEW);
    rlLoadIdentity();
    Matrix view = MatrixLookAt(A.cam.position, A.cam.target, A.cam.up);
    rlMultMatrixf(MatrixToFloat(view));
    rlEnableDepthTest();
}

static void end_view3d(void) {
    EndMode3D();
    rlViewport(0, 0, GetRenderWidth(), GetRenderHeight());
}

static Vector2 world_to_screen(V3 p) {
    Vector2 s = GetWorldToScreenEx(vrl(p), A.cam, (int)A.view.width, (int)A.view.height);
    return (Vector2){s.x + A.view.x, s.y + A.view.y};
}

static Ray mouse_ray(void) {
    Vector2 m = GetMousePosition();
    return GetScreenToWorldRayEx((Vector2){m.x - A.view.x, m.y - A.view.y}, A.cam, (int)A.view.width, (int)A.view.height);
}

static float seg_dist(Vector2 p, Vector2 a, Vector2 b) {
    Vector2 ab = Vector2Subtract(b, a);
    float t = Vector2DotProduct(Vector2Subtract(p, a), ab) / fmaxf(1e-6f, Vector2DotProduct(ab, ab));
    t = Clamp(t, 0, 1);
    return Vector2Distance(p, Vector2Add(a, Vector2Scale(ab, t)));
}

/* parametr t na osi (p + t·a) najbliższy promieniowi myszy */
static double axis_param(V3 p, V3 a, Ray r) {
    V3 o = v3(r.position.x, r.position.y, r.position.z), d = v3_normalize(v3(r.direction.x, r.direction.y, r.direction.z));
    V3 w0 = v3_sub(p, o);
    double b = v3_dot(a, d), dd = v3_dot(a, w0), e = v3_dot(d, w0), den = 1 - b * b;
    if (fabs(den) < 1e-9) return 0;
    return (b * e - dd) / den;
}

static float gizmo_size(void) { return A.dist * 0.16f; }

static void cell_edited(void);
static void draw_cell(void);
static float shown_grip(void);
static int over_pendant(void);

/* gizmo steruje TCP, a w zakładce Stanowisko wybranym obiektem */
static int gizmo_obj(void) { return A.tab == TAB_CELL && A.objSel >= 0 && A.objSel < A.cell.n ? A.objSel : -1; }

static void gizmo_input(int mouseInView) {
    int go = A.gizDrag ? A.gizObj : gizmo_obj();
    M4 T = go >= 0 ? A.cell.o[go].T : robot_fk_tcp(&A.rob, A.q);
    V3 p = m4_pos(T);
    float L = gizmo_size();
    Vector2 m = GetMousePosition();
    if (!A.gizDrag) {
        A.gizHover = -1;
        if (!mouseInView || !A.showGizmo) return;
        float best = 10;
        for (int k = 0; k < 3; k++) {
            V3 a = k == 0 ? v3(1, 0, 0) : k == 1 ? v3(0, 1, 0) : v3(0, 0, 1);
            float d = seg_dist(m, world_to_screen(p), world_to_screen(v3_add(p, v3_scale(a, L))));
            if (d < best) { best = d; A.gizHover = k; }
        }
        if (A.gizHover >= 0 && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            if (go >= 0) { cell_reset(&A.cell); T = A.cell.o[go].home; p = m4_pos(T); }
            A.gizDrag = 1;
            A.gizObj = go;
            A.gizAxis = A.gizHover == 0 ? v3(1, 0, 0) : A.gizHover == 1 ? v3(0, 1, 0) : v3(0, 0, 1);
            A.gizStartPos = p;
            A.gizStartT = T;
            A.gizT0 = axis_param(p, A.gizAxis, mouse_ray());
            memcpy(A.gizQ0, A.q, sizeof A.gizQ0);
            A.playing = 0;
        }
        return;
    }
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) { A.gizDrag = 0; return; }
    double t = axis_param(A.gizStartPos, A.gizAxis, mouse_ray()) - A.gizT0;
    M4 Td = A.gizStartT;
    V3 np = v3_add(A.gizStartPos, v3_scale(A.gizAxis, t));
    Td.m[3] = np.x; Td.m[7] = np.y; Td.m[11] = np.z;
    if (A.gizObj >= 0) {
        if (A.gizObj < A.cell.n) { A.cell.o[A.gizObj].home = Td; cell_edited(); }
        return;
    }
    IKRes r = solve_ik(&A.rob, Td, A.q, IK_AUTO, 60);
    A.gizFail = !r.ok;
    if (r.ok) {
        double jump = 0;
        for (int i = 0; i < A.rob.n; i++) jump = fmax(jump, fabs(r.q[i] - A.q[i]));
        if (jump < 1.0) memcpy(A.q, r.q, sizeof A.q);
        else A.gizFail = 1;
    }
}

static void draw_gizmo(void) {
    if (!A.showGizmo) return;
    int go = gizmo_obj();
    V3 p = m4_pos(go >= 0 ? A.cell.o[go].T : robot_fk_tcp(&A.rob, A.q));
    float L = gizmo_size(), th = L * 0.025f;
    Color base[3] = {{220, 50, 47, 255}, {60, 170, 60, 255}, {38, 110, 220, 255}};
    rlDrawRenderBatchActive();
    rlDisableDepthTest();
    for (int k = 0; k < 3; k++) {
        V3 a = k == 0 ? v3(1, 0, 0) : k == 1 ? v3(0, 1, 0) : v3(0, 0, 1);
        Color c = base[k];
        if (A.gizHover == k || (A.gizDrag && v3_dot(a, A.gizAxis) > 0.9)) c = (Color){255, 190, 0, 255};
        if (A.gizDrag && A.gizFail && v3_dot(a, A.gizAxis) > 0.9) c = (Color){200, 0, 0, 255};
        draw_cyl(p, v3_add(p, v3_scale(a, L * 0.82)), th, c);
        draw_sphere(v3_add(p, v3_scale(a, L * 0.86)), th * 3.2f, c);
    }
    draw_sphere(p, th * 2.2f, (Color){250, 250, 250, 255});
    rlDrawRenderBatchActive();
    rlEnableDepthTest();
}

static void gen_cloud(void) {
    int N = A.cloudN;
    free(A.cloudP); free(A.cloudW);
    A.cloudP = (V3 *)malloc(sizeof(V3) * N);
    A.cloudW = (float *)malloc(sizeof(float) * N);
    unsigned seed = 2024;
    float wmax = 0;
    for (int k = 0; k < N; k++) {
        double q[MAXJ];
        robot_random_q(&A.rob, q, &seed);
        A.cloudP[k] = m4_pos(robot_fk_tcp(&A.rob, q));
        A.cloudW[k] = (float)(robot_manip(&A.rob, q) / A.wRef);
        if (A.cloudW[k] > wmax) wmax = A.cloudW[k];
    }
    A.ncloud = N;
    A.cloudWmax = wmax;
    A.showCloud = true;
    status(0, "Przestrzeń robocza: %d losowych konfiguracji, kolor = manipulowalność", N);
}

/* skala sekwencyjna (jeden odcień, jasny → ciemny) */
static Color seq_color(float t) {
    t = Clamp(t, 0, 1);
    Color a = {198, 219, 239, 255}, b = {8, 48, 107, 255};
    return (Color){(unsigned char)(a.r + (b.r - a.r) * t), (unsigned char)(a.g + (b.g - a.g) * t), (unsigned char)(a.b + (b.b - a.b) * t), 255};
}

static void draw_cloud(void) {
    if (!A.showCloud || !A.ncloud) return;
    Matrix v = MatrixLookAt(A.cam.position, A.cam.target, A.cam.up);
    Vector3 right = {v.m0, v.m4, v.m8}, up = {v.m1, v.m5, v.m9};
    float s = (float)(A.rob.reach * 0.0045);
    rlBegin(RL_QUADS);
    for (int k = 0; k < A.ncloud; k++) {
        Color c = seq_color(A.cloudW[k]);
        Vector3 p = vrl(A.cloudP[k]);
        Vector3 r = Vector3Scale(right, s), u = Vector3Scale(up, s);
        rlColor4ub(c.r, c.g, c.b, 255);
        Vector3 a = Vector3Subtract(Vector3Subtract(p, r), u), b = Vector3Subtract(Vector3Add(p, r), u);
        Vector3 cc = Vector3Add(Vector3Add(p, r), u), d = Vector3Add(Vector3Subtract(p, r), u);
        rlVertex3f(a.x, a.y, a.z); rlVertex3f(b.x, b.y, b.z); rlVertex3f(cc.x, cc.y, cc.z); rlVertex3f(d.x, d.y, d.z);
    }
    rlEnd();
}

static void draw_path(void) {
    if (!A.showPath || A.traj.n < 2) return;
    rlBegin(RL_LINES);
    for (int k = 1; k < A.traj.n; k++) {
        V3 a = A.traj.s[k - 1].tcp, b = A.traj.s[k].tcp;
        rlColor4ub(225, 29, 72, 255);
        rlVertex3f((float)a.x, (float)a.y, (float)a.z);
        rlVertex3f((float)b.x, (float)b.y, (float)b.z);
    }
    rlEnd();
}

static void draw_points3d(void) {
    if (A.tab != TAB_PROG && A.tab != TAB_TRAJ) return;
    float s = (float)(A.rob.reach * 0.06);
    for (int k = 0; k < A.npts; k++) {
        M4 T = robot_fk_tcp(&A.rob, A.pts[k].q);
        draw_frame(T, s, s * 0.04f);
    }
}

static void draw_ellipsoid_tcp(void) {
    if (!A.showEllipsoid) return;
    MN J = robot_jacobian(&A.rob, A.q, NULL);
    MN Jv = mn_zeros(3, A.rob.n);
    for (int i = 0; i < 3; i++) for (int j = 0; j < A.rob.n; j++) Jv.a[i][j] = J.a[i][j];
    MN Jt = mn_T(&Jv);
    MN G = mn_mul(&Jv, &Jt);
    double vals[3];
    MN V;
    mn_eig_sym(&G, vals, &V);
    double mx = sqrt(fmax(vals[0], 1e-30));
    double sc = A.rob.reach * 0.22 / mx;
    V3 e0 = v3(V.a[0][0], V.a[1][0], V.a[2][0]), e1 = v3(V.a[0][1], V.a[1][1], V.a[2][1]);
    V3 e2 = v3_cross(e0, e1);
    M3 R = {{e0.x, e1.x, e2.x, e0.y, e1.y, e2.y, e0.z, e1.z, e2.z}};
    M4 T = m4_from_rp(R, m4_pos(robot_fk_tcp(&A.rob, A.q)));
    V3 radii = v3(fmax(sqrt(fmax(vals[0], 0)) * sc, A.rob.reach * 0.003), fmax(sqrt(fmax(vals[1], 0)) * sc, A.rob.reach * 0.003),
                  fmax(sqrt(fmax(vals[2], 0)) * sc, A.rob.reach * 0.003));
    rlDisableDepthMask();
    draw_ellipsoid(T, radii, (Color){16, 185, 129, 90});
    rlDrawRenderBatchActive();
    rlEnableDepthMask();
}

static void draw_scene(void) {
    DrawRectangleGradientV((int)A.view.x, (int)A.view.y, (int)A.view.width, (int)A.view.height, (Color){236, 240, 245, 255}, (Color){206, 213, 223, 255});
    begin_view3d();
    begin_lit(A.cam);
    float ext = (float)(ceil(A.rob.reach * 1.2 * 10) / 10);
    float step = A.rob.reach > 1.2 ? 0.1f : (A.rob.reach > 0.4 ? 0.05f : 0.02f);
    draw_floor(ext, step);
    rlDrawRenderBatchActive();
    draw_frame(m4_identity(), (float)(A.rob.reach * 0.15), (float)(A.rob.reach * 0.004));
    DrawOpts o = {A.showMeshes, A.showSkel, A.showFrames, A.showAxes, (float)(A.rob.reach * 0.09), -1, 1, 0, A.hitMask};
    draw_robot(&A.rob, &A.rm, A.q, shown_grip(), &o);
    draw_cell();
    draw_cloud();
    draw_path();
    draw_points3d();
    if (A.showGhost && A.tab == TAB_IK && A.solSel >= 0 && A.solSel < A.nsols) {
        DrawOpts g = o;
        g.alpha = 0.35f;
        g.tint = 0x7c3aed;
        g.showFrames = 0;
        g.hitMask = 0;
        rlDisableDepthMask();
        draw_robot(&A.rob, &A.rm, A.sols[A.solSel].q, A.grip, &g);
        rlDrawRenderBatchActive();
        rlEnableDepthMask();
    }
    if (A.tab == TAB_IK) {
        M4 Tt = ik_target();
        draw_frame(Tt, (float)(A.rob.reach * 0.1), (float)(A.rob.reach * 0.005));
    }
    draw_ellipsoid_tcp();
    draw_gizmo();
    end_view3d();
}

/* ------------------------------------------------------------------ elementy panelu */
static float px, py, pw; /* kursor układu panelu */

static void sec(const char *title) {
    py += 6;
    ui_text(title, px, py, COL_TEXT);
    py += 22;
    DrawLine((int)px, (int)py, (int)(px + pw), (int)py, COL_BORDER);
    py += 6;
}

static int btn(float x, float y, float w, const char *t) { return GuiButton((Rectangle){x, y, w, 26}, t); }

static void label(const char *t, float x, float y) { ui_text_small(t, x, y + 5, COL_MUTED); }

static void mat_text(M4 m, float x, float y, int mm) {
    for (int i = 0; i < 4; i++) {
        char line[160];
        double s = mm ? 1000 : 1;
        snprintf(line, sizeof line, "%9.4f %9.4f %9.4f %10.2f", m.m[i * 4], m.m[i * 4 + 1], m.m[i * 4 + 2], m.m[i * 4 + 3] * (i < 3 ? s : 1));
        ui_text_mono(line, x, y + i * 17, COL_TEXT);
    }
}

#include "app_cell.inc"
#include "app_pendant.inc"

/* ------------------------------------------------------------------ zakładka Robot */
static void tab_robot(void) {
    Robot *r = &A.rob;
    sec("Model");
    ui_text(r->name, px, py, COL_TEXT);
    py += 22;
    if (r->manufacturer[0]) { ui_text_small(r->manufacturer, px, py, COL_MUTED); py += 18; }
    if (r->description[0]) py += ui_text_wrap(r->description, (Rectangle){px, py, pw, 100}, COL_MUTED, 1) + 2;
    if (r->approximate) {
        py += ui_text_wrap("Parametry przybliżone (z wymiarów katalogowych) – do nauki i planowania, nie do programowania offline prawdziwej celi.",
                           (Rectangle){px, py, pw, 60}, COL_WARN, 1) + 4;
    }
    char info[200];
    const char *why = "";
    int an = ik_analytic_support(r, &why);
    snprintf(info, sizeof info, "%d przegubów · %s · IK: %s%s%s", r->n, r->kind == KIND_URDF ? "URDF" : (r->modified ? "DH zmodyfikowane" : "DH standardowe"),
             an ? "analityczna (do 8 rozwiązań)" : "numeryczna DLS", an ? "" : " – ", an ? "" : why);
    py += ui_text_wrap(info, (Rectangle){px, py, pw, 60}, COL_TEXT, 1) + 4;

    int changed = 0;
    if (r->kind == KIND_DH) {
        sec("Tabela Denavita–Hartenberga");
        int conv = r->modified;
        GuiToggleGroup((Rectangle){px, py, 130, 24}, "Standardowa;Zmodyfikowana", &conv);
        if (conv != r->modified) { r->modified = conv; changed = 1; }
        py += 32;
        const char *hdr[] = {"#", "typ", "θ/offset [°]", "d [mm]", "a [mm]", "α [°]", "min", "max"};
        float cx[] = {0, 22, 62, 140, 212, 284, 352, 430};
        float cw[] = {20, 36, 74, 68, 68, 64, 74, 74};
        for (int k = 0; k < 8; k++) ui_text_small(hdr[k], px + cx[k], py, COL_MUTED);
        py += 20;
        for (int i = 0; i < r->n; i++) {
            DHRow *d = &r->dh[i];
            char num[8];
            snprintf(num, sizeof num, "%d", i + 1);
            ui_text_small(num, px + 4, py + 4, COL_TEXT);
            bool pr = d->type == JP;
            if (GuiButton((Rectangle){px + cx[1], py, cw[1], 24}, pr ? "P" : "R")) {
                d->type = pr ? JR : JP;
                if (d->type == JP) { d->qlim[0] = 0; d->qlim[1] = 0.3; } else { d->qlim[0] = -PI_D; d->qlim[1] = PI_D; }
                changed = 1;
            }
            double th = d->theta / DEG, dd = d->d * 1000, aa = d->a * 1000, al = d->alpha / DEG;
            double qs = d->type == JR ? 1 / DEG : 1000, lo = d->qlim[0] * qs, hi = d->qlim[1] * qs;
            int base = 1000 + i * 10;
            if (ui_num((Rectangle){px + cx[2], py, cw[2], 24}, &th, "%.2f", 1, base + 1)) { d->theta = th * DEG; changed = 1; }
            if (ui_num((Rectangle){px + cx[3], py, cw[3], 24}, &dd, "%.2f", 1, base + 2)) { d->d = dd / 1000; changed = 1; }
            if (ui_num((Rectangle){px + cx[4], py, cw[4], 24}, &aa, "%.2f", 1, base + 3)) { d->a = aa / 1000; changed = 1; }
            if (ui_num((Rectangle){px + cx[5], py, cw[5], 24}, &al, "%.1f", 15, base + 4)) { d->alpha = al * DEG; changed = 1; }
            if (ui_num((Rectangle){px + cx[6], py, cw[6], 24}, &lo, "%.1f", 5, base + 5)) { d->qlim[0] = lo / qs; changed = 1; }
            if (ui_num((Rectangle){px + cx[7], py, cw[7], 24}, &hi, "%.1f", 5, base + 6)) { d->qlim[1] = hi / qs; changed = 1; }
            py += 28;
        }
        if (btn(px, py, 120, "+ przegub") && r->n < MAXJ) {
            DHRow *d = &r->dh[r->n];
            memset(d, 0, sizeof *d);
            d->type = JR; d->a = 0.1; d->qlim[0] = -PI_D; d->qlim[1] = PI_D;
            r->qHome[r->n] = 0;
            r->n++;
            traj_free(&A.traj);
            traj_init(&A.traj, r->n);
            changed = 1;
        }
        if (btn(px + 128, py, 120, "− przegub") && r->n > 1) { r->n--; traj_free(&A.traj); traj_init(&A.traj, r->n); changed = 1; }
        ui_text_small("przegub P: θ stałe, d = q + offset", px + 260, py + 5, COL_MUTED);
        py += 34;
    } else {
        sec("Przeguby (URDF)");
        for (int i = 0; i < r->n; i++) {
            UrdfJoint *u = &r->uj[i];
            V3 p = m4_pos(u->origin), e = r_to_rpy(m4_rot(u->origin));
            char line[200];
            snprintf(line, sizeof line, "%d %s %s  xyz [%.1f %.1f %.1f] mm  rpy [%.1f %.1f %.1f]°  oś [%.2g %.2g %.2g]", i + 1,
                     u->type == JR ? "R" : "P", u->name, p.x * 1000, p.y * 1000, p.z * 1000, e.x / DEG, e.y / DEG, e.z / DEG, u->axis.x, u->axis.y, u->axis.z);
            py += ui_text_wrap(line, (Rectangle){px, py, pw, 40}, COL_TEXT, 1);
        }
        py += 6;
    }
    sec("Narzędzie (TCP względem kołnierza) i baza");
    {
        V3 tp = m4_pos(r->tool), te = r_to_rpy(m4_rot(r->tool));
        double v[6] = {tp.x * 1000, tp.y * 1000, tp.z * 1000, te.x / DEG, te.y / DEG, te.z / DEG};
        const char *nm[6] = {"x", "y", "z", "R", "P", "Y"};
        int ch = 0;
        label("narzędzie [mm, °]", px, py);
        for (int k = 0; k < 6; k++) {
            ui_text_small(nm[k], px + 118 + k * 68, py + 5, COL_MUTED);
            ch |= ui_num((Rectangle){px + 130 + k * 68, py, 52, 24}, &v[k], "%.1f", 1, 1200 + k);
        }
        if (ch) { r->tool = m4_xyz_rpy(v3(v[0] / 1000, v[1] / 1000, v[2] / 1000), v3(v[3] * DEG, v[4] * DEG, v[5] * DEG)); changed = 1; }
        py += 30;
        V3 bp = m4_pos(r->base), be = r_to_rpy(m4_rot(r->base));
        double b[6] = {bp.x * 1000, bp.y * 1000, bp.z * 1000, be.x / DEG, be.y / DEG, be.z / DEG};
        ch = 0;
        label("baza [mm, °]", px, py);
        for (int k = 0; k < 6; k++) {
            ui_text_small(nm[k], px + 118 + k * 68, py + 5, COL_MUTED);
            ch |= ui_num((Rectangle){px + 130 + k * 68, py, 52, 24}, &b[k], "%.1f", 1, 1210 + k);
        }
        if (ch) { r->base = m4_xyz_rpy(v3(b[0] / 1000, b[1] / 1000, b[2] / 1000), v3(b[3] * DEG, b[4] * DEG, b[5] * DEG)); changed = 1; }
        py += 32;
        if (btn(px, py, 250, "Bieżąca konfiguracja → HOME")) { memcpy(r->qHome, A.q, sizeof r->qHome); status(0, "Ustawiono pozycję domową"); }
        if (btn(px + 258, py, 120, "Idź do HOME")) plan_to_q(r->qHome);
        py += 34;
    }
    if (r->nMesh) {
        sec("Siatki 3D (STL) – położenie części");
        int n = r->nMesh;
        float lh = 22;
        for (int k = 0; k < n; k++) {
            Rectangle rr = {px, py + k * lh, 250, lh - 2};
            int selk = k == A.meshSel;
            if (selk) DrawRectangleRec(rr, (Color){219, 234, 254, 255});
            if (ui_clicked(rr)) A.meshSel = k;
            char t[96];
            snprintf(t, sizeof t, "%s%s", A.rm.m[k].ok ? "" : "⚠ ", r->mesh[k].name[0] ? r->mesh[k].name : r->mesh[k].file);
            ui_text_small(t, px + 4, py + k * lh + 2, A.rm.m[k].ok ? COL_TEXT : COL_BAD);
        }
        float yy = py;
        if (A.meshSel >= 0 && A.meshSel < n) {
            MeshDef *m = &r->mesh[A.meshSel];
            float x0 = px + 262;
            double fr = m->frame;
            label("ramka", x0, yy);
            if (ui_num((Rectangle){x0 + 70, yy, 50, 24}, &fr, "%.0f", 1, 1300)) { m->frame = (int)clampd(floor(fr + 0.5), 0, r->n); changed = 1; }
            yy += 28;
            double v[6] = {m->xyz.x, m->xyz.y, m->xyz.z, m->rpy.x, m->rpy.y, m->rpy.z};
            const char *nm[6] = {"x [mm]", "y [mm]", "z [mm]", "roll [°]", "pitch [°]", "yaw [°]"};
            int ch = 0;
            for (int k = 0; k < 6; k++) {
                label(nm[k], x0, yy);
                ch |= ui_num((Rectangle){x0 + 70, yy, 90, 24}, &v[k], "%.2f", k < 3 ? 0.5 : 5, 1301 + k);
                yy += 27;
            }
            if (ch) { m->xyz = v3(v[0], v[1], v[2]); m->rpy = v3(v[3], v[4], v[5]); changed = 1; }
            ui_text_small(m->placementZero ? "poza w złożeniu przy q = 0" : "poza względem ramki członu", x0, yy + 2, COL_MUTED);
            yy += 20;
        }
        py = fmaxf(py + n * lh, yy) + 6;
    }
    sec("Plik modelu");
    if (btn(px, py, 170, "Zapisz model…")) {
        char path[520] = "";
        snprintf(path, sizeof path, "%s.robot", r->name);
        for (char *c = path; *c; c++) if (strchr("\\/:*?\"<>|", *c)) *c = '_';
        if (plat_file_dialog(1, "Zapisz model robota", "Model robota (*.robot)|*.robot", "robot", path, sizeof path)) {
            if (robot_save(path, r)) status(0, "Zapisano %s", path); else status(2, "Błąd zapisu %s", path);
        }
    }
    if (btn(px + 178, py, 170, "Eksport URDF…")) {
        char path[520] = "robot.urdf";
        if (plat_file_dialog(1, "Eksport URDF", "URDF (*.urdf)|*.urdf", "urdf", path, sizeof path)) {
            if (urdf_export(path, r)) status(0, "Wyeksportowano %s", path); else status(2, "Błąd zapisu %s", path);
        }
    }
    if (btn(px + 356, py, 170, "Przywróć z biblioteki")) {
        for (int i = 0; i < A.nlib; i++) if (!strcmp(A.lib[i].path, r->path)) { set_robot(&A.lib[i]); return; }
    }
    py += 34;
    if (changed) robot_changed(1);
}

/* ------------------------------------------------------------------ zakładka Sterowanie */
static void tab_jog(void) {
    Robot *r = &A.rob;
    sec("Przeguby (JOG osiowy)");
    for (int i = 0; i < r->n; i++) {
        float v = (float)to_disp(i, A.q[i]);
        float lo = (float)to_disp(i, r->L[i].qlim[0]), hi = (float)to_disp(i, r->L[i].qlim[1]);
        char nm[48];
        snprintf(nm, sizeof nm, "%s", r->L[i].name);
        ui_text_small(nm, px, py + 4, COL_TEXT);
        if (btn(px + 110, py, 26, "−")) { A.q[i] = clampd(A.q[i] - from_disp(i, 1), r->L[i].qlim[0], r->L[i].qlim[1]); A.playing = 0; }
        float old = v;
        GuiSliderBar((Rectangle){px + 142, py + 3, 250, 20}, NULL, NULL, &v, lo, hi);
        if (v != old) { A.q[i] = from_disp(i, v); A.playing = 0; }
        if (btn(px + 398, py, 26, "+")) { A.q[i] = clampd(A.q[i] + from_disp(i, 1), r->L[i].qlim[0], r->L[i].qlim[1]); A.playing = 0; }
        double dv = to_disp(i, A.q[i]);
        if (ui_num((Rectangle){px + 430, py, 72, 26}, &dv, "%.2f", 1, 2000 + i)) {
            A.q[i] = clampd(from_disp(i, dv), r->L[i].qlim[0], r->L[i].qlim[1]);
            A.playing = 0;
        }
        ui_text_small(unit_of(i), px + 506, py + 5, COL_MUTED);
        /* pasek zakresu – blisko ograniczenia na czerwono */
        double fr = (A.q[i] - r->L[i].qlim[0]) / fmax(1e-9, r->L[i].qlim[1] - r->L[i].qlim[0]);
        if (fr < 0.03 || fr > 0.97) DrawRectangle((int)px + 142, (int)py + 24, 250, 2, COL_BAD);
        py += 32;
    }
    if (btn(px, py, 100, "HOME")) { plan_to_q(r->qHome); }
    if (btn(px + 108, py, 100, "Zero")) {
        double z[MAXJ] = {0};
        robot_clamp(r, z);
        plan_to_q(z);
    }
    float g = A.grip * 100;
    ui_text_small("chwytak", px + 230, py + 5, COL_TEXT);
    GuiSliderBar((Rectangle){px + 290, py + 3, 150, 20}, NULL, NULL, &g, 0, 100);
    A.grip = g / 100;
    char gt[32];
    snprintf(gt, sizeof gt, "%.0f%% otw.", g);
    ui_text_small(gt, px + 448, py + 5, COL_MUTED);
    py += 36;

    sec("JOG kartezjański (IK w każdym kroku)");
    GuiToggleGroup((Rectangle){px, py, 90, 24}, "Baza;Narzędzie", &A.jogFrame);
    GuiToggleGroup((Rectangle){px + 200, py, 72, 24}, "0.1 mm;1 mm;10 mm", &A.jogStep);
    py += 32;
    static const double steps[3] = {0.0001, 0.001, 0.01}, rsteps[3] = {0.1, 1, 5};
    const char *lb[12] = {"X−", "X+", "Y−", "Y+", "Z−", "Z+", "Rx−", "Rx+", "Ry−", "Ry+", "Rz−", "Rz+"};
    for (int k = 0; k < 12; k++) {
        float x = px + (k % 6) * 86, y = py + (k / 6) * 32;
        if (btn(x, y, 80, lb[k])) {
            int ax = (k / 2) % 3, rot = k >= 6;
            double s = (k % 2) ? 1 : -1;
            M4 T = robot_fk_tcp(r, A.q), D;
            if (!rot) {
                double d = steps[A.jogStep] * s;
                D = m4_trans(ax == 0 ? d : 0, ax == 1 ? d : 0, ax == 2 ? d : 0);
            } else {
                double a = rsteps[A.jogStep] * DEG * s;
                D = ax == 0 ? m4_rotx(a) : ax == 1 ? m4_roty(a) : m4_rotz(a);
            }
            M4 Tn;
            if (A.jogFrame == 1) Tn = m4_mul(T, D);
            else if (!rot) Tn = m4_mul(D, T);
            else { M3 R = m3_mul(m4_rot(D), m4_rot(T)); Tn = m4_from_rp(R, m4_pos(T)); }
            IKRes res = solve_ik(r, Tn, A.q, IK_AUTO, 100);
            if (res.ok) { memcpy(A.q, res.q, sizeof A.q); A.playing = 0; }
            else status(2, "JOG: %s", res.msg ? res.msg : "IK nie zbiegła");
        }
    }
    py += 66;
    ui_text_small("kroki obrotu: 0,1° / 1° / 5°. Przeciągnij strzałki gizma w widoku 3D, aby przesuwać TCP.", px, py, COL_MUTED);
    py += 22;

    sec("Kinematyka prosta – poza TCP");
    M4 T = robot_fk_tcp(r, A.q);
    V3 p = m4_pos(T), e = r_to_rpy(m4_rot(T));
    Quat qq = r_to_quat(m4_rot(T));
    char line[200];
    snprintf(line, sizeof line, "x %.2f   y %.2f   z %.2f  mm", p.x * 1000, p.y * 1000, p.z * 1000);
    ui_text_mono(line, px, py, COL_TEXT); py += 18;
    snprintf(line, sizeof line, "RPY  %.2f  %.2f  %.2f  °", e.x / DEG, e.y / DEG, e.z / DEG);
    ui_text_mono(line, px, py, COL_TEXT); py += 18;
    snprintf(line, sizeof line, "kwaternion  w %.4f  x %.4f  y %.4f  z %.4f", qq.w, qq.x, qq.y, qq.z);
    ui_text_mono(line, px, py, COL_TEXT); py += 22;
    ui_text_small("T₀ₜ (translacja w mm):", px, py, COL_MUTED);
    py += 18;
    mat_text(T, px, py, 1);
    py += 74;
}

/* ------------------------------------------------------------------ zakładka IK */
static void tab_ik(void) {
    Robot *r = &A.rob;
    sec("Zadana poza TCP (układ świata)");
    const char *nm[6] = {"x [mm]", "y [mm]", "z [mm]", "R [°]", "P [°]", "Y [°]"};
    for (int k = 0; k < 6; k++) {
        float x = px + (k % 3) * 176, y = py + (k / 3) * 30;
        label(nm[k], x, y);
        ui_num((Rectangle){x + 58, y, 104, 24}, &A.ikT[k], "%.2f", k < 3 ? 1 : 5, 3000 + k);
    }
    py += 64;
    if (btn(px, py, 200, "Pobierz z bieżącej pozy")) ik_target_from_current();
    GuiToggleGroup((Rectangle){px + 212, py, 100, 26}, "Auto;Analityczna;Numeryczna", &A.ikMethod);
    py += 34;
    if (btn(px, py, 200, "Oblicz rozwiązania")) solve_all_ik();
    if (btn(px + 208, py, 150, "PTP do celu")) plan_ptp_pose(ik_target());
    if (btn(px + 366, py, 150, "LIN do celu")) plan_lin_to(ik_target());
    py += 34;
    if (A.ikMsg[0]) py += ui_text_wrap(A.ikMsg, (Rectangle){px, py, pw, 60}, COL_TEXT, 1) + 4;
    if (A.nsols) {
        sec("Rozwiązania (kliknij – podgląd, przyciski – ustaw / jedź)");
        char hdr[160] = "konf.  ";
        int k = (int)strlen(hdr);
        for (int i = 0; i < r->n; i++) k += snprintf(hdr + k, sizeof hdr - k, "  q%d  ", i + 1);
        ui_text_mono(hdr, px, py, COL_MUTED);
        py += 18;
        for (int s = 0; s < A.nsols; s++) {
            Rectangle rr = {px, py, pw - 150, 20};
            if (s == A.solSel) DrawRectangleRec(rr, (Color){237, 233, 254, 255});
            if (ui_clicked(rr)) A.solSel = s;
            char line[200];
            int n = snprintf(line, sizeof line, "%-6s", A.sols[s].label);
            for (int i = 0; i < r->n; i++) n += snprintf(line + n, sizeof line - n, "%6.1f", to_disp(i, A.sols[s].q[i]));
            ui_text_mono(line, px, py + 2, A.sols[s].within ? COL_TEXT : COL_BAD);
            if (GuiButton((Rectangle){px + pw - 144, py, 66, 20}, "ustaw")) { memcpy(A.q, A.sols[s].q, sizeof A.q); A.playing = 0; }
            if (GuiButton((Rectangle){px + pw - 74, py, 66, 20}, "PTP")) plan_to_q(A.sols[s].q);
            py += 22;
        }
        ui_text_small("czerwone – poza ograniczeniami przegubów; R/L ramię, A/B łokieć, N/F nadgarstek", px, py + 2, COL_MUTED);
        py += 24;
        GuiCheckBox((Rectangle){px, py, 18, 18}, "pokaż podgląd wybranego rozwiązania (fioletowy)", &A.showGhost);
        py += 28;
    }
    sec("Metody");
    py += ui_text_wrap("Analityczna: roboty 6R z nadgarstkiem sferycznym (PUMA, KUKA, ABB, FANUC, Kawasaki RS, MELFA RV) – środek nadgarstka, "
                       "θ1/θ2/θ3 z geometrii, θ4–θ6 jako kąty Eulera ZYZ; do 8 rozwiązań. Numeryczna: tłumione najmniejsze kwadraty "
                       "Δq = Jᵀ(JJᵀ+λ²I)⁻¹e, λ rośnie w pobliżu osobliwości, przycinanie do ograniczeń przegubów.",
                       (Rectangle){px, py, pw, 200}, COL_MUTED, 1);
}

/* ------------------------------------------------------------------ zakładka Analiza */
static void tab_analysis(void) {
    Robot *r = &A.rob;
    FK f;
    robot_fk(r, A.q, &f, 0);
    sec("Manipulowalność (Yoshikawa)  w = √det(J Jᵀ)");
    double w = robot_manip(r, A.q), rel = w / A.wRef;
    MN J = robot_jacobian(r, A.q, &f);
    int mask[6];
    robot_mask(r, mask);
    MN Jm = masked_rows(&J, mask);
    MN Jt = mn_T(&Jm);
    MN G = Jm.r <= Jm.c ? mn_mul(&Jm, &Jt) : mn_mul(&Jt, &Jm);
    double vals[MN_MAX];
    MN V;
    mn_eig_sym(&G, vals, &V);
    char line[256];
    snprintf(line, sizeof line, "w = %.4e   (względnie %.2f × typowej)", w, rel);
    ui_text(line, px, py, rel < 0.05 ? COL_BAD : rel < 0.15 ? COL_WARN : COL_TEXT);
    py += 24;
    int n = snprintf(line, sizeof line, "wartości osobliwe σ:");
    for (int i = 0; i < G.r; i++) n += snprintf(line + n, sizeof line - n, " %.3g", sqrt(fmax(vals[i], 0)));
    double smin = sqrt(fmax(vals[G.r - 1], 0)), smax = sqrt(fmax(vals[0], 0));
    snprintf(line + n, sizeof line - n, "   κ = %s", smin > 1e-12 ? TextFormat("%.1f", smax / smin) : "∞");
    ui_text_small(line, px, py, COL_TEXT);
    py += 20;
    if (rel < 0.05) { ui_text_small("UWAGA: konfiguracja osobliwa lub bardzo bliska osobliwości – ruch liniowy może być niewykonalny!", px, py, COL_BAD); py += 20; }
    else if (rel < 0.15) { ui_text_small("Blisko osobliwości – duże prędkości przegubów przy ruchu kartezjańskim.", px, py, COL_WARN); py += 20; }
    /* pasek */
    float bw = pw - 10;
    DrawRectangle((int)px, (int)py, (int)bw, 8, (Color){229, 231, 235, 255});
    DrawRectangle((int)px, (int)py, (int)(bw * Clamp((float)rel / 1.5f, 0, 1)), 8, rel < 0.05 ? COL_BAD : rel < 0.15 ? COL_WARN : COL_GOOD);
    py += 16;
    GuiCheckBox((Rectangle){px, py, 18, 18}, "elipsoida manipulowalności (prędkości liniowe) w TCP", &A.showEllipsoid);
    py += 28;

    sec("Jakobian geometryczny J (6×n, układ świata)");
    const char *rows[6] = {"vx", "vy", "vz", "ωx", "ωy", "ωz"};
    for (int i = 0; i < 6; i++) {
        int k = snprintf(line, sizeof line, "%s%s ", rows[i], mask[i] ? " " : "*");
        for (int j = 0; j < r->n; j++) k += snprintf(line + k, sizeof line - k, "%8.4f", J.a[i][j]);
        ui_text_mono(line, px, py, mask[i] ? COL_TEXT : COL_MUTED);
        py += 17;
    }
    ui_text_small("* składowa nieużywana w zadaniu (maska robota)", px, py, COL_MUTED);
    py += 22;

    sec("Macierze przekształceń (translacja w mm)");
    char opts[256] = "";
    int k = 0;
    for (int i = 1; i <= r->n; i++) k += snprintf(opts + k, sizeof opts - k, "%sA%d", i > 1 ? ";" : "", i);
    k += snprintf(opts + k, sizeof opts - k, ";T0%d;TCP", r->n);
    int nopt = r->n + 2;
    if (A.matSel >= nopt) A.matSel = 0;
    GuiToggleGroup((Rectangle){px, py, (pw - 8) / nopt - 2, 24}, opts, &A.matSel);
    py += 32;
    M4 M;
    const char *what;
    if (A.matSel < r->n) { M = f.A[A.matSel + 1]; what = "przekształcenie członu  A_i = T_{i-1}⁻¹ · T_i"; }
    else if (A.matSel == r->n) { M = f.T[r->n]; what = "T_0n – ostatnia ramka (bez narzędzia)"; }
    else { M = f.tcp; what = "T_TCP = baza · A1 · … · An · narzędzie"; }
    ui_text_small(what, px, py, COL_MUTED);
    py += 18;
    mat_text(M, px, py, 1);
    py += 74;
    if (A.matSel < r->n) {
        ui_text_small("Pośrednie T_0i:", px, py, COL_MUTED);
        py += 18;
        mat_text(f.T[A.matSel + 1], px, py, 1);
        py += 74;
    }

    sec("Przestrzeń robocza (chmura punktów)");
    int sel = A.cloudN <= 3000 ? 0 : A.cloudN <= 6000 ? 1 : 2;
    GuiToggleGroup((Rectangle){px, py, 80, 24}, "3000;6000;12000", &sel);
    A.cloudN = sel == 0 ? 3000 : sel == 1 ? 6000 : 12000;
    if (btn(px + 256, py - 1, 150, "Generuj chmurę")) gen_cloud();
    GuiCheckBox((Rectangle){px + 416, py + 3, 18, 18}, "pokaż", &A.showCloud);
    py += 32;
    /* legenda skali */
    for (int i = 0; i < 200; i++) DrawRectangle((int)(px + i), (int)py, 1, 10, seq_color(i / 199.0f));
    ui_text_small("w niskie (osobliwość)", px, py + 12, COL_MUTED);
    ui_text_small("w wysokie", px + 200 - ui_text_small_w("w wysokie"), py + 12, COL_MUTED);
    ui_text_small("kolor = manipulowalność / typowa", px + 216, py, COL_MUTED);
    py += 34;
}

/* ------------------------------------------------------------------ zakładka Trajektoria */
typedef struct { int kind; int nj; } ChartCtx;
static double chart_get(void *ctx, int k, int s) {
    ChartCtx *c = (ChartCtx *)ctx;
    Sample *sm = &A.traj.s[k];
    if (c->kind == 3) return sm->v * 1000;
    double v = c->kind == 0 ? sm->q[s] : c->kind == 1 ? sm->qd[s] : sm->qdd[s];
    return to_disp(s, v);
}

static void draw_charts(float y, float hEach, int count) {
    static const char *names[MAXJ] = {"J1", "J2", "J3", "J4", "J5", "J6", "J7"};
    static const char *vname[1] = {"|v| TCP"};
    static const Color vcol[1] = {{0, 114, 178, 255}};
    static ChartCtx ctx[4];
    const char *titles[4] = {"Położenia q", "Prędkości dq/dt", "Przyspieszenia d²q/dt²", "Prędkość TCP"};
    const char *units[4] = {"°, mm", "°/s", "°/s²", "mm/s"};
    for (int c = 0; c < count; c++) {
        ctx[c].kind = c;
        ctx[c].nj = A.rob.n;
        Chart ch = {titles[c], units[c], c == 3 ? 1 : A.rob.n, A.traj.n, A.traj.n ? &A.traj.s[0].t : NULL, (int)sizeof(Sample),
                    chart_get, &ctx[c], c == 3 ? vname : names, c == 3 ? vcol : SERIES, A.traj.n ? A.playT : -1, NULL};
        ui_chart((Rectangle){px, y + c * (hEach + 6), pw, hEach}, &ch);
    }
}

static void tab_traj(void) {
    sec("Parametry ruchu");
    double sp = A.lim.speed, vl = A.lim.vLin * 1000, at = A.lim.accTime;
    label("prędkość [%]", px, py);
    if (ui_num((Rectangle){px + 92, py, 60, 24}, &sp, "%.0f", 5, 4000)) A.lim.speed = clampd(sp, 1, 100);
    label("LIN [mm/s]", px + 166, py);
    if (ui_num((Rectangle){px + 244, py, 66, 24}, &vl, "%.0f", 10, 4001)) A.lim.vLin = fmax(1, vl) / 1000;
    label("narastanie [s]", px + 322, py);
    if (ui_num((Rectangle){px + 418, py, 60, 24}, &at, "%.2f", 0.05, 4002)) A.lim.accTime = clampd(at, 0.02, 5);
    py += 32;
    sec("Planowanie (start = bieżąca konfiguracja)");
    if (btn(px, py, 168, "PTP → cel IK")) plan_ptp_pose(ik_target());
    if (btn(px + 176, py, 168, "LIN → cel IK")) plan_lin_to(ik_target());
    if (btn(px + 352, py, 168, "PTP → HOME")) plan_to_q(A.rob.qHome);
    py += 32;
    for (int k = 0; k < A.npts && k < 6; k++) {
        char t[64];
        snprintf(t, sizeof t, "PTP → %s", A.pts[k].name);
        if (btn(px + (k % 3) * 176, py + (k / 3) * 30, 84, t)) plan_to_q(A.pts[k].q);
        snprintf(t, sizeof t, "LIN → %s", A.pts[k].name);
        if (btn(px + (k % 3) * 176 + 88, py + (k / 3) * 30, 80, t)) plan_lin_to(robot_fk_tcp(&A.rob, A.pts[k].q));
    }
    py += A.npts > 3 ? 64 : 34;
    ui_text_small("cel IK ustawiasz w zakładce IK; punkty p1… w zakładce Program", px, py, COL_MUTED);
    py += 20;
    if (A.trajMsg[0]) { py += ui_text_wrap(A.trajMsg, (Rectangle){px, py, pw, 40}, A.traj.ok ? COL_TEXT : COL_BAD, 1) + 2; }
    GuiCheckBox((Rectangle){px, py, 18, 18}, "ścieżka TCP w widoku 3D", &A.showPath);
    if (btn(px + 352, py - 4, 168, "Eksport CSV…")) {
        char path[520] = "trajektoria.csv";
        if (A.traj.n < 2) status(1, "Najpierw zaplanuj ruch lub uruchom program");
        else if (plat_file_dialog(1, "Eksport trajektorii", "Tabela CSV (*.csv)|*.csv", "csv", path, sizeof path)) export_csv(path);
    }
    py += 28;
    float hEach = 150;
    draw_charts(py, hEach, 4);
    py += 4 * (hEach + 6);
}

/* ------------------------------------------------------------------ zakładka Program */
static void tab_program(void) {
    if (btn(px, py, 110, "Uruchom")) run_program();
    if (btn(px + 116, py, 80, A.playing ? "Pauza" : "Wznów")) A.playing = !A.playing && A.traj.n > 1;
    if (btn(px + 202, py, 80, "Otwórz…")) {
        char path[520] = "";
        if (plat_file_dialog(0, "Otwórz program", "Program robota (*.as;*.prg;*.txt)|*.as;*.prg;*.txt|Wszystkie pliki|*.*", NULL, path, sizeof path)) load_program(path);
    }
    if (btn(px + 288, py, 80, "Zapisz…")) {
        char path[520];
        snprintf(path, sizeof path, "%s", A.progPath[0] ? A.progPath : "program.as");
        if (plat_file_dialog(1, "Zapisz program", "Program robota (*.as;*.prg)|*.as;*.prg|Wszystkie pliki|*.*", "as", path, sizeof path)) {
            save_program(path);
            snprintf(A.progPath, sizeof A.progPath, "%s", path);
        }
    }
    if (btn(px + 374, py, 74, "Wzór AS")) ted_set(&A.ed, EX_AS);
    if (btn(px + 454, py, 74, "MELFA")) ted_set(&A.ed, EX_MELFA);
    py += 34;
    if (btn(px, py, 110, "Nowy")) ted_set(&A.ed, "");
    ui_text_small("Pendant dopisuje instrukcje pod bieżącą linią (podświetloną lub z kursorem).", px + 122, py + 5, COL_MUTED);
    py += 32;
    float edH = fmaxf(200, GetScreenHeight() * 0.34f);
    ted_draw(&A.ed, (Rectangle){px, py, pw, edH});
    py += edH + 6;
    if (A.pres) {
        char line[260];
        if (A.pres->nerr) {
            for (int i = 0; i < A.pres->nerr && i < 3; i++) {
                snprintf(line, sizeof line, "linia %d: %s", A.pres->err[i].line, A.pres->err[i].msg);
                ui_text_small(line, px, py, COL_BAD);
                py += 18;
            }
        } else {
            snprintf(line, sizeof line, "Czas cyklu: %.2f s   (%d próbek, krok %.0f ms)", A.pres->cycleTime, A.pres->traj.n, A.lim.dt * 1000);
            ui_text(line, px, py, COL_GOOD);
            py += 22;
            if (A.colOn && A.trajFromProgram && A.traj.n > 1) {
                ui_text_small(A.scanK >= 0 ? "Sprawdzam kolizje…" : A.scanText, px, py, A.scanK >= 0 ? COL_MUTED : A.nscan ? COL_BAD : COL_GOOD);
                py += 20;
            }
        }
    }
    sec("Sygnały");
    for (int row = 0; row < 2; row++) {
        ui_text_small(row ? "wejścia 1001–1008" : "wyjścia 1–8", px, py + 3, COL_MUTED);
        for (int n = 1; n <= 8; n++) {
            Rectangle r = {px + 130 + (n - 1) * 40, py, 34, 22};
            int on = row ? A.in[n] : 0;
            if (!row && A.pres && A.trajFromProgram)
                for (int k = 0; k < A.pres->nsig; k++) if (A.pres->sig[k].n == n && A.pres->sig[k].t <= A.playT + 1e-6) on = A.pres->sig[k].v;
            DrawRectangleRounded(r, 0.3f, 4, on ? (Color){34, 160, 84, 255} : row && ui_mouse_in(r) ? (Color){215, 220, 227, 255} : (Color){228, 231, 236, 255});
            char t[8];
            snprintf(t, sizeof t, "%d", n);
            ui_text_small(t, r.x + 13, r.y + 2, on ? WHITE : COL_TEXT);
            if (row && ui_clicked(r)) A.in[n] = !A.in[n];
        }
        py += 27;
    }
    sec("Punkty (pozy uczone)");
    ui_textfield((Rectangle){px, py, 90, 24}, A.ptName, sizeof A.ptName, 5000);
    if (btn(px + 96, py - 1, 160, "Ucz bieżącą pozę")) {
        if (!A.ptName[0]) snprintf(A.ptName, sizeof A.ptName, "p%d", A.npts + 1);
        int idx = -1;
        for (int k = 0; k < A.npts; k++) if (!_stricmp(A.pts[k].name, A.ptName)) idx = k;
        if (idx < 0 && A.npts < MAX_POINTS) { idx = A.npts++; snprintf(A.pts[idx].name, sizeof A.pts[idx].name, "%s", A.ptName); }
        if (idx >= 0) { memcpy(A.pts[idx].q, A.q, sizeof A.pts[idx].q); status(0, "Nauczono punkt %s", A.pts[idx].name); }
        snprintf(A.ptName, sizeof A.ptName, "p%d", A.npts + 1);
    }
    py += 30;
    for (int k = 0; k < A.npts; k++) {
        char line[200];
        int n = snprintf(line, sizeof line, "%-5s", A.pts[k].name);
        for (int i = 0; i < A.rob.n; i++) n += snprintf(line + n, sizeof line - n, A.rob.n > 6 ? "%6.0f" : "%7.1f", to_disp(i, A.pts[k].q[i]));
        ui_text_mono(line, px, py + 3, COL_TEXT);
        if (GuiButton((Rectangle){px + pw - 128, py, 40, 22}, "idź")) plan_to_q(A.pts[k].q);
        if (GuiButton((Rectangle){px + pw - 85, py, 40, 22}, "ucz")) memcpy(A.pts[k].q, A.q, sizeof A.pts[k].q);
        if (GuiButton((Rectangle){px + pw - 42, py, 40, 22}, "usuń")) {
            memmove(&A.pts[k], &A.pts[k + 1], sizeof(TeachPoint) * (A.npts - k - 1));
            A.npts--;
            break;
        }
        py += 25;
    }
    ui_text_small("wartości przegubów q1… [° / mm]; „idź” – ruch PTP, „ucz” – zapisz bieżącą pozę", px, py + 2, COL_MUTED);
    py += 24;
    if (A.pres && A.pres->nlog) {
        sec("Dziennik programu");
        for (int i = 0; i < A.pres->nlog && i < 12; i++) {
            char line[200];
            snprintf(line, sizeof line, "%6.2f s  [%d]  %s", A.pres->log[i].t, A.pres->log[i].line, A.pres->log[i].text);
            ui_text_small(line, px, py, COL_TEXT);
            py += 18;
        }
    }
    sec("Składnia");
    py += ui_text_wrap("Ruch: JMOVE/MOV p, LMOVE/MVS p, JAPPRO/LAPPRO p,d, MOV p,-d, JDEPART/LDEPART d, HOME\n"
                       "Łuk: C1MOVE pośredni + C2MOVE koniec, MVR p1,p2,p3\n"
                       "Cele: p, #[q1,…], J(q1,…), p+(x,y,z), SHIFT(p BY x,y,z), POINT p5 = p1+(0,50,0), HERE p\n"
                       "Prędkość: SPEED/OVRD %, LSPEED/SPD mm/s, ACCEL %; czekanie: TWAIT/DLY s\n"
                       "Chwytak: OPENI/HOPEN, CLOSEI/HCLOSE\n"
                       "Zmienne: x = 2*i + 1; + - * / MOD, = <> < > <= >=, AND OR NOT, ABS INT SQRT SIN COS\n"
                       "Warunki: IF w THEN … ELSE … END, IF w GOTO e, WHILE w DO … END\n"
                       "Pętle: REPEAT n … END, FOR i = a TO b STEP s … NEXT; podprogramy: CALL *E … HALT, *E … RETURN\n"
                       "Sygnały: SIGNAL n / -n, M_OUT(n)=1, SWAIT 1001, SIG(1001), M_IN(1); PRINT \"tekst\", x",
                       (Rectangle){px, py, pw, 300}, COL_MUTED, 1);
}

/* ------------------------------------------------------------------ zakładka Połączenie */
static void tab_serial(void) {
    sec("Port szeregowy (ESP32 / sterownik serw)");
    if (btn(px, py, 110, "Odśwież porty")) A.nports = serial_list(A.ports, 32);
    char list[1024] = "";
    int k = 0;
    for (int i = 0; i < A.nports; i++) k += snprintf(list + k, sizeof list - k, "%s%s", i ? ";" : "", A.ports[i]);
    if (!A.nports) snprintf(list, sizeof list, "(brak portów)");
    if (A.portSel >= (A.nports ? A.nports : 1)) A.portSel = 0;
    GuiComboBox((Rectangle){px + 118, py, 150, 26}, list, &A.portSel);
    GuiComboBox((Rectangle){px + 276, py, 140, 26}, "9600;57600;115200;230400;500000;1000000", &A.baudSel);
    if (!serial_is_open()) {
        if (btn(px + 424, py, 100, "Połącz") && A.nports) {
            if (serial_open(A.ports[A.portSel], BAUDS[A.baudSel])) status(0, "Połączono z %s (%d bd)", A.ports[A.portSel], BAUDS[A.baudSel]);
            else status(2, "Nie można otworzyć %s", A.ports[A.portSel]);
        }
    } else if (btn(px + 424, py, 100, "Rozłącz")) { serial_close(); status(0, "Rozłączono"); }
    py += 34;
    ui_text_small(serial_is_open() ? "● połączono" : "○ rozłączono", px, py, serial_is_open() ? COL_GOOD : COL_MUTED);
    py += 22;
    sec("Format ramki");
    GuiToggleGroup((Rectangle){px, py, 170, 24}, "J kąty [°];S kroki serw STS;JSON", &A.fmtSel);
    py += 32;
    const char *desc[3] = {"\"J q1 q2 … qn G<0–1>\\n\" – kąty w stopniach (przeguby P w mm), chwytak 0–1",
                           "\"S s1 s2 … sn G<0–100>\\n\" – kroki serw FeeTech STS 0–4095 (2048 = 0°)",
                           "{\"q\":[…],\"g\":…}\\n – JSON"};
    ui_text_small(desc[A.fmtSel], px, py, COL_MUTED);
    py += 22;
    ui_text_small("odwróć kierunek osi:", px, py + 2, COL_TEXT);
    for (int i = 0; i < A.rob.n; i++) {
        char t[8];
        snprintf(t, sizeof t, "J%d", i + 1);
        GuiCheckBox((Rectangle){px + 140 + i * 54, py, 18, 18}, t, &A.invert[i]);
    }
    py += 30;
    GuiCheckBox((Rectangle){px, py, 18, 18}, "wysyłaj na żywo (JOG, gizmo, odtwarzanie)", &A.live);
    ui_text_small("Hz", px + 470, py + 1, COL_MUTED);
    double hz = A.rateHz;
    if (ui_num((Rectangle){px + 400, py - 3, 64, 24}, &hz, "%.0f", 5, 6000)) A.rateHz = (float)clampd(hz, 1, 100);
    py += 30;
    if (btn(px, py, 160, "Wyślij teraz")) {
        format_frame(A.lastFrame, sizeof A.lastFrame);
        if (serial_write(A.lastFrame, (int)strlen(A.lastFrame)) < 0) status(2, "Port nie jest otwarty");
    }
    py += 34;
    char prev[256];
    format_frame(prev, sizeof prev);
    ui_text_small("bieżąca ramka:", px, py, COL_MUTED);
    py += 18;
    ui_text_mono(prev, px, py, COL_TEXT);
    py += 24;
    sec("Odebrane");
    Rectangle lr = {px, py, pw, 200};
    DrawRectangleRec(lr, WHITE);
    DrawRectangleLinesEx(lr, 1, COL_BORDER);
    /* ostatnie linie */
    const char *lines[12];
    int nl = 0;
    const char *p = A.rxLog + strlen(A.rxLog);
    while (p > A.rxLog && nl < 11) {
        p--;
        if (p > A.rxLog && p[-1] == '\n') lines[nl++] = p;
    }
    if (p == A.rxLog && A.rxLog[0] && nl < 11) lines[nl++] = A.rxLog;
    for (int i = nl - 1, row = 0; i >= 0; i--, row++) {
        char l[200];
        int len = 0;
        while (lines[i][len] && lines[i][len] != '\n' && len < 199) { l[len] = lines[i][len]; len++; }
        l[len] = 0;
        ui_text_mono(l, px + 6, py + 6 + row * 17, COL_TEXT);
    }
    py += 210;
    py += ui_text_wrap("Szkic dla ESP32: odczytaj linię z Serial, rozdziel liczby po spacjach, dla formatu S wyślij pozycje do serw "
                       "przez bibliotekę SCServo (SyncWritePosEx). Ustaw tę samą prędkość transmisji.",
                       (Rectangle){px, py, pw, 80}, COL_MUTED, 1);
}

/* ------------------------------------------------------------------ układ okna */
static void draw_panel(void) {
    float x0 = GetScreenWidth() - PANEL_W, y0 = TOP_H, h = GetScreenHeight() - TOP_H - STATUS_H;
    DrawRectangle((int)x0, (int)y0, PANEL_W, (int)h, COL_PANEL);
    DrawLine((int)x0, (int)y0, (int)x0, (int)(y0 + h), COL_BORDER);
    /* zakładki */
    float tx = x0 + 8;
    for (int t = 0; t < TAB_COUNT; t++) {
        float w = ui_text_small_w(TAB_NAMES[t]) + 18;
        Rectangle r = {tx, y0 + 6, w, 28};
        int act = A.tab == t;
        DrawRectangleRec(r, act ? WHITE : (ui_mouse_in(r) ? (Color){233, 236, 240, 255} : COL_PANEL));
        if (act) DrawRectangle((int)r.x, (int)(r.y + r.height - 3), (int)r.width, 3, COL_ACCENT);
        ui_text_small(TAB_NAMES[t], r.x + 9, r.y + 6, act ? COL_ACCENT : COL_TEXT);
        if (ui_clicked(r)) A.tab = t;
        tx += w + 2;
    }
    float cy = y0 + 40;
    DrawLine((int)x0, (int)cy, (int)(x0 + PANEL_W), (int)cy, COL_BORDER);
    Rectangle content = {x0 + 1, cy + 1, PANEL_W - 2, h - 41};
    float visH = content.height;
    int scrollable = A.panelContentH > visH;
    g_wheelFields = !scrollable;
    float *sc = &A.panelScroll[A.tab];
    if (scrollable && ui_mouse_in(content)) *sc -= GetMouseWheelMove() * 60;
    float maxS = fmaxf(0, A.panelContentH - visH + 20);
    *sc = Clamp(*sc, 0, maxS);
    if (!scrollable) *sc = 0;
    int outside = !CheckCollisionPointRec(GetMousePosition(), content) || A.libOpen;
    if (outside) { GuiLock(); g_uiBlocked = 1; }
    BeginScissorMode((int)content.x, (int)content.y, (int)content.width, (int)content.height);
    px = x0 + 14; pw = PANEL_W - 34; py = cy + 8 - *sc;
    float start = py;
    switch (A.tab) {
    case TAB_ROBOT: tab_robot(); break;
    case TAB_JOG: tab_jog(); break;
    case TAB_IK: tab_ik(); break;
    case TAB_ANALYSIS: tab_analysis(); break;
    case TAB_TRAJ: tab_traj(); break;
    case TAB_PROG: tab_program(); break;
    case TAB_CELL: tab_cell(); break;
    case TAB_SERIAL: tab_serial(); break;
    }
    A.panelContentH = py - start + 10;
    EndScissorMode();
    if (outside) { g_uiBlocked = A.libOpen; if (!A.libOpen) GuiUnlock(); }
    if (scrollable) {
        float bh = visH * visH / A.panelContentH, by = content.y + (*sc / fmaxf(1, maxS)) * (visH - bh);
        DrawRectangleRounded((Rectangle){x0 + PANEL_W - 8, by, 5, bh}, 1, 4, (Color){170, 176, 186, 200});
    }
}

/* logo Koła Naukowego SafeIDEA (zasób w .exe) */
static Texture2D g_logo;
static void logo_load(void) {
    int n;
    const void *d = plat_resource("LOGO", &n);
    if (!d) return;
    Image im = LoadImageFromMemory(".png", (const unsigned char *)d, n);
    g_logo = LoadTextureFromImage(im);
    UnloadImage(im);
    GenTextureMipmaps(&g_logo);
    SetTextureFilter(g_logo, TEXTURE_FILTER_TRILINEAR);
}
static void draw_logo(float left) { /* prawy koniec paska, jeśli się mieści */
    if (!g_logo.id) return;
    float h = 36, w = h * g_logo.width / g_logo.height;
    Rectangle b = {GetScreenWidth() - w - 28, 0, w + 28, TOP_H};
    if (b.x < left + 12) return;
    DrawRectangleRec(b, (Color){66, 4, 4, 255});
    DrawTexturePro(g_logo, (Rectangle){0, 0, (float)g_logo.width, (float)g_logo.height}, (Rectangle){b.x + 14, (TOP_H - h) / 2, w, h}, (Vector2){0}, 0, WHITE);
}

static void draw_top(void) {
    int W = GetScreenWidth();
    DrawRectangle(0, 0, W, TOP_H, (Color){30, 41, 59, 255});
    ui_text("Symulator kinematyki ramienia", 14, 12, (Color){241, 245, 249, 255});
    float x = 290;
    char cur[140];
    snprintf(cur, sizeof cur, "Model: %s  ▾", A.rob.name);
    float w = fmaxf(260, ui_text_small_w(cur) + 24);
    Rectangle mb = {x, 8, w, 28};
    DrawRectangleRounded(mb, 0.2f, 4, ui_mouse_in(mb) || A.libOpen ? (Color){71, 85, 105, 255} : (Color){51, 65, 85, 255});
    ui_text_small(cur, x + 10, 14, WHITE);
    if (ui_clicked(mb)) { A.libOpen = !A.libOpen; A.libReveal = 1; A.libFilter[0] = 0; A.libScroll = 0; }
    x += w + 8;
    if (GuiButton((Rectangle){x, 8, 120, 28}, "Otwórz model…")) {
        char path[520] = "";
        if (plat_file_dialog(0, "Otwórz model robota", "Model robota lub URDF (*.robot;*.urdf)|*.robot;*.urdf", NULL, path, sizeof path)) {
            Robot *tmp = (Robot *)malloc(sizeof(Robot));
            char err[200];
            size_t L = strlen(path);
            int ok = (L > 5 && !_stricmp(path + L - 5, ".urdf")) ? urdf_import(path, tmp, err, sizeof err) : robot_load(path, tmp, err, sizeof err);
            if (ok) set_robot(tmp); else status(2, "Błąd: %s", err);
            free(tmp);
        }
    }
    x += 128;
    /* przełączniki widoku */
    struct { const char *t; bool *v; } tg[] = {{"Siatki", &A.showMeshes}, {"Szkielet", &A.showSkel}, {"Układy", &A.showFrames},
                                               {"Osie", &A.showAxes}, {"Gizmo", &A.showGizmo}, {"Ścieżka", &A.showPath}};
    for (int i = 0; i < 6; i++) {
        float tw = ui_text_small_w(tg[i].t) + 18;
        GuiToggle((Rectangle){x, 8, tw, 28}, tg[i].t, tg[i].v);
        x += tw + 4;
    }
    x += 6;
    if (GuiButton((Rectangle){x, 8, 64, 28}, "Dopasuj")) fit_view();
    x += 68;
    if (GuiButton((Rectangle){x, 8, 44, 28}, "Góra")) { A.pitch = 1.55f; A.yaw = -PI / 2; }
    x += 48;
    if (GuiButton((Rectangle){x, 8, 44, 28}, "Przód")) { A.pitch = 0.05f; A.yaw = 0; }
    x += 48;
    if (GuiButton((Rectangle){x, 8, 36, 28}, "Bok")) { A.pitch = 0.05f; A.yaw = -PI / 2; }
    x += 46;
    Rectangle pb = {x, 8, 76, 28};
    DrawRectangleRounded(pb, 0.2f, 4, A.estop ? (Color){185, 28, 28, 255} : A.pendOpen ? COL_ACCENT : (Color){71, 85, 105, 255});
    ui_text_small(A.estop ? "E-STOP" : "Pendant", x + (76 - ui_text_small_w(A.estop ? "E-STOP" : "Pendant")) / 2, 14, WHITE);
    if (ui_clicked(pb)) A.pendOpen = !A.pendOpen;
    draw_logo(x + 76);
}

/* czy nazwa lub producent zawiera wpisany filtr (bez rozróżniania wielkości liter ASCII) */
static int lib_match(const Robot *r) {
    int l = (int)strlen(A.libFilter);
    const char *t[3] = {r->name, r->manufacturer, r->group};
    if (!l) return 1;
    for (int k = 0; k < 3; k++)
        for (const char *p = t[k]; *p; p++) if (!_strnicmp(p, A.libFilter, (size_t)l)) return 1;
    return 0;
}

/* grupa „Producent – seria”: długość części przed pierwszym „ – ” (0 w *sub = brak serii) */
static int group_head(const char *g, const char **sub) {
    const char *d = strstr(g, " – ");
    *sub = d ? d + strlen(" – ") : NULL;
    return d ? (int)(d - g) : (int)strlen(g);
}
static int same_head(int a, int b) {
    const char *t;
    int n = group_head(A.lib[a].group, &t), m = group_head(A.lib[b].group, &t);
    return n == m && !strncmp(A.lib[a].group, A.lib[b].group, (size_t)n);
}

static void lib_arrow(float x, float y, int open, Color c) {
    if (open) DrawTriangle((Vector2){x - 4, y - 2}, (Vector2){x, y + 3}, (Vector2){x + 4, y - 2}, c);
    else DrawTriangle((Vector2){x - 2, y - 4}, (Vector2){x - 2, y + 4}, (Vector2){x + 3, y}, c);
}

/* lista modeli: drzewo producent > seria > model; przy wyszukiwaniu wszystko rozwinięte */
static void draw_lib_popup(void) {
    if (!A.libOpen) return;
    enum { ROW_TOP, ROW_SUB, ROW_MODEL };
    static struct { int type, i, count, open; } row[3 * MAX_LIB];
    const float SB = 34, HT = 30, HS = 26, HM = 24; /* pole wyszukiwania, wysokości wierszy */
    float x = 290, y = TOP_H, w = 460, maxH = GetScreenHeight() - TOP_H - 40;
    int fl = (int)strlen(A.libFilter);
    for (int c; (c = GetCharPressed()) > 0;)
        if (c >= 32 && c < 127 && fl < (int)sizeof A.libFilter - 1) { A.libFilter[fl++] = (char)c; A.libFilter[fl] = 0; A.libScroll = 0; }
    if (fl && (IsKeyPressed(KEY_BACKSPACE) || IsKeyPressedRepeat(KEY_BACKSPACE))) { A.libFilter[--fl] = 0; A.libScroll = 0; }

    int cur = -1;
    for (int i = 0; i < A.nlib && cur < 0; i++) if (!strcmp(A.lib[i].path, A.rob.path)) cur = i;
    if (A.libReveal) { memset(A.libTop, 0, sizeof A.libTop); memset(A.libSub, 0, sizeof A.libSub); }

    /* wiersze */
    int nr = 0, shown = 0, first = -1;
    float content = 0, curY = -1;
    for (int t = 0; t < A.nlib;) {
        int te = t, tc = 0;
        while (te < A.nlib && same_head(t, te)) tc += lib_match(&A.lib[te++]);
        if (A.libReveal && ((cur >= t && cur < te) || te - t == 1)) A.libTop[t] = 1;
        int solo = te - t == 1 && !strcmp(A.lib[t].group, A.lib[t].name); /* model bez grupy: sam wiersz */
        int topOpen = fl || solo || A.libTop[t];
        if (tc && !solo) { row[nr].type = ROW_TOP; row[nr].i = t; row[nr].count = tc; row[nr++].open = topOpen; content += HT; }
        for (int g = t; g < te;) {
            int ge = g, gc = 0;
            const char *sub;
            while (ge < te && !strcmp(A.lib[g].group, A.lib[ge].group)) gc += lib_match(&A.lib[ge++]);
            group_head(A.lib[g].group, &sub);
            if (A.libReveal && cur >= g && cur < ge) A.libSub[g] = 1;
            int subOpen = !sub || fl || A.libSub[g];
            if (gc && topOpen && sub) { row[nr].type = ROW_SUB; row[nr].i = g; row[nr].count = gc; row[nr++].open = subOpen; content += HS; }
            for (int i = g; i < ge; i++) {
                if (!lib_match(&A.lib[i])) continue;
                if (!shown++) first = i;
                if (!topOpen || !subOpen) continue;
                if (i == cur) curY = content;
                row[nr].type = ROW_MODEL; row[nr].i = i; row[nr].count = solo ? 2 : sub ? 1 : 0; row[nr++].open = 0;
                content += HM;
            }
            g = ge;
        }
        t = te;
    }
    float h = fminf(maxH, fmaxf(content, HM) + 8 + SB);
    Rectangle box = {x, y, w, h}, list = {x, y + SB, w, h - SB};
    Vector2 m = GetMousePosition();
    g_uiBlocked = 0;
    if (A.libReveal && curY >= 0) A.libScroll = curY - list.height / 2;
    A.libReveal = 0;
    if (CheckCollisionPointRec(m, box)) A.libScroll -= GetMouseWheelMove() * 48;
    float maxS = fmaxf(0, content + 8 - list.height);
    A.libScroll = Clamp(A.libScroll, 0, maxS);
    DrawRectangleRec((Rectangle){x + 3, y + 3, w, h}, (Color){0, 0, 0, 40});
    DrawRectangleRec(box, WHITE);
    DrawRectangleLinesEx(box, 1, COL_BORDER);
    char ft[160];
    snprintf(ft, sizeof ft, fl ? "Szukaj: %s|" : "Szukaj: wpisz nazwę, producenta lub serię…", A.libFilter);
    ui_text_small(ft, x + 10, y + 9, fl ? COL_TEXT : COL_MUTED);
    if (fl) snprintf(ft, sizeof ft, "%d / %d", shown, A.nlib); else snprintf(ft, sizeof ft, "modeli: %d", A.nlib);
    ui_text_small(ft, x + w - 12 - ui_text_small_w(ft), y + 9, COL_MUTED);
    DrawLine((int)x, (int)(y + SB), (int)(x + w), (int)(y + SB), COL_BORDER);
    BeginScissorMode((int)list.x, (int)list.y, (int)list.width, (int)list.height - 1);
    float yy = list.y + 4 - A.libScroll;
    int picked = -1, click = IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(m, list);
    for (int k = 0; k < nr; k++) {
        int type = row[k].type, i = row[k].i;
        const Robot *b = &A.lib[i];
        const char *sub;
        int hl = group_head(b->group, &sub);
        float rh = type == ROW_TOP ? HT : type == ROW_SUB ? HS : HM;
        Rectangle r = {x + 2, yy, w - 4, rh};
        int hov = CheckCollisionPointRec(m, r) && CheckCollisionPointRec(m, list);
        char t[200];
        if (type == ROW_TOP) DrawRectangleRec((Rectangle){r.x, r.y + 1, r.width, rh - 2}, hov ? (Color){219, 234, 254, 255} : (Color){241, 245, 249, 255});
        else if (type == ROW_MODEL && i == cur) DrawRectangleRec(r, (Color){219, 234, 254, 255});
        else if (hov) DrawRectangleRec(r, (Color){239, 246, 255, 255});
        if (type == ROW_MODEL) {
            float ix = x + (row[k].count == 2 ? 28 : row[k].count ? 56 : 34);
            snprintf(t, sizeof t, "%s%s", b->name, b->approximate ? "  (≈)" : "");
            ui_text_small(t, ix, yy + 3, i == cur ? COL_ACCENT : COL_TEXT);
            /* producent tylko tam, gdzie nie wynika z nazwy grupy */
            if (b->manufacturer[0] && strncmp(b->group, b->manufacturer, strlen(b->manufacturer)))
                ui_text_small(b->manufacturer, x + w - 18 - ui_text_small_w(b->manufacturer), yy + 3, COL_MUTED);
            if (hov && click) picked = i;
        } else {
            float ix = x + (type == ROW_TOP ? 16 : 38);
            lib_arrow(ix, yy + rh / 2, row[k].open, COL_MUTED);
            if (type == ROW_TOP) snprintf(t, sizeof t, "%.*s", hl, b->group); else snprintf(t, sizeof t, "%s", sub);
            ui_text_small(t, ix + 12, yy + rh / 2 - 9, type == ROW_TOP ? COL_ACCENT : COL_TEXT);
            snprintf(t, sizeof t, "%d", row[k].count);
            ui_text_small(t, x + w - 18 - ui_text_small_w(t), yy + rh / 2 - 9, COL_MUTED);
            if (hov && click && !fl) { unsigned char *e = type == ROW_TOP ? A.libTop : A.libSub; e[i] = !e[i]; }
        }
        yy += rh;
    }
    EndScissorMode();
    if (maxS > 0) {
        float bh = fmaxf(24, list.height * list.height / (content + 8));
        DrawRectangleRounded((Rectangle){x + w - 7, list.y + 2 + (list.height - bh - 4) * A.libScroll / maxS, 5, bh}, 1, 4, (Color){148, 163, 184, 200});
    }
    if (fl && IsKeyPressed(KEY_ENTER) && first >= 0) picked = first;
    if (picked >= 0) { A.libSel = picked; set_robot(&A.lib[picked]); A.libOpen = 0; }
    else if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !CheckCollisionPointRec(m, box) &&
             !CheckCollisionPointRec(m, (Rectangle){290, 8, 400, 28}))
        A.libOpen = 0;
    if (IsKeyPressed(KEY_ESCAPE)) A.libOpen = 0;
}

static void draw_status(void) {
    int W = GetScreenWidth(), H = GetScreenHeight();
    float y = H - STATUS_H;
    DrawRectangle(0, (int)y, W, STATUS_H, (Color){241, 243, 246, 255});
    DrawLine(0, (int)y, W, (int)y, COL_BORDER);
    M4 T = robot_fk_tcp(&A.rob, A.q);
    V3 p = m4_pos(T), e = r_to_rpy(m4_rot(T));
    double w = robot_manip(&A.rob, A.q), rel = w / A.wRef;
    char s[256];
    snprintf(s, sizeof s, "TCP  x %.1f  y %.1f  z %.1f mm   R %.1f  P %.1f  Y %.1f °", p.x * 1000, p.y * 1000, p.z * 1000, e.x / DEG, e.y / DEG, e.z / DEG);
    ui_text_small(s, 10, y + 6, COL_TEXT);
    snprintf(s, sizeof s, "w = %.3g (%.2f×)%s", w, rel, rel < 0.05 ? "  OSOBLIWOŚĆ!" : rel < 0.15 ? "  blisko osobliwości" : "");
    ui_text_small(s, 470, y + 6, rel < 0.05 ? COL_BAD : rel < 0.15 ? COL_WARN : COL_TEXT);
    if (A.status[0] && GetTime() - A.statusT < 12) {
        Color c = A.statusKind == 2 ? COL_BAD : A.statusKind == 1 ? COL_WARN : COL_GOOD;
        float sw = ui_text_small_w(A.status);
        ui_text_small(A.status, fmaxf(700, W - sw - 70), y + 6, c);
    }
    char fps[16];
    snprintf(fps, sizeof fps, "%d FPS", GetFPS());
    ui_text_small(fps, W - 54, y + 6, COL_MUTED);
}

static void draw_playbar(void) {
    if (A.traj.n < 2) return;
    Rectangle v = A.view;
    Rectangle bar = {v.x + 12, v.y + v.height - 46, v.width - 24, 36};
    DrawRectangleRounded(bar, 0.25f, 6, (Color){255, 255, 255, 225});
    DrawRectangleRoundedLinesEx(bar, 0.25f, 6, 1, COL_BORDER);
    if (GuiButton((Rectangle){bar.x + 6, bar.y + 5, 74, 26}, A.playing ? "Pauza" : "Odtwórz")) {
        if (!A.playing && A.playT >= traj_duration(&A.traj)) A.playT = 0;
        A.playing = !A.playing;
    }
    if (GuiButton((Rectangle){bar.x + 84, bar.y + 5, 40, 26}, "|<")) { A.playT = 0; A.playing = 0; A.scrub = 1; }
    float T = (float)traj_duration(&A.traj), t = (float)A.playT, old = t;
    GuiSliderBar((Rectangle){bar.x + 132, bar.y + 10, bar.width - 400, 16}, NULL, NULL, &t, 0, fmaxf(T, 1e-3f));
    if (t != old) { A.playT = t; A.playing = 0; A.scrub = 1; }
    for (int i = 0; i < A.nscan; i++) /* chwile kolizji */
        DrawRectangle((int)(bar.x + 132 + (bar.width - 400) * A.scanT[i] / fmaxf(T, 1e-3f)), (int)bar.y + 28, 2, 5, COL_BAD);
    char tl[64];
    snprintf(tl, sizeof tl, "%.2f / %.2f s", A.playT, T);
    ui_text_small(tl, bar.x + bar.width - 262, bar.y + 10, COL_TEXT);
    static int spd = 1;
    GuiToggleGroup((Rectangle){bar.x + bar.width - 168, bar.y + 5, 38, 26}, "¼×;1×;2×;4×", &spd);
    A.playSpeed = spd == 0 ? 0.25f : spd == 1 ? 1 : spd == 2 ? 2 : 4;
}

/* ------------------------------------------------------------------ pętla główna */
static void handle_view_input(void) {
    Vector2 m = GetMousePosition();
    int inView = CheckCollisionPointRec(m, A.view) && !A.libOpen && !over_pendant();
    gizmo_input(inView);
    static int dragging = 0, panning = 0;
    if (inView && !A.gizDrag && A.gizHover < 0 && (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) || IsMouseButtonPressed(MOUSE_BUTTON_RIGHT))) {
        if (m.y < A.view.y + A.view.height - 50 || A.traj.n < 2) dragging = 1;
    }
    if (inView && IsMouseButtonPressed(MOUSE_BUTTON_MIDDLE)) panning = 1;
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT) && !IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) dragging = 0;
    if (!IsMouseButtonDown(MOUSE_BUTTON_MIDDLE)) panning = 0;
    Vector2 d = GetMouseDelta();
    int shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    if ((dragging && !shift && !A.gizDrag)) {
        A.yaw -= d.x * 0.008f;
        A.pitch = Clamp(A.pitch + d.y * 0.008f, -1.55f, 1.55f);
    }
    if (panning || (dragging && shift)) {
        Matrix v = MatrixLookAt(A.cam.position, A.cam.target, A.cam.up);
        Vector3 right = {v.m0, v.m4, v.m8}, up = {v.m1, v.m5, v.m9};
        float k = A.dist * 0.0016f;
        A.target = Vector3Add(A.target, Vector3Add(Vector3Scale(right, -d.x * k), Vector3Scale(up, d.y * k)));
    }
    if (inView) {
        float wh = GetMouseWheelMove();
        if (wh != 0) A.dist = Clamp(A.dist * powf(0.88f, wh), 0.05f, 50);
    }
    if (!ui_editing() && !A.ed.focused && !A.libOpen) {
        if (IsKeyPressed(KEY_F)) fit_view();
        if (IsKeyPressed(KEY_P)) A.pendOpen = !A.pendOpen;
        if (IsKeyPressed(KEY_SPACE) && A.traj.n > 1) A.playing = !A.playing;
    }
}

/* Opcje wiersza poleceń (do automatycznych zrzutów ekranu / prezentacji):
 *   --model <fragment ścieżki>  --tab <0-7>  --run (wykonaj program)  --at <t [s]>  --ik  --cloud
 *   --pendant  --demo (stanowisko paletyzacji)  --cell <plik.cela>
 *   --view <yaw> <pitch> [°]  --lib <filtr> (otwarta lista modeli)  --shot <plik.png> (zapis w katalogu bieżącym) */
int main(int argc, char **argv) {
    const char *optModel = NULL, *optShot = NULL, *optLib = NULL, *optCell = NULL;
    int optTab = -1, optRun = 0, optIk = 0, optCloud = 0, optPend = 0, optDemo = 0, frame = 0;
    double optAt = -1;
    float optYaw = 1e9f, optPitch = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--model") && i + 1 < argc) optModel = argv[++i];
        else if (!strcmp(argv[i], "--tab") && i + 1 < argc) optTab = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--shot") && i + 1 < argc) optShot = argv[++i];
        else if (!strcmp(argv[i], "--lib") && i + 1 < argc) optLib = argv[++i];
        else if (!strcmp(argv[i], "--at") && i + 1 < argc) optAt = atof(argv[++i]);
        else if (!strcmp(argv[i], "--run")) optRun = 1;
        else if (!strcmp(argv[i], "--ik")) optIk = 1;
        else if (!strcmp(argv[i], "--pendant")) optPend = 1;
        else if (!strcmp(argv[i], "--demo")) optDemo = 1;
        else if (!strcmp(argv[i], "--cell") && i + 1 < argc) optCell = argv[++i];
        else if (!strcmp(argv[i], "--cloud")) optCloud = 1;
        else if (!strcmp(argv[i], "--view") && i + 2 < argc) { optYaw = (float)atof(argv[++i]); optPitch = (float)atof(argv[++i]); }
    }
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT | FLAG_VSYNC_HINT);
    InitWindow(1600, 940, "Symulator kinematyki ramienia");
    SetWindowMinSize(1150, 720);
    SetExitKey(KEY_NULL);
    SetTargetFPS(60);
    ui_load_fonts();
    GuiSetFont(g_fontSmall);
    GuiSetStyle(DEFAULT, TEXT_SIZE, 15);
    GuiSetStyle(DEFAULT, TEXT_SPACING, 0);
    GuiSetStyle(DEFAULT, BORDER_COLOR_NORMAL, 0xb4bcc8ff);
    GuiSetStyle(DEFAULT, BASE_COLOR_NORMAL, 0xf3f4f6ff);
    GuiSetStyle(DEFAULT, TEXT_COLOR_NORMAL, 0x212529ff);
    GuiSetStyle(DEFAULT, BORDER_COLOR_FOCUSED, 0x2563ebff);
    GuiSetStyle(DEFAULT, BASE_COLOR_FOCUSED, 0xe0ebfdff);
    GuiSetStyle(DEFAULT, TEXT_COLOR_FOCUSED, 0x1e40afff);
    GuiSetStyle(DEFAULT, BORDER_COLOR_PRESSED, 0x1d4ed8ff);
    GuiSetStyle(DEFAULT, BASE_COLOR_PRESSED, 0xbfdbfeff);
    GuiSetStyle(DEFAULT, TEXT_COLOR_PRESSED, 0x1e3a8aff);
    GuiSetStyle(SLIDER, BASE_COLOR_PRESSED, 0x2563ebff);
    GuiSetStyle(SLIDER, BORDER_COLOR_PRESSED, 0x1d4ed8ff);
    render_init();

    memset(&A, 0, sizeof A);
    A.showMeshes = A.showGizmo = A.showPath = A.showGhost = true;
    A.tab = TAB_JOG;
    A.jogStep = 1;
    A.cloudN = 6000;
    A.lim = default_limits();
    A.rateHz = 20;
    A.baudSel = 2;
    A.ikMethod = 0;
    A.solSel = -1;
    cell_init(&A.cell);
    A.objSel = -1;
    A.scanK = -1;
    A.playDir = 1;
    A.servo = 1;
    A.colOn = true;
    A.copt = (ColOpts){1, 1, 0};
    A.pendSpeed = 4;
    A.pendPos = (Vector2){12, TOP_H + 34};
    A.view = (Rectangle){0, TOP_H, 1600 - PANEL_W, 940 - TOP_H - STATUS_H};
    snprintf(A.ptName, sizeof A.ptName, "p4");
    ted_init(&A.ed, EX_AS);
    logo_load();
    load_library();
    if (A.nlib) set_robot(&A.lib[0]);
    else {
        /* awaryjnie: wbudowany PUMA 560 */
        Robot r;
        robot_defaults(&r);
        snprintf(r.name, sizeof r.name, "PUMA 560 (wbudowany)");
        double d[6] = {0.67183, 0, 0.15005, 0.4318, 0, 0}, a[6] = {0, 0.4318, 0.0203, 0, 0, 0}, al[6] = {90, 0, -90, 90, -90, 0};
        r.n = 6;
        for (int i = 0; i < 6; i++) { r.dh[i].d = d[i]; r.dh[i].a = a[i]; r.dh[i].alpha = al[i] * DEG; r.dh[i].qlim[0] = -PI_D; r.dh[i].qlim[1] = PI_D; }
        set_robot(&r);
        status(2, "Nie znaleziono katalogu models/ obok programu – wczytano model wbudowany");
    }
    A.nports = serial_list(A.ports, 32);
    if (optModel)
        for (int i = 0; i < A.nlib; i++)
            if (strstr(A.lib[i].path, optModel)) { set_robot(&A.lib[i]); break; }
    if (optTab >= 0 && optTab < TAB_COUNT) A.tab = optTab;
    if (optYaw < 1e8f) { A.yaw = optYaw * DEG2RAD; A.pitch = optPitch * DEG2RAD; fit_dist(); }
    if (optCloud) gen_cloud();
    if (optLib) { A.libOpen = A.libReveal = 1; snprintf(A.libFilter, sizeof A.libFilter, "%s", optLib); }
    if (optIk) {
        double qq[MAXJ];
        memcpy(qq, A.q, sizeof qq);
        for (int i = 0; i < A.rob.n; i++) A.q[i] = clampd(A.q[i] + 0.3, A.rob.L[i].qlim[0], A.rob.L[i].qlim[1]);
        ik_target_from_current();
        memcpy(A.q, qq, sizeof qq);
        solve_all_ik();
        A.solSel = A.nsols > 1 ? 1 : 0;
    }
    A.pendOpen = optPend;
    if (optCell) cell_open(optCell);
    if (optDemo) run_demo();
    if (optTab >= 0 && optTab < TAB_COUNT) A.tab = optTab;
    if (optRun || optDemo) {
        if (!optDemo) run_program();
        if (optAt >= 0) { A.playing = 0; A.playT = optAt; A.scrub = 1; }
    }

    while (!WindowShouldClose()) {
        int W = GetScreenWidth(), H = GetScreenHeight();
        A.view = (Rectangle){0, TOP_H, (float)(W - PANEL_W), (float)(H - TOP_H - STATUS_H)};
        g_uiBlocked = A.libOpen;
        if (A.libOpen) GuiLock(); else GuiUnlock();
        if (A.demoReq) { A.demoReq = 0; run_demo(); }
        /* E-STOP / silniki wyłączone: robot trzyma pozycję bez względu na źródło polecenia */
        if (robot_held()) { A.playing = A.scrub = 0; memcpy(A.q, A.holdQ, sizeof A.q); A.grip = A.holdGrip; memset(A.jogV, 0, sizeof A.jogV); }
        if (!A.playing) { A.stepping = 0; A.playDir = 1; }
        int fromTraj = 0;
        /* odtwarzanie */
        if (A.traj.n > 1 && (A.playing || A.scrub)) {
            if (A.playing) {
                double T = traj_duration(&A.traj);
                A.playT = clampd(A.playT + A.playDir * GetFrameTime() * A.playSpeed * (A.pendOpen ? PEND_SPEED[A.pendSpeed] / 100 : 1), 0, T);
                if (A.stepping && (A.playDir > 0 ? A.playT >= A.stepStop : A.playT <= A.stepStop)) { A.playT = A.stepStop; A.playing = 0; }
                if (!A.stepping && A.playT >= T) A.playing = 0;
            }
            float g = A.grip;
            int k = traj_sample_at(&A.traj, A.playT, A.q, &g);
            A.grip = g;
            A.execLine = A.trajFromProgram ? A.traj.s[k].line : 0;
            A.scrub = 0;
            fromTraj = 1;
        }
        /* kliknięcie w edytorze wskazuje nową linię bieżącą */
        static int edCur;
        if (A.ed.focused && A.ed.cur != edCur && !A.playing) A.execLine = 0;
        edCur = A.ed.cur;
        A.ed.execLine = A.execLine;
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && GetMouseX() < GetScreenWidth() - PANEL_W) A.ed.focused = 0;
        update_camera();
        handle_view_input();
        update_cell(fromTraj);
        serial_tick();

        BeginDrawing();
        ClearBackground(COL_PANEL);
        draw_scene();
        /* legenda osi w rogu widoku */
        ui_text_small("LPM/PPM: obrót · Shift/ŚPM: przesuń · kółko: zoom · F: dopasuj · Spacja: odtwarzaj", A.view.x + 10, A.view.y + 8, COL_MUTED);
        int op = over_pendant();
        if (op) GuiLock();
        draw_playbar();
        if (op && !A.libOpen) GuiUnlock();
        if (robot_held()) {
            const char *t = A.estop ? "E-STOP – ruch zablokowany" : "Silniki wyłączone";
            float tw = ui_text_w(t) + 28, cx = A.view.x + A.view.width - tw - 12;
            DrawRectangleRounded((Rectangle){cx, A.view.y + 34, tw, 30}, 0.3f, 5, A.estop ? COL_BAD : COL_WARN);
            ui_text(t, cx + 14, A.view.y + 39, WHITE);
        }
        pend_logic_and_draw();
        draw_panel();
        draw_top();
        GuiUnlock();
        draw_lib_popup();
        draw_status();
        ui_end_frame();
        EndDrawing();
        if (optShot && ++frame == 30) { TakeScreenshot(optShot); break; }
    }
    serial_close();
    cell_clear();
    colrobot_free(&A.cr);
    meshes_free(&A.rm);
    render_shutdown();
    CloseWindow();
    return 0;
}
