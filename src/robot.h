/*
 * Model ramienia szeregowego, kinematyka prosta, jakobian, manipulowalność, kinematyka odwrotna.
 *
 * Każdy przegub to: [przekształcenia stałe "pre"] · [ruch przegubu wokół/wzdłuż osi] · [przekształcenia "post"].
 *  - DH standardowe:   A = Rz(θ)·Tz(d)·Tx(a)·Rx(α)
 *  - DH zmodyfikowane: A = Rx(α)·Tx(a)·Rz(θ)·Tz(d)
 *  - URDF:             A = T(origin xyz rpy)·Ruch(oś)
 * Przegub R: θ = q + theta (offset),  przegub P: d = q + d (offset)  – jak w Robotics Toolbox.
 */
#ifndef ROBOT_H
#define ROBOT_H

#include "mat.h"

#define MAXJ 7
#define MAX_ET 4
#define MAX_MESH 32

enum { JR = 0, JP = 1 };
enum { KIND_DH = 0, KIND_URDF = 1 };
enum { ET_TX, ET_TY, ET_TZ, ET_RX, ET_RY, ET_RZ, ET_MAT };

typedef struct { int k; double v; M4 m; } ET;

typedef struct {
    int type;            /* JR / JP */
    double theta, d, a, alpha; /* [rad], [m] */
    double qlim[2];
    char name[32];
} DHRow;

typedef struct {
    char name[32];
    int type;
    M4 origin;
    V3 axis;
    double qlim[2];
} UrdfJoint;

typedef struct {
    char file[260];     /* ścieżka do pliku STL (względna do katalogu programu lub bezwzględna) */
    char name[48];
    int frame;          /* 0 = baza, i = układ za przegubem i */
    int placementZero;  /* 1: xyz/rpy to poza części w świecie przy q = 0 (CAD); 0: względem ramki członu */
    V3 xyz;             /* [mm] */
    V3 rpy;             /* [deg] */
    double scale;       /* 0.001 dla STL w mm */
    unsigned color;     /* 0xRRGGBB */
    int hasGripperMove;
    V3 gripperMove;     /* kierunek ruchu szczęki przy pełnym otwarciu (w układzie siatki), [m]/[m] */
    int bar, barPart;   /* część czworoboku chwytaka: numer od 1 (0 = brak), BAR_CRANK/ROCKER/COUPLER */
} MeshDef;

/* Czworobok przegubowy palca chwytaka (punkty w układzie członu, [m], poza zamknięta):
   ramię koła A–B obraca się wokół A, łącznik C–D wokół C, palec jest zamocowany w B i D. */
enum { BAR_CRANK, BAR_ROCKER, BAR_COUPLER };
#define MAX_BAR 4
typedef struct {
    V3 A, B, C, D;
    double open;        /* obrót koła od zamknięcia do otwarcia [rad], dodatni wokół (B−A)×(C−A) */
} FourBar;

typedef struct {
    int n;
    ET pre[MAX_ET]; int npre;
    int type;
    V3 axis;
    double offset;
    ET post[MAX_ET]; int npost;
    double qlim[2];
    double vmax;
    char name[32];
} Link;

typedef struct Robot {
    char id[32];
    char name[96];
    char manufacturer[64];
    char description[256];
    char group[64];      /* grupa w bibliotece */
    int order;           /* kolejność w bibliotece */
    char path[260];      /* plik, z którego wczytano model */
    int kind;           /* KIND_DH / KIND_URDF */
    int modified;        /* DH zmodyfikowane */
    int n;
    DHRow dh[MAXJ];
    UrdfJoint uj[MAXJ];
    M4 base, tool, flange;
    double qHome[MAXJ];
    double vmax[MAXJ];   /* 0 = domyślna */
    int hasTaskMask;
    int taskMask[6];
    MeshDef mesh[MAX_MESH];
    int nMesh;
    int drawSkeleton;
    double linkRadius;
    unsigned colLink, colJoint, colAccent;
    int hasGripper;
    double gripStroke, gripLength;
    FourBar bar[MAX_BAR];
    int nBar;
    int approximate;
    /* wyliczane przez robot_build */
    Link L[MAXJ];
    double reach;
} Robot;

typedef struct {
    M4 T[MAXJ + 1];       /* T[0] baza, T[i] układ za przegubem i */
    M4 jf[MAXJ];          /* układy osi przegubów (przed ruchem) */
    M4 A[MAXJ + 1];       /* A[i] = T[i-1]^-1 T[i] */
    M4 flange, tcp;
    V3 skel[MAXJ + 1][MAX_ET * 2 + 2]; int nskel[MAXJ + 1];
} FK;

void robot_build(Robot *r);
void robot_mask(const Robot *r, int mask[6]);
void robot_fk(const Robot *r, const double *q, FK *f, int withSkel);
M4 robot_fk_tcp(const Robot *r, const double *q);
MN robot_jacobian(const Robot *r, const double *q, const FK *f);
MN masked_rows(const MN *J, const int mask[6]);
double manipulability_of(const MN *J);
double robot_manip(const Robot *r, const double *q);
void robot_clamp(const Robot *r, double *q);
int robot_within(const Robot *r, const double *q, double tol);
void robot_random_q(const Robot *r, double *q, unsigned *seed);
double rnd01(unsigned *state); /* mulberry32 */

/* ---- kinematyka odwrotna */
typedef struct {
    double q[MAXJ];
    char label[8];   /* np. R/A/N */
    int within;
    double err;
} IKSol;

int ik_analytic_support(const Robot *r, const char **reason);
int ik_analytic(const Robot *r, M4 Ttcp, const double *qRef, IKSol out[8]);
int ik_closest(const Robot *r, const IKSol *sols, int ns, const double *qCur, int requireLimits, IKSol *best);
double config_distance(const Robot *r, const double *a, const double *b);

typedef struct {
    int maxIter;
    double tol, lambda0, w0, maxStep;
    int clamp;
    int hasMask; int mask[6];
} IKNumOpt;

typedef struct {
    double q[MAXJ];
    int success, iterations;
    double error, lambdaMax;
} IKNumRes;

IKNumOpt iknum_default(void);
IKNumRes ik_numeric(const Robot *r, M4 Td, const double *q0, const IKNumOpt *o);
void pose_error(M4 T, M4 Td, double e[6]);

typedef struct {
    double q[MAXJ];
    int ok, analytic;
    double error;
    const char *msg;
} IKRes;
enum { IK_AUTO = 0, IK_ANALYTIC = 1, IK_NUMERIC = 2 };
IKRes solve_ik(const Robot *r, M4 T, const double *qSeed, int method, int maxIter);

/* chwytak: grip 0 = zamknięty, 1 = otwarty */
M4 fourbar_T(const FourBar *b, int part, double grip);
int mesh_moves(const MeshDef *d);
M4 mesh_grip_T(const Robot *r, const MeshDef *d, V3 dir, double grip); /* ruch części w układzie członu */
double grip_width(const Robot *r, double grip);       /* rozwarcie palców [m] */
double grip_for_width(const Robot *r, double w);      /* odwrotność, wynik 0…1 */

#endif
