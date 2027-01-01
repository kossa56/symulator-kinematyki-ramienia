/*
 * Stanowisko robota: obiekty (przeszkody i detale), chwytanie detali, wykrywanie kolizji.
 * Kolizje: hierarchia pudełek (BVH) nad trójkątami siatek + algorytm GJK (odległość brył wypukłych).
 * Moduł nie zależy od grafiki.
 */
#ifndef CELL_H
#define CELL_H

#include "prog.h"

#define MAX_OBJ 64
#define MAX_HITS 16

/* ---- siatka kolizyjna: trójkąty (9 float na trójkąt, [m]) i drzewo BVH */
typedef struct { float lo[3], hi[3]; int left, start, count; } BvhNode; /* count > 0: liść; inaczej dzieci left, left+1 */
typedef struct { float *v; int nt; BvhNode *node; int nn; } ColMesh;
ColMesh *colmesh_build(const float *tris, int nt); /* kopiuje dane */
void colmesh_free(ColMesh *m);

/* ---- bryły wypukłe */
enum { SH_BOX, SH_CYL, SH_SPHERE, SH_TRI, SH_SEG };
typedef struct { int kind; M4 T; V3 h; double r; V3 p[3]; } Shape;
/* h: BOX połowy boków, CYL (promień, -, pół wysokości) wzdłuż z; r: promień zaokrąglenia (kula, kapsuła); p: wierzchołki TRI/SEG */
double shape_dist(const Shape *a, const Shape *b);

/* ---- obiekty */
enum { OBJ_BOX, OBJ_CYL, OBJ_SPHERE, OBJ_MESH };
typedef struct {
    char name[32];
    int kind;
    int movable;       /* detal, który można chwycić */
    V3 size;           /* [m] BOX: boki; CYL: średnica, -, wysokość; SPHERE: średnica; MESH: gabaryt siatki */
    V3 center;         /* MESH: środek gabarytu względem układu obiektu */
    M4 home, T;        /* poza początkowa i bieżąca (środek bryły) */
    unsigned color;
    char file[260];
    double scale;
    ColMesh *mesh;     /* własność aplikacji */
} CellObj;

typedef struct {
    CellObj o[MAX_OBJ];
    int n;
    int held;          /* indeks trzymanego detalu, -1 brak */
    M4 rel;            /* poza trzymanego detalu względem TCP */
} Cell;

void cell_init(Cell *c);
CellObj *cell_add(Cell *c, int kind, int movable, V3 size, M4 T, unsigned color, const char *name);
void cell_remove(Cell *c, int i);
void cell_reset(Cell *c);                              /* obiekty na pozycje początkowe */
Shape obj_shape(const CellObj *o);                     /* MESH: pudełko gabarytowe */
int cell_grab(Cell *c, M4 tcp, double tol);            /* chwyta najbliższy detal; zwraca indeks lub -1 */
int cell_release(Cell *c);                             /* puszcza; detal opada na najbliższą powierzchnię */
void cell_follow(Cell *c, M4 tcp);                     /* trzymany detal podąża za TCP */
double grab_tol(const Robot *r);

/* zdarzenia chwytania wzdłuż trajektorii – pozwalają przewijać symulację w obie strony */
typedef struct { double t; int obj, grab; M4 M; } GripEvent;
typedef struct { Cell start; GripEvent *e; int n, cap; } CellSim;
void cellsim_build(CellSim *s, const Cell *start, const Robot *r, const Traj *t);
void cellsim_state(const CellSim *s, double t, M4 tcp, Cell *out);
void cellsim_free(CellSim *s);

/* ---- robot */
#define FLOOR_ID (-1)
typedef struct {
    ColMesh *mesh[MAX_MESH]; /* w układzie ramki członu [m] */
    int frame[MAX_MESH];
    V3 gripDir[MAX_MESH];
    int n;
    unsigned char allowed[MAXJ + 2][MAXJ + 2]; /* pary członów, których zetknięcie wynika z budowy */
} ColRobot;
typedef struct { int floor, self; double margin; } ColOpts;
typedef struct { int link; int other; int self; } ColHit; /* other: indeks obiektu, FLOOR_ID lub drugi człon (self); link −1: trzymany detal */

double link_radius(const Robot *r);
/* chwytak dwupalczasty rysowany i sprawdzany jako 3 pudełka: korpus i dwa palce */
void gripper_boxes(const Robot *r, M4 flange, float grip, M4 T[3], V3 size[3]);
void robot_fit_gripper(Robot *r, double stroke, double len); /* stroke <= 0 zdejmuje chwytak */

void colrobot_free(ColRobot *cr);
void colrobot_learn(ColRobot *cr, const Robot *r);     /* wyznacza allowed z pozy HOME i zerowej */
double cell_grip(const Cell *c, const Robot *r, M4 tcp, double grip); /* palce zatrzymują się na trzymanym detalu */
int cell_check(const ColRobot *cr, const Robot *r, const double *q, float grip, const Cell *c, const ColOpts *o, ColHit *hits, int maxHits);
void hit_text(const ColHit *h, const Cell *c, const Robot *r, char *out, int cap);

/* przykładowe stanowisko paletyzacji dopasowane do robota; zwraca 0, gdy nie znaleziono wykonalnego układu */
int cell_demo(Robot *r, ColRobot *cr, Cell *c, const MotionLimits *lim, TeachPoint *pts, int *npts, char *src, int cap);

/* ---- plik stanowiska (.cela): robot, chwytak, obiekty, punkty, program */
typedef struct { char robot[96]; double stroke, len; int hasGripper; char program[32768]; } CellFile;
int cell_save(const char *path, const Cell *c, const Robot *r, const TeachPoint *pts, int npts, const char *program);
/* Wczytuje nagłówek i obiekty (siatki OBJ_MESH ładuje aplikacja). Punkty w jednostkach pliku [° / mm]. */
int cell_load(const char *path, Cell *c, CellFile *f, TeachPoint *pts, int *npts, char *err, int cap);

#endif
