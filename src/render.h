/* Scena 3D: siatki STL, uproszczona geometria robota, oświetlenie, układy współrzędnych, chmura punktów. */
#ifndef RENDER_H
#define RENDER_H

#include "raylib.h"
#include "cell.h"

typedef struct {
    int ok;
    Mesh mesh;
    char err[160];
    int tris;
} StlMesh;

typedef struct {
    int loaded;
    StlMesh m[MAX_MESH];
    Matrix local[MAX_MESH];     /* poza siatki względem ramki (bez ruchu chwytaka) */
    V3 gripDir[MAX_MESH];       /* przesunięcie palca na pełne otwarcie (w układzie ramki) */
    int nErr;
    char firstErr[200];
} RobotMeshes;

void render_init(void);
void render_shutdown(void);
Matrix to_rl(M4 m);
Vector3 vrl(V3 v);

int stl_load(const char *path, StlMesh *out);
void draw_stl(const StlMesh *m, M4 T, float scale, Color c);
ColMesh *stl_colmesh(const StlMesh *m, Matrix local);
void colrobot_from_meshes(ColRobot *cr, const RobotMeshes *rm, const Robot *r);
void meshes_load(RobotMeshes *rm, const Robot *r);
void meshes_free(RobotMeshes *rm);
void meshes_place(RobotMeshes *rm, const Robot *r); /* przelicz położenia siatek po zmianie modelu */

typedef struct {
    int showMeshes, showSkeleton, showFrames, showJointAxes;
    float frameSize;
    int highlightJoint; /* -1 brak */
    float alpha;        /* przezroczystość robota (ghost) */
    unsigned tint;      /* 0 = kolory modelu */
    unsigned hitMask;   /* bit i: człon i w kolizji (czerwony) */
} DrawOpts;

void begin_lit(Camera3D cam);
void draw_robot(const Robot *r, const RobotMeshes *rm, const double *q, float grip, const DrawOpts *o);
void draw_frame(M4 T, float size, float thick);
void draw_floor(float extent, float step);
void draw_cyl(V3 a, V3 b, float radius, Color c);
void draw_sphere(V3 p, float radius, Color c);
void draw_box(M4 T, V3 size, Color c);
void draw_ellipsoid(M4 T, V3 radii, Color c);
Color hexcol(unsigned rgb, unsigned char a);

#endif
