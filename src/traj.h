/*
 * Profile ruchu i planowanie trajektorii:
 *  - PTP: wielomian 5. stopnia s(τ) = 10τ³ − 15τ⁴ + 6τ⁵, czas synchronizowany do najwolniejszej osi,
 *  - LIN: pozycja TCP po prostej z profilem trapezowym, orientacja SLERP, IK w każdej próbce.
 */
#ifndef TRAJ_H
#define TRAJ_H

#include "robot.h"

typedef struct { double p, v, a; } PVA;
typedef struct { double T, ta, vpk, a, L; } Trapezoid;

#define QUINTIC_VPEAK (15.0 / 8.0)
#define QUINTIC_APEAK (5.773502691896258) /* 10/√3 */

PVA quintic(double q0, double q1, double T, double t);
double quintic_min_time(double d, double vmax, double amax);
Trapezoid trapezoid(double L, double vmax, double amax);
Trapezoid trapezoid_for_time(double L, double T, double accFraction);
PVA trapezoid_at(const Trapezoid *tp, double t);

typedef struct {
    double t;
    double q[MAXJ], qd[MAXJ], qdd[MAXJ];
    V3 tcp;
    double v;      /* prędkość liniowa TCP [m/s] */
    int line;      /* linia programu (-1 brak) */
    float grip;    /* otwarcie chwytaka 0..1 */
} Sample;

typedef struct {
    Sample *s;
    int n, cap;
    int nj;
    int ok;
    char err[200];
} Traj;

typedef struct {
    double speed;  /* % (1–100) */
    double vLin, aLin, wRot; /* m/s, m/s², rad/s */
    double accTime; /* s: amax = vmax / accTime */
    double dt;
} MotionLimits;

MotionLimits default_limits(void);
void traj_init(Traj *t, int nj);
void traj_free(Traj *t);
void traj_clear(Traj *t);
Sample *traj_push(Traj *t);
double traj_duration(const Traj *t);

/* Dopisują odcinek na końcu trajektorii (czas ciągły). Zwracają 0 przy błędzie (komunikat w out->err). */
int plan_ptp(const Robot *r, const double *q0, const double *q1, const MotionLimits *lim, double minDuration,
             Traj *out, int line, float grip);
int plan_lin(const Robot *r, const double *q0, M4 T1, const MotionLimits *lim, Traj *out, int line, float grip);
/* łuk okręgu od bieżącej pozy przez punkt via do T1 */
int plan_circ(const Robot *r, const double *q0, V3 via, M4 T1, const MotionLimits *lim, Traj *out, int line, float grip);
int plan_dwell(const Robot *r, const double *q, double T, double dt, Traj *out, int line, float grip);

/* Interpolacja konfiguracji w chwili t; zwraca indeks próbki. */
int traj_sample_at(const Traj *t, double time, double *q, float *grip);

#endif
