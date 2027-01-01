/*
 * Język programu robota łączący składnię Kawasaki AS (K-ROSET) i MELFA BASIC (RT ToolBox):
 *   ruch: JMOVE p | MOV p, LMOVE p | MVS p, JAPPRO p,d | LAPPRO p,d | MOV p,-d, JDEPART d | LDEPART d, HOME,
 *         C1MOVE pośredni + C2MOVE koniec | MVR p1,p2,p3 | CIRC pośredni,koniec (łuk),
 *   cele: nazwa punktu, #[deg,...] / J(deg,...), p+(x,y,z), SHIFT(p BY x,y,z) [mm],
 *   SPEED/OVRD %, LSPEED/SPD mm/s, ACCEL %, TWAIT/DLY/DELAY/WAIT s, OPENI/OPEN/HOPEN, CLOSEI/CLOSE/HCLOSE,
 *   zmienne i wyrażenia: x = wyrażenie; + - * / MOD, porównania, AND OR NOT, ABS INT SQRT SIN COS, SIG(n) M_IN(n) M_OUT(n),
 *   IF w THEN … ELSE … END, IF w GOTO e, WHILE w DO … END, REPEAT n … END, FOR I=a TO b [STEP s] … NEXT,
 *   *ETYKIETA, GOTO *ETYKIETA, CALL/GOSUB *ETYKIETA, RETURN, END/HALT/STOP/HLT,
 *   HERE p, POINT p = cel, PRINT/TYPE "tekst", wyrażenie, SIGNAL ±n, M_OUT(n)=v, SWAIT ±n; komentarze ; ' //
 * Sygnały: 1–63 wyjścia, 1001–1063 wejścia (jak w AS); M_IN(n) i M_OUT(n) numerują od 1.
 */
#ifndef PROG_H
#define PROG_H

#include "traj.h"

#define MAX_POINTS 64
#define MAX_ERRORS 32
#define MAX_LOG 256

typedef struct { char name[32]; double q[MAXJ]; } TeachPoint;
typedef struct { int line; char msg[160]; } ProgError;
typedef struct { double t; int line; char text[120]; } LogEntry;
typedef struct { double t; int n, v; } SigEvent;

typedef struct {
    Traj traj;
    ProgError err[MAX_ERRORS]; int nerr;
    LogEntry log[MAX_LOG]; int nlog;
    TeachPoint pts[MAX_POINTS]; int npts; /* punkty po wykonaniu (HERE) */
    int signals[64];                      /* stan wyjść na końcu programu */
    SigEvent sig[MAX_LOG]; int nsig;      /* zmiany wyjść w czasie */
    int in[64];                           /* wejścia: ustawia wywołujący przed prog_run */
    double cycleTime;
} ProgResult;

/* Kompiluje i wykonuje program "na sucho" – pełna trajektoria z czasami (symulacja czasu cyklu).
 * res->traj musi być zainicjalizowana (traj_init); jest czyszczona. */
void prog_run(const Robot *r, const char *src, const double *q0, const TeachPoint *pts, int npts,
              const MotionLimits *lim, float grip0, ProgResult *res);

#endif
