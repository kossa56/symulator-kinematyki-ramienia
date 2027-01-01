/*
 * Testy jądra obliczeniowego:
 *  - kinematyka prosta, jakobian i manipulowalność vs Robotics Toolbox for Python (tests/fixtures/rtb_models.txt),
 *  - IK analityczna PUMA 560 vs ikine_a (RTB) + weryfikacja dla wszystkich robotów z nadgarstkiem sferycznym,
 *  - IK numeryczna dla wszystkich modeli z biblioteki models/,
 *  - jakobian vs różnice skończone, profile ruchu, interpreter programu, zapis/odczyt modeli i URDF.
 * Uruchomienie: build.bat test   (lub tests\test_core.exe z katalogu projektu)
 */
#include <process.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/cell.h"
#include "../src/modelio.h"
#include "../src/platform.h"
#include "../src/prog.h"

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...) do { if (cond) g_pass++; else { g_fail++; printf("  BŁĄD: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static int read_doubles(FILE *f, double *v, int n) {
    for (int i = 0; i < n; i++) if (fscanf(f, "%lf", &v[i]) != 1) return 0;
    return 1;
}

static M4 m4_from16(const double *v) { M4 m; memcpy(m.m, v, sizeof m.m); return m; }

static double wrapd(double a) { return wrap_angle(a); }

static void test_rtb(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) { printf("brak %s\n", path); g_fail++; return; }
    char tok[64];
    Robot *r = (Robot *)malloc(sizeof(Robot));
    while (fscanf(f, "%63s", tok) == 1) {
        if (tok[0] == '#') { char b[256]; fgets(b, sizeof b, f); continue; }
        if (!strcmp(tok, "model")) {
            char name[64]; int n, mdh;
            fscanf(f, "%63s %d %d", name, &n, &mdh);
            robot_defaults(r);
            r->n = n; r->modified = mdh;
            snprintf(r->name, sizeof r->name, "%s", name);
            for (int i = 0; i < n; i++) {
                char t[8]; double v[6];
                fscanf(f, "%7s %7s", t, t); /* "dh" i typ */
                read_doubles(f, v, 6);
                r->dh[i].type = t[0] == 'P' ? JP : JR;
                r->dh[i].theta = v[0]; r->dh[i].d = v[1]; r->dh[i].a = v[2]; r->dh[i].alpha = v[3];
                r->dh[i].qlim[0] = v[4]; r->dh[i].qlim[1] = v[5];
            }
            double b[16];
            fscanf(f, "%63s", tok); read_doubles(f, b, 16); r->base = m4_from16(b);
            fscanf(f, "%63s", tok); read_doubles(f, b, 16); r->tool = m4_from16(b);
            for (int i = 0; i < n; i++) r->qHome[i] = clampd(0, r->dh[i].qlim[0], r->dh[i].qlim[1]);
            robot_build(r);
            int ns;
            fscanf(f, "%63s %d", tok, &ns);
            double eT = 0, eJ = 0, eW = 0;
            for (int s = 0; s < ns; s++) {
                double q[MAXJ], T[16], J[6 * MAXJ], w;
                read_doubles(f, q, n); read_doubles(f, T, 16); read_doubles(f, J, 6 * n); read_doubles(f, &w, 1);
                M4 Tm = robot_fk_tcp(r, q);
                eT = fmax(eT, m4_maxdiff(Tm, m4_from16(T)));
                MN Jm = robot_jacobian(r, q, NULL);
                for (int i = 0; i < 6; i++) for (int j = 0; j < n; j++) eJ = fmax(eJ, fabs(Jm.a[i][j] - J[i * n + j]));
                /* RTB: manipulability() = √det(J Jᵀ) dla pełnego jakobianu 6×n (porównujemy dla n ≥ 6) */
                if (n >= 6) eW = fmax(eW, fabs(manipulability_of(&Jm) - w));
            }
            CHECK(eT < 1e-12, "%s: FK błąd %.3g", name, eT);
            CHECK(eJ < 1e-12, "%s: jakobian błąd %.3g", name, eJ);
            CHECK(eW < 1e-10, "%s: manipulowalność błąd %.3g", name, eW);
            printf("  %-9s %3d próbek  |ΔT|=%.1e  |ΔJ|=%.1e  |Δw|=%.1e\n", name, ns, eT, eJ, eW);
        } else if (!strcmp(tok, "pumaik")) {
            int nc;
            fscanf(f, "%d", &nc);
            /* r: ostatni model to nie PUMA – ładujemy z pliku biblioteki */
            Robot *p = (Robot *)malloc(sizeof(Robot));
            char err[200];
            if (!robot_load("models/puma560.robot", p, err, sizeof err)) { printf("%s\n", err); g_fail++; free(p); break; }
            int allFound = 1, total = 0;
            double maxErr = 0;
            for (int c = 0; c < nc; c++) {
                double q[6], T[16], k;
                read_doubles(f, q, 6); read_doubles(f, T, 16); read_doubles(f, &k, 1);
                IKSol sols[8];
                M4 Tm = m4_from16(T);
                int ns = ik_analytic(p, Tm, q, sols);
                total += ns;
                for (int s = 0; s < ns; s++) maxErr = fmax(maxErr, m4_maxdiff(robot_fk_tcp(p, sols[s].q), Tm));
                for (int j = 0; j < (int)k; j++) {
                    double rq[6];
                    read_doubles(f, rq, 6);
                    int found = 0;
                    for (int s = 0; s < ns && !found; s++) {
                        double mx = 0;
                        for (int i = 0; i < 6; i++) mx = fmax(mx, fabs(wrapd(sols[s].q[i] - rq[i])));
                        if (mx < 1e-6) found = 1;
                    }
                    if (!found) allFound = 0;
                }
            }
            CHECK(allFound, "PUMA: nie wszystkie rozwiązania ikine_a znalezione");
            CHECK(maxErr < 1e-9, "PUMA: błąd IK %.3g", maxErr);
            printf("  PUMA 560 IK analityczna: %d pozycji, średnio %.2f rozwiązań, maks. błąd %.1e, zgodność z ikine_a: %s\n",
                   nc, (double)total / nc, maxErr, allFound ? "tak" : "NIE");
            free(p);
        }
    }
    free(r);
    fclose(f);
}

static char g_files[512][260];
static int g_vendor; /* są modele Kawasaki i MELFA (nie ma ich w publicznym repozytorium) */
static int g_nfiles, g_shard, g_shards = 1; /* biblioteka dzielona między procesy */

static void test_library(void) {
    for (int k = g_shard; k < g_nfiles; k += g_shards) {
        Robot *r = (Robot *)malloc(sizeof(Robot));
        char err[200];
        int ok = robot_load(g_files[k], r, err, sizeof err);
        CHECK(ok, "%s: %s", g_files[k], err);
        if (!ok) { free(r); continue; }
        unsigned seed = 777 + k;
        /* jakobian vs różnice skończone (część liniowa i kątowa) */
        double maxJ = 0;
        for (int s = 0; s < 20; s++) {
            double q[MAXJ];
            robot_random_q(r, q, &seed);
            MN J = robot_jacobian(r, q, NULL);
            M4 T0 = robot_fk_tcp(r, q);
            for (int j = 0; j < r->n; j++) {
                double h = 1e-7, qp[MAXJ];
                memcpy(qp, q, sizeof qp);
                qp[j] += h;
                M4 T1 = robot_fk_tcp(r, qp);
                V3 dp = v3_scale(v3_sub(m4_pos(T1), m4_pos(T0)), 1 / h);
                V3 dw = v3_scale(orientation_error(m4_rot(T0), m4_rot(T1)), 1 / h);
                double d[6] = {dp.x, dp.y, dp.z, dw.x, dw.y, dw.z};
                for (int i = 0; i < 6; i++) maxJ = fmax(maxJ, fabs(J.a[i][j] - d[i]));
            }
        }
        CHECK(maxJ < 1e-5, "%s: jakobian vs różnice skończone %.3g", r->name, maxJ);
        /* IK numeryczna */
        int succ = 0, N = 60;
        double maxPos = 0;
        for (int s = 0; s < N; s++) {
            double q[MAXJ], q0[MAXJ];
            robot_random_q(r, q, &seed);
            for (int i = 0; i < r->n; i++) q0[i] = clampd(q[i] + (rnd01(&seed) - 0.5) * 0.6, r->L[i].qlim[0], r->L[i].qlim[1]);
            M4 T = robot_fk_tcp(r, q);
            IKNumRes res = ik_numeric(r, T, q0, NULL);
            if (res.success) {
                succ++;
                maxPos = fmax(maxPos, v3_norm(v3_sub(m4_pos(robot_fk_tcp(r, res.q)), m4_pos(T))));
            }
        }
        CHECK(succ >= N * 0.95, "%s: IK numeryczna %d/%d", r->name, succ, N);
        CHECK(maxPos < 1e-9, "%s: IK numeryczna błąd pozycji %.3g", r->name, maxPos);
        /* IK analityczna */
        const char *why;
        int an = ik_analytic_support(r, &why);
        char anInfo[96] = "-";
        if (an) {
            int Na = 1500, okA = 0, tot = 0;
            double mErr = 0;
            for (int s = 0; s < Na; s++) {
                double q[MAXJ];
                robot_random_q(r, q, &seed);
                M4 T = robot_fk_tcp(r, q);
                IKSol sols[8];
                int ns = ik_analytic(r, T, q, sols);
                tot += ns;
                int match = 0;
                for (int i = 0; i < ns; i++) {
                    mErr = fmax(mErr, m4_maxdiff(robot_fk_tcp(r, sols[i].q), T));
                    double mx = 0;
                    for (int j = 0; j < 6; j++) mx = fmax(mx, fabs(wrapd(sols[i].q[j] - q[j])));
                    if (mx < 1e-6) match = 1;
                }
                okA += match;
            }
            CHECK(okA >= Na * 0.999, "%s: IK analityczna odtworzyła %d/%d konfiguracji", r->name, okA, Na);
            CHECK(mErr < 1e-9, "%s: IK analityczna błąd %.3g", r->name, mErr);
            snprintf(anInfo, sizeof anInfo, "analit. %d/%d, śr. %.1f rozw.", okA, Na, (double)tot / Na);
        }
        /* zapis i ponowny odczyt modelu */
        char tmp[300];
        snprintf(tmp, sizeof tmp, "tests\\_tmp_model%d.robot", g_shard);
        robot_save(tmp, r);
        Robot *r2 = (Robot *)malloc(sizeof(Robot));
        int ok2 = robot_load(tmp, r2, err, sizeof err);
        double eRt = 0;
        if (ok2) {
            for (int s = 0; s < 20; s++) {
                double q[MAXJ];
                robot_random_q(r, q, &seed);
                eRt = fmax(eRt, m4_maxdiff(robot_fk_tcp(r, q), robot_fk_tcp(r2, q)));
            }
        }
        CHECK(ok2 && eRt < 1e-9 && r2->nMesh == r->nMesh, "%s: zapis/odczyt .robot (%s) błąd %.3g", r->name, ok2 ? "ok" : err, eRt);
        /* eksport URDF i ponowny import */
        snprintf(tmp, sizeof tmp, "tests\\_tmp_model%d.urdf", g_shard);
        urdf_export(tmp, r);
        int ok3 = urdf_import(tmp, r2, err, sizeof err);
        double eU = 0;
        if (ok3) {
            for (int s = 0; s < 20; s++) {
                double q[MAXJ];
                robot_random_q(r, q, &seed);
                eU = fmax(eU, m4_maxdiff(robot_fk_tcp(r, q), robot_fk_tcp(r2, q)));
            }
        }
        CHECK(ok3 && eU < 1e-9 && r2->n == r->n, "%s: eksport/import URDF (%s) błąd %.3g", r->name, ok3 ? "ok" : err, eU);
        printf("  %-42s n=%d  J~FD %.0e  IK num %d/%d  %s\n", r->name, r->n, maxJ, succ, N, anInfo);
        free(r2);
        free(r);
    }
    char tf[64];
    snprintf(tf, sizeof tf, "tests\\_tmp_model%d.robot", g_shard); remove(tf);
    snprintf(tf, sizeof tf, "tests\\_tmp_model%d.urdf", g_shard); remove(tf);
}

static void test_profiles(void) {
    /* wielomian 5. stopnia: wartości brzegowe i szczytowa prędkość 15/8·Δ/T */
    PVA a = quintic(0, 1, 2, 0), b = quintic(0, 1, 2, 2), m = quintic(0, 1, 2, 1);
    CHECK(fabs(a.p) < 1e-15 && fabs(b.p - 1) < 1e-15 && fabs(a.v) < 1e-15 && fabs(b.v) < 1e-15, "quintic brzegi");
    CHECK(fabs(m.v - 15.0 / 8.0 / 2) < 1e-12, "quintic v szczyt %.6f", m.v);
    double T = quintic_min_time(1.0, 2.0, 4.0), vmax = 0, amax = 0;
    for (int i = 0; i <= 1000; i++) {
        PVA p = quintic(0, 1, T, T * i / 1000);
        vmax = fmax(vmax, fabs(p.v)); amax = fmax(amax, fabs(p.a));
    }
    CHECK(vmax <= 2.0 + 1e-9 && amax <= 4.0 + 1e-6, "quintic ograniczenia v=%.4f a=%.4f", vmax, amax);
    Trapezoid tp = trapezoid(1.0, 0.5, 1.0);
    CHECK(fabs(tp.T - 2.5) < 1e-12, "trapez T=%.6f", tp.T);
    CHECK(fabs(trapezoid_at(&tp, tp.T).p - 1) < 1e-12, "trapez koniec");
    Trapezoid tr = trapezoid(0.1, 1.0, 1.0);
    CHECK(fabs(tr.T - 2 * sqrt(0.1)) < 1e-12, "trójkąt T=%.6f", tr.T);
}

static void test_program(void) {
    Robot *r = (Robot *)malloc(sizeof(Robot));
    char err[200];
    if (!g_vendor) { printf("  POMINIĘTO: brak modelu RS007N-AC01\n"); free(r); return; }
    if (!robot_load("models/kawasaki/RS007N-AC01.robot", r, err, sizeof err)) { printf("%s\n", err); g_fail++; free(r); return; }
    TeachPoint pts[2];
    memset(pts, 0, sizeof pts);
    snprintf(pts[0].name, 32, "p1");
    snprintf(pts[1].name, 32, "p2");
    double a[6] = {20, 10, -80, 0, -80, 0}, b[6] = {-30, 20, -100, 10, -70, 30};
    for (int i = 0; i < 6; i++) { pts[0].q[i] = a[i] * DEG; pts[1].q[i] = b[i] * DEG; }
    const char *src =
        "; test programu\n"
        "SPEED 50\n"
        "HOME\n"
        "10 JAPPRO p1, 50\n"
        "LMOVE p1\n"
        "CLOSEI\n"
        "LDEPART 50\n"
        "REPEAT 2\n"
        "  JMOVE p2\n"
        "  LMOVE p2 + (0, 30, 0)\n"
        "  TWAIT 0.5\n"
        "END\n"
        "MOV SHIFT(p1 BY 0, 0, 40)\n"
        "JMOVE #[0, 0, 0, 0, 90, 0]\n"
        "HERE p3\n"
        "PRINT \"koniec\"\n"
        "M_OUT(3)=1\n"
        "OPENI\n"
        "END\n";
    double q0[MAXJ];
    memcpy(q0, r->qHome, sizeof q0);
    MotionLimits lim = default_limits();
    ProgResult *res = (ProgResult *)calloc(1, sizeof(ProgResult));
    traj_init(&res->traj, r->n);
    prog_run(r, src, q0, pts, 2, &lim, 1, res);
    for (int i = 0; i < res->nerr; i++) printf("    linia %d: %s\n", res->err[i].line, res->err[i].msg);
    CHECK(res->nerr == 0, "program: %d błędów", res->nerr);
    CHECK(res->cycleTime > 1, "program: czas cyklu %.2f", res->cycleTime);
    CHECK(res->npts == 3, "program: HERE p3 (%d punktów)", res->npts);
    CHECK(res->signals[3] == 1, "program: M_OUT(3)");
    int hasPrint = 0;
    for (int i = 0; i < res->nlog; i++) if (!strcmp(res->log[i].text, "koniec")) hasPrint = 1;
    CHECK(hasPrint, "program: PRINT");
    /* ciągłość czasu i konfiguracji */
    double maxJump = 0, maxDt = 0;
    for (int k = 1; k < res->traj.n; k++) {
        maxDt = fmax(maxDt, res->traj.s[k].t - res->traj.s[k - 1].t);
        CHECK(res->traj.s[k].t >= res->traj.s[k - 1].t, "czas niemalejący (próbka %d)", k);
        for (int i = 0; i < r->n; i++) maxJump = fmax(maxJump, fabs(res->traj.s[k].q[i] - res->traj.s[k - 1].q[i]));
    }
    CHECK(maxJump < 0.1, "program: skok konfiguracji %.3f", maxJump);
    printf("  program AS/MELFA: %d próbek, czas cyklu %.2f s, maks. krok %.4f rad\n", res->traj.n, res->cycleTime, maxJump);
    /* LMOVE: TCP na prostej */
    traj_clear(&res->traj);
    M4 T1 = m4_mul(m4_trans(0.08, -0.1, 0.05), robot_fk_tcp(r, pts[0].q));
    plan_lin(r, pts[0].q, T1, &lim, &res->traj, 0, 1);
    V3 p0 = m4_pos(robot_fk_tcp(r, pts[0].q)), p1 = m4_pos(T1), d = v3_normalize(v3_sub(p1, p0));
    double dev = 0;
    for (int k = 0; k < res->traj.n; k++) {
        V3 p = m4_pos(robot_fk_tcp(r, res->traj.s[k].q)), v = v3_sub(p, p0);
        dev = fmax(dev, v3_norm(v3_sub(v, v3_scale(d, v3_dot(v, d)))));
    }
    CHECK(res->traj.ok && dev < 1e-9, "LIN: odchyłka od prostej %.3g (%s)", dev, res->traj.err);
    /* cel poza zasięgiem: |bark–nadgarstek| przekracza 355+375 mm po ok. 9% drogi */
    double far0[6] = {20 * DEG, 10 * DEG, -10 * DEG, 0, 60 * DEG, 0};
    traj_clear(&res->traj);
    int farOk = plan_lin(r, far0, m4_mul(m4_trans(0.08, -0.1, 0.05), robot_fk_tcp(r, far0)), &lim, &res->traj, 0, 1);
    CHECK(!farOk && !res->traj.ok && res->traj.err[0], "LIN poza zasięg musi być zgłoszony jako błąd");
    /* błędy składni */
    prog_run(r, "JMOVE\nFOO 1\nLMOVE nieznany\n", q0, pts, 2, &lim, 1, res);
    CHECK(res->nerr == 2 && res->err[0].line == 1 && res->err[1].line == 2, "parser: wykrywanie błędów (%d)", res->nerr);
    prog_run(r, "LMOVE nieznany\n", q0, pts, 2, &lim, 1, res);
    CHECK(res->nerr == 1, "nieznany punkt");
    traj_free(&res->traj);
    free(res);
    free(r);
}

static void test_math(void) {
    unsigned seed = 99;
    double maxE = 0;
    for (int k = 0; k < 500; k++) {
        double r = (rnd01(&seed) - 0.5) * 6, p = (rnd01(&seed) - 0.5) * 3, y = (rnd01(&seed) - 0.5) * 6;
        M3 R = rpy_to_r(r, p, y);
        V3 e = r_to_rpy(R);
        M3 R2 = rpy_to_r(e.x, e.y, e.z);
        Quat q = r_to_quat(R);
        M3 R3 = quat_to_r(q);
        V3 z[2];
        r_to_zyz(R, 0.3, z);
        M3 R4 = zyz_to_r(z[0].x, z[0].y, z[0].z), R5 = zyz_to_r(z[1].x, z[1].y, z[1].z);
        for (int i = 0; i < 9; i++) {
            maxE = fmax(maxE, fabs(R.m[i] - R2.m[i]));
            maxE = fmax(maxE, fabs(R.m[i] - R3.m[i]));
            maxE = fmax(maxE, fabs(R.m[i] - R4.m[i]));
            maxE = fmax(maxE, fabs(R.m[i] - R5.m[i]));
        }
    }
    CHECK(maxE < 1e-12, "rotacje RPY/kwaternion/ZYZ błąd %.3g", maxE);
    /* osobliwe ZYZ */
    M3 Rs = zyz_to_r(0.4, PI_D, 1.1);
    V3 z[2];
    r_to_zyz(Rs, 0.4, z);
    M3 Rb = zyz_to_r(z[0].x, z[0].y, z[0].z);
    double e2 = 0;
    for (int i = 0; i < 9; i++) e2 = fmax(e2, fabs(Rs.m[i] - Rb.m[i]));
    CHECK(e2 < 1e-12, "ZYZ osobliwość θ=π błąd %.3g", e2);
    /* wartości własne */
    MN A = mn_zeros(3, 3);
    double a[3][3] = {{4, 1, 0.5}, {1, 3, 0.2}, {0.5, 0.2, 1}};
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) A.a[i][j] = a[i][j];
    double vals[3];
    MN V;
    mn_eig_sym(&A, vals, &V);
    double eE = 0;
    for (int k = 0; k < 3; k++)
        for (int i = 0; i < 3; i++) {
            double s = 0;
            for (int j = 0; j < 3; j++) s += A.a[i][j] * V.a[j][k];
            eE = fmax(eE, fabs(s - vals[k] * V.a[i][k]));
        }
    CHECK(eE < 1e-12 && vals[0] >= vals[1] && vals[1] >= vals[2], "wartości własne błąd %.3g", eE);
    CHECK(fabs(mn_det(&A) - vals[0] * vals[1] * vals[2]) < 1e-12, "wyznacznik");
}

/* ------------------------------------------------------------------ język programu: zmienne, warunki, łuki */
static ProgResult *run_src(const Robot *r, const char *src, const TeachPoint *pts, int npts) {
    static ProgResult res;
    MotionLimits lim = default_limits();
    traj_free(&res.traj);
    memset(&res, 0, sizeof res);
    traj_init(&res.traj, r->n);
    res.in[2] = 1;
    prog_run(r, src, r->qHome, pts, npts, &lim, 1, &res);
    return &res;
}
static double log_num(const ProgResult *p, int i) { return i < p->nlog ? atof(p->log[i].text) : NAN; }

static void test_language(void) {
    printf("== język: wyrażenia, IF/WHILE/FOR, podprogramy, sygnały, łuki\n");
    Robot *r = (Robot *)malloc(sizeof(Robot));
    char err[200];
    if (!g_vendor) { printf("  POMINIĘTO: brak modelu RS007N-AC01\n"); free(r); return; }
    if (!robot_load("models/kawasaki/RS007N-AC01.robot", r, err, sizeof err)) { CHECK(0, "%s", err); free(r); return; }
    ProgResult *p = run_src(r, "a = 2 + 3 * 4\nPRINT a\nPRINT (a - 4) / 2 MOD 3\nPRINT -2 * -3\nPRINT ABS(-1.5) + SIN(30)\nPRINT 1 < 2 AND NOT 3 = 4\n"
                               "PRINT SIG(1002) + 10 * M_IN(1)\n", NULL, 0);
    double want[] = {14, 2, 6, 2, 1, 1};
    CHECK(p->nerr == 0, "wyrażenia: %s", p->nerr ? p->err[0].msg : "");
    for (int i = 0; i < 6; i++) CHECK(fabs(log_num(p, i) - want[i]) < 1e-6, "wyrażenie %d: %g zamiast %g", i, log_num(p, i), want[i]);
    p = run_src(r, "s = 0\nFOR i = 1 TO 4\n  FOR j = 3 TO 1 STEP -1\n    IF i = j THEN\n      s = s + 10\n    ELSE\n      s = s + 1\n    END\n  NEXT\nNEXT\nPRINT s\n"
                   "WHILE s > 5 DO\n  s = s - 7\nEND\nPRINT s\nn = 0\n*L\nn = n + 1\nIF n < 5 GOTO *L\nPRINT n\nFOR k = 5 TO 1\n PRINT 99\nNEXT\n"
                   "CALL *SUB\nPRINT s\nHALT\n*SUB\ns = 77\nRETURN\n", NULL, 0);
    double w2[] = {39, 4, 5, 77};
    CHECK(p->nerr == 0 && p->nlog == 4, "sterowanie: %d wpisów, %s", p->nlog, p->nerr ? p->err[0].msg : "");
    for (int i = 0; i < 4; i++) CHECK(fabs(log_num(p, i) - w2[i]) < 1e-6, "sterowanie %d: %g zamiast %g", i, log_num(p, i), w2[i]);
    p = run_src(r, "SIGNAL 3\nTWAIT 1\nSIGNAL -3\nSWAIT 1002\nM_OUT(5) = 1\n", NULL, 0);
    CHECK(p->nerr == 0 && p->nsig == 3 && p->sig[0].v == 1 && p->sig[1].v == 0 && fabs(p->sig[1].t - 1) < 0.02 && p->signals[5] == 1 && !p->signals[3], "sygnały");
    const char *bad[] = {"IF 1 THEN\nHOME\n", "ELSE\n", "x = 1 +\n", "x = y\n", "SPEED (3\n", "GOTO *BRAK\n", "RETURN\n", "SWAIT 1001\n", "x = 1/0\n", "FOR i = 1\nNEXT\n", "SIGNAL 99\n", "C2MOVE #[0,0,-90,0,-90,0]\n"};
    for (int i = 0; i < 12; i++) { p = run_src(r, bad[i], NULL, 0); CHECK(p->nerr == 1, "błąd składni nr %d: zgłoszono %d", i, p->nerr); }
    p = run_src(r, "WHILE 1 DO\nEND\n", NULL, 0);
    CHECK(p->nlog == 1, "nieskończona pętla musi zostać przerwana");
    /* łuk: ćwierć i trzy czwarte okręgu w płaszczyźnie XY */
    TeachPoint tp[1];
    memset(tp, 0, sizeof tp);
    strcpy(tp[0].name, "p"); memcpy(tp[0].q, r->qHome, sizeof tp[0].q);
    V3 c = m4_pos(robot_fk_tcp(r, r->qHome));
    c.y -= 0.05; /* p leży na okręgu o środku c i promieniu 50 mm (kąt 90°) */
    for (int k = 0; k < 2; k++) {
        p = run_src(r, k ? "C1MOVE p + (-50, -50, 0)\nC2MOVE p + (50, -50, 0)\n" : "CIRC p + (35.35533906, -14.64466094, 0), p + (50, -50, 0)\n", tp, 1);
        double dev = 0, len = 0;
        for (int i = 0; i < p->traj.n; i++) {
            V3 a = m4_pos(robot_fk_tcp(r, p->traj.s[i].q));
            dev = fmax(dev, fmax(fabs(v3_norm(v3_sub(a, c)) - 0.05), fabs(a.z - c.z)));
            if (i) len += v3_norm(v3_sub(a, m4_pos(robot_fk_tcp(r, p->traj.s[i - 1].q))));
        }
        double L = 0.05 * PI_D * (k ? 1.5 : 0.5);
        CHECK(p->nerr == 0 && dev < 1e-9 && fabs(len - L) < 1e-4, "łuk %d: odchyłka %.2g, długość %.5f / %.5f (%s)", k, dev, len, L, p->nerr ? p->err[0].msg : "");
    }
    free(r);
}

/* ------------------------------------------------------------------ kolizje */
static M4 rnd_pose(unsigned *sd, double s) {
    return m4_xyz_rpy(v3((rnd01(sd) - 0.5) * s, (rnd01(sd) - 0.5) * s, (rnd01(sd) - 0.5) * s), v3(rnd01(sd) * 6.28, (rnd01(sd) - 0.5) * 3, rnd01(sd) * 6.28));
}
/* siatka powierzchni pudełka: każda ściana n×n×2 trójkąty */
static ColMesh *box_mesh(V3 h, int n) {
    float *v = (float *)malloc(sizeof(float) * 9 * 12 * n * n);
    int k = 0;
    for (int ax = 0; ax < 3; ax++) for (int sg = -1; sg <= 1; sg += 2) for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) {
        static const int c[6][2] = {{0, 0}, {1, 0}, {1, 1}, {0, 0}, {1, 1}, {0, 1}};
        for (int m = 0; m < 6; m++) {
            double p[3];
            p[ax] = sg; p[(ax + 1) % 3] = -1 + 2.0 * (i + c[m][0]) / n; p[(ax + 2) % 3] = -1 + 2.0 * (j + c[m][1]) / n;
            v[k++] = (float)(p[0] * h.x); v[k++] = (float)(p[1] * h.y); v[k++] = (float)(p[2] * h.z);
        }
    }
    ColMesh *m = colmesh_build(v, 12 * n * n);
    free(v);
    return m;
}
/* niezależny wzorzec: test osi rozdzielających dla dwóch pudełek (margines > 0: rozłączne) */
static double sat_gap(const Shape *a, const Shape *b) {
    double gap = -1e9;
    V3 ax[15], d = v3_sub(m4_pos(b->T), m4_pos(a->T));
    int n = 0;
    for (int i = 0; i < 3; i++) { ax[n++] = m4_col(a->T, i); ax[n++] = m4_col(b->T, i); }
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) ax[n++] = v3_cross(m4_col(a->T, i), m4_col(b->T, j));
    for (int i = 0; i < n; i++) {
        if (v3_norm(ax[i]) < 1e-6) continue;
        V3 u = v3_normalize(ax[i]);
        double ra = fabs(v3_dot(u, m4_col(a->T, 0))) * a->h.x + fabs(v3_dot(u, m4_col(a->T, 1))) * a->h.y + fabs(v3_dot(u, m4_col(a->T, 2))) * a->h.z;
        double rb = fabs(v3_dot(u, m4_col(b->T, 0))) * b->h.x + fabs(v3_dot(u, m4_col(b->T, 1))) * b->h.y + fabs(v3_dot(u, m4_col(b->T, 2))) * b->h.z;
        gap = fmax(gap, fabs(v3_dot(d, u)) - ra - rb);
    }
    return gap;
}

/* siatki kolizyjne z plików STL robota (w programie robi to moduł render) */
static void load_col(ColRobot *cr, const Robot *r) {
    double z[MAXJ] = {0};
    FK f;
    robot_fk(r, z, &f, 0);
    colrobot_free(cr);
    for (int i = 0; i < r->nMesh; i++) {
        const MeshDef *d = &r->mesh[i];
        char err[300];
        int nt;
        float *v = stl_read(d->file, &nt, err, sizeof err);
        CHECK(v != NULL, "%s", err);
        if (!v) continue;
        M4 M = m4_xyz_rpy(v3_scale(d->xyz, 0.001), v3_scale(d->rpy, DEG));
        if (d->placementZero) M = m4_mul(m4_inv_rigid(f.T[d->frame]), M);
        for (int k = 0; k < nt * 3; k++) {
            V3 p = m4_apply(M, v3(v[3 * k] * d->scale, v[3 * k + 1] * d->scale, v[3 * k + 2] * d->scale));
            v[3 * k] = (float)p.x; v[3 * k + 1] = (float)p.y; v[3 * k + 2] = (float)p.z;
        }
        cr->mesh[i] = colmesh_build(v, nt); cr->frame[i] = d->frame;
        free(v);
    }
    cr->n = r->nMesh;
}

static void test_collision(void) {
    printf("== kolizje i stanowisko\n");
    unsigned sd = 7;
    int bad = 0, badm = 0, badmm = 0, hits = 0, cnt = 0;
    for (int k = 0; k < 4000; k++) {
        Shape a = {.kind = SH_BOX, .T = rnd_pose(&sd, 0.6), .h = v3(0.05 + rnd01(&sd) * 0.2, 0.05 + rnd01(&sd) * 0.2, 0.05 + rnd01(&sd) * 0.2)};
        Shape b = {.kind = SH_BOX, .T = rnd_pose(&sd, 0.6), .h = v3(0.05 + rnd01(&sd) * 0.2, 0.05 + rnd01(&sd) * 0.2, 0.05 + rnd01(&sd) * 0.2)};
        double g = sat_gap(&a, &b), d = shape_dist(&a, &b);
        if (fabs(g) < 1e-6) continue;
        cnt++; hits += g < 0;
        if ((g < 0) != (d <= 0) || (g > 0 && d < g - 1e-9)) bad++;
    }
    CHECK(bad == 0 && hits > 200 && cnt - hits > 200, "GJK a osie rozdzielające: %d niezgodności na %d", bad, cnt);
    /* odległości znane analitycznie */
    Shape s1 = {.kind = SH_SPHERE, .T = m4_trans(0, 0, 1), .r = 0.2}, bx = {.kind = SH_BOX, .T = m4_identity(), .h = v3(0.5, 0.5, 0.5)};
    Shape cy = {.kind = SH_CYL, .T = m4_trans(2, 0, 0), .h = v3(0.3, 0, 0.5)}, sg = {.kind = SH_SEG, .r = 0.1, .p = {{-1, 2, 0}, {1, 2, 0}}};
    CHECK(fabs(shape_dist(&s1, &bx) - 0.3) < 1e-6 && fabs(shape_dist(&cy, &bx) - 1.2) < 1e-6 && fabs(shape_dist(&sg, &bx) - 1.4) < 1e-6, "odległości: %g %g %g",
          shape_dist(&s1, &bx), shape_dist(&cy, &bx), shape_dist(&sg, &bx));
    /* robot-siatka: jeden człon jako siatka pudełka; wynik ma być zgodny z testem pudełek (bez pełnego zanurzenia) */
    static ColRobot cr; static Robot rb;
    robot_defaults(&rb);
    rb.n = 4;
    for (int i = 0; i < 4; i++) { rb.dh[i].type = JP; rb.dh[i].qlim[1] = 1; }
    robot_build(&rb);
    V3 h = v3(0.2, 0.15, 0.1);
    memset(&cr, 0, sizeof cr);
    cr.mesh[0] = box_mesh(h, 6); cr.frame[0] = 1; cr.n = 1;
    static Cell cl;
    ColOpts co = {0, 1, 0};
    ColHit hit[MAX_HITS];
    double q0[MAXJ] = {0};
    for (int k = 0; k < 3000; k++) {
        cell_init(&cl);
        CellObj *o = cell_add(&cl, OBJ_BOX, 0, v3(0.3, 0.2, 0.25), rnd_pose(&sd, 0.7), 0, "x");
        Shape a = {.kind = SH_BOX, .T = robot_fk_tcp(&rb, q0), .h = h}, b = obj_shape(o);
        double g = sat_gap(&a, &b);
        if (fabs(g) < 1e-5) continue;
        if ((cell_check(&cr, &rb, q0, 1, &cl, &co, hit, MAX_HITS) > 0) != (g < 0)) badm++;
        /* siatka z siatką */
        o->kind = OBJ_MESH; o->mesh = box_mesh(v3(0.15, 0.1, 0.125), 5);
        if ((cell_check(&cr, &rb, q0, 1, &cl, &co, hit, MAX_HITS) > 0) != (g < 0)) badmm++;
        colmesh_free(o->mesh);
    }
    CHECK(badm == 0 && badmm == 0, "siatka–bryła: %d, siatka–siatka: %d niezgodności", badm, badmm);
    colrobot_free(&cr);
    /* chwytanie i opadanie */
    cell_init(&cl);
    cell_add(&cl, OBJ_BOX, 0, v3(1, 1, 0.1), m4_trans(0, 0, 0.45), 0, "stół");
    cell_add(&cl, OBJ_BOX, 1, v3(0.1, 0.1, 0.1), m4_trans(0, 0, 0.55), 0, "detal");
    CHECK(cell_grab(&cl, m4_trans(0, 0, 0.8), 0.01) == -1, "chwyt z daleka nie może się udać");
    CHECK(cell_grab(&cl, m4_trans(0, 0, 0.55), 0.01) == 1, "chwyt detalu");
    cell_follow(&cl, m4_trans(0.2, 0, 0.9));
    cell_release(&cl);
    CHECK(fabs(cl.o[1].T.m[11] - 0.55) < 0.002 && fabs(cl.o[1].T.m[3] - 0.2) < 1e-9, "opadanie na stół: z = %.4f", cl.o[1].T.m[11]);
    cell_grab(&cl, cl.o[1].T, 0.01);
    cell_follow(&cl, m4_trans(0.8, 0, 0.9));
    cell_release(&cl);
    CHECK(fabs(cl.o[1].T.m[11] - 0.05) < 0.002, "opadanie na podłogę: z = %.4f", cl.o[1].T.m[11]);
    /* demonstracja paletyzacji na robotach o różnej budowie */
    static const char *nm[] = {"kawasaki/RS007N-AC01", "kawasaki/BX100L-B001", "kawasaki/MS005N-B001", "mitsubishi/RV-4FL", "mitsubishi/RH-6FH5520", "mitsubishi/RV-7FLL", "puma560", "ur5", "przykladowy_model/197589"};
    for (int i = 0; i < 9; i++) {
        char path[128], err[200], src[2048];
        static Robot r;
        if (!g_vendor && (!strncmp(nm[i], "kawasaki/", 9) || !strncmp(nm[i], "mitsubishi/", 11))) { printf("  demo %-22s POMINIĘTO: brak modelu\n", nm[i]); continue; }
        snprintf(path, sizeof path, "models/%s.robot", nm[i]);
        if (!robot_load(path, &r, err, sizeof err)) { CHECK(0, "%s", err); continue; }
        MotionLimits lim = default_limits();
        TeachPoint pts[MAX_POINTS], p2[MAX_POINTS];
        int np = 0, np2 = 0;
        load_col(&cr, &r);
        double t0 = plat_time();
        int ok = cell_demo(&r, &cr, &cl, &lim, pts, &np, src, sizeof src);
        CHECK(ok, "demo %s: brak wykonalnego układu", nm[i]);
        double t1 = plat_time();
        ColOpts all = {1, 1, 0};
        int nh = 0;
        for (int k = 0; k < 300; k++) { double q[MAXJ]; robot_random_q(&r, q, &sd); nh += cell_check(&cr, &r, q, 1, &cl, &all, hit, MAX_HITS) > 0; }
        printf("  demo %-22s %s  %.2f s; test kolizji %.2f ms (%d/300 losowych póz koliduje)\n", nm[i], ok ? "OK" : "BRAK", t1 - t0, (plat_time() - t1) / 300 * 1000, nh);
        if (!ok) continue;
        ProgResult *p = run_src(&r, src, pts, np);
        CellSim sim = {0};
        static Cell st;
        cellsim_build(&sim, &cl, &r, &p->traj);
        cellsim_state(&sim, 1e9, robot_fk_tcp(&r, p->traj.s[p->traj.n - 1].q), &st);
        double dz = 0, dx = 1e9;
                for (int k = 0, d = 0; k < cl.n; k++) {
            if (!cl.o[k].movable) continue;
            int two = np == 2;
            V3 pick = m4_pos(robot_fk_tcp(&r, pts[two ? 0 : d].q)), place = m4_pos(robot_fk_tcp(&r, pts[two ? 1 : 3 + d].q));
            V3 a = v3_sub(m4_pos(st.o[k].T), m4_pos(cl.o[k].T)), b = v3_sub(place, pick);
            dz = fmax(dz, v3_norm(v3_sub(a, b))); dx = fmin(dx, v3_norm(a)); d++;
        }
        CHECK(p->nerr == 0 && sim.n == (np == 2 ? 8 : 6) && dz < 0.002 && dx > 0.01, "demo %s: zdarzeń %d, błąd odłożenia %.4f", nm[i], sim.n, dz);
        /* zapis i odczyt stanowiska */
        static Cell c2; static CellFile cf;
        CHECK(cell_save("tests\\_tmp.cela", &cl, &r, pts, np, src) && cell_load("tests\\_tmp.cela", &c2, &cf, p2, &np2, err, sizeof err), "zapis/odczyt stanowiska: %s", err);
        double e = 0;
        for (int k = 0; k < cl.n; k++) e = fmax(e, fmax(m4_maxdiff(cl.o[k].home, c2.o[k].home), v3_norm(v3_sub(cl.o[k].size, c2.o[k].size))));
        CHECK(c2.n == cl.n && np2 == np && e < 1e-9 && !strcmp(cf.program, src) && !strcmp(cf.robot, r.name) && !strcmp(c2.o[0].name, cl.o[0].name), "stanowisko: różnica %.2g", e);
        remove("tests\\_tmp.cela");
        cellsim_free(&sim);
        colrobot_free(&cr);
    }
}

/* chwytak robota 197589: koło napędzane i bierne, łączniki, palce */
static void test_gripper(void) {
    static Robot r, r2;
    char err[200] = "";
    CHECK(robot_load("models/przykladowy_model/197589.robot", &r, err, sizeof err) && r.nBar == 2, "197589: dwa czworoboki chwytaka: %s", err);
    if (r.nBar != 2) return;
    double prev = -1, eLen = 0, eGear = 0, eInv = 0;
    int mono = 1;
    for (int s = 0; s <= 40; s++) {
        double g = s / 40.0, w = grip_width(&r, g);
        V3 ax[2];
        for (int k = 0; k < 2; k++) {
            const FourBar *b = &r.bar[k];
            M4 T[3];
            for (int p = 0; p < 3; p++) T[p] = fourbar_T(b, p, g);
#define AT(M, v) v3_add(m3_mulv(m4_rot(M), v), m4_pos(M))
            /* sworznie: palec trzyma się koła w B i łącznika w D, osie A i C stoją */
            eLen = fmax(eLen, v3_norm(v3_sub(AT(T[BAR_CRANK], b->B), AT(T[BAR_COUPLER], b->B))));
            eLen = fmax(eLen, v3_norm(v3_sub(AT(T[BAR_ROCKER], b->D), AT(T[BAR_COUPLER], b->D))));
            eLen = fmax(eLen, v3_norm(v3_sub(AT(T[BAR_CRANK], b->A), b->A)));
            eLen = fmax(eLen, v3_norm(v3_sub(AT(T[BAR_ROCKER], b->C), b->C)));
            M3 R = m4_rot(T[BAR_CRANK]);
            ax[k] = v3(R.m[7] - R.m[5], R.m[2] - R.m[6], R.m[3] - R.m[1]);
        }
        eGear = fmax(eGear, v3_norm(v3_add(ax[0], ax[1]))); /* przełożenie −1 */
        if (w <= prev) mono = 0;
        prev = w;
        if (s) eInv = fmax(eInv, fabs(grip_for_width(&r, w) - g));
    }
    CHECK(eLen < 5e-6, "sworznie chwytaka: rozjazd %.3g mm", eLen * 1000);
    CHECK(eGear < 1e-3, "koła chwytaka obracają się przeciwnie: %.3g", eGear);
    CHECK(mono && eInv < 1e-6, "rozwarcie rośnie z kątem, odwrotność %.3g", eInv);
    CHECK(grip_width(&r, 0) < 1e-9 && fabs(grip_width(&r, 1) - r.gripStroke) < 1e-3, "rozwarcie %.2f mm, skok %.2f mm", grip_width(&r, 1) * 1000, r.gripStroke * 1000);
    CHECK(robot_save("tests\\_tmp.robot", &r) && robot_load("tests\\_tmp.robot", &r2, err, sizeof err) && r2.nBar == 2 &&
          v3_norm(v3_sub(r2.bar[1].D, r.bar[1].D)) < 1e-9 && fabs(r2.bar[1].open - r.bar[1].open) < 1e-9, "zapis/odczyt mechanizmu: %s", err);
    int same = r.nMesh == r2.nMesh;
    for (int i = 0; same && i < r.nMesh; i++) same = r.mesh[i].bar == r2.mesh[i].bar && r.mesh[i].barPart == r2.mesh[i].barPart;
    CHECK(same, "zapis/odczyt części mechanizmu");
    remove("tests\\_tmp.robot");
}

int main(int argc, char **argv) {
    static char buf[1 << 18];
    setvbuf(stdout, buf, _IOFBF, sizeof buf);
    if (argc == 3) { /* proces pomocniczy: tylko część biblioteki modeli */
        g_shard = atoi(argv[1]); g_shards = atoi(argv[2]);
        g_nfiles = plat_list_files("models", ".robot", g_files, 512);
        test_library();
        printf("  część %d/%d: %d sprawdzeń OK, %d błędów\n", g_shard + 1, g_shards, g_pass, g_fail);
        return g_fail ? 1 : 0;
    }
    const char *np = getenv("NUMBER_OF_PROCESSORS");
    g_shards = np ? atoi(np) / 2 : 1;
    g_shards = g_shards < 1 ? 1 : g_shards > 8 ? 8 : g_shards;
    intptr_t child[8] = {0};
    for (int i = 1; i < g_shards; i++) {
        char a[8], b[8];
        snprintf(a, sizeof a, "%d", i); snprintf(b, sizeof b, "%d", g_shards);
        child[i] = _spawnl(_P_NOWAIT, argv[0], argv[0], a, b, NULL);
    }
    printf("== matematyka\n");
    test_math();
    printf("== Robotics Toolbox for Python – FK, jakobian, manipulowalność, IK PUMA\n");
    test_rtb("tests/fixtures/rtb_models.txt");
    printf("== biblioteka modeli (models/)\n");
    g_nfiles = plat_list_files("models", ".robot", g_files, 512);
    for (int i = 0; i < g_nfiles; i++) if (strstr(g_files[i], "RS007N-AC01")) g_vendor = 1;
    CHECK(g_nfiles >= (g_vendor ? 200 : 15), "liczba modeli %d", g_nfiles);
    test_library();
    printf("== profile ruchu\n");
    test_profiles();
    printf("== interpreter programu i trajektorie\n");
    test_program();
    test_language();
    test_gripper();
    test_collision();
    fflush(stdout);
    for (int i = 1; i < g_shards; i++) {
        int st = 1;
        if (child[i] == -1 || _cwait(&st, child[i], 0) == -1) st = 1;
        CHECK(st == 0, "część %d biblioteki modeli: błędy powyżej", i + 1);
    }
    printf("\nWYNIK: %d sprawdzeń OK, %d błędów\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
