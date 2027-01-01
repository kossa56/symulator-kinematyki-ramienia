/* Część app.c: stanowisko robota – symulacja chwytania, kolizje, zakładka „Stanowisko”. */

static void obj_mesh_free(int i) {
    if (A.objMesh[i].ok) UnloadMesh(A.objMesh[i].mesh);
    memset(&A.objMesh[i], 0, sizeof A.objMesh[i]);
    colmesh_free(A.cell.o[i].mesh);
    A.cell.o[i].mesh = NULL;
}

/* wczytuje siatkę obiektu OBJ_MESH i wyznacza gabaryt */
static int obj_mesh_load(int i) {
    CellObj *o = &A.cell.o[i];
    if (!stl_load(o->file, &A.objMesh[i])) { status(2, "%s", A.objMesh[i].err); return 0; }
    float s = (float)o->scale;
    o->mesh = stl_colmesh(&A.objMesh[i], MatrixScale(s, s, s));
    if (!o->mesh) return 0;
    const BvhNode *b = &o->mesh->node[0];
    o->size = v3(b->hi[0] - b->lo[0], b->hi[1] - b->lo[1], b->hi[2] - b->lo[2]);
    o->center = v3((b->hi[0] + b->lo[0]) / 2, (b->hi[1] + b->lo[1]) / 2, (b->hi[2] + b->lo[2]) / 2);
    return 1;
}

static void cell_clear(void) {
    for (int i = 0; i < A.cell.n; i++) obj_mesh_free(i);
    cell_init(&A.cell);
    A.objSel = -1;
}

static void obj_delete(int i) {
    obj_mesh_free(i);
    memmove(&A.objMesh[i], &A.objMesh[i + 1], sizeof(StlMesh) * (MAX_OBJ - i - 1));
    memset(&A.objMesh[MAX_OBJ - 1], 0, sizeof(StlMesh));
    cell_remove(&A.cell, i);
    if (A.objSel >= A.cell.n) A.objSel = A.cell.n - 1;
}

static void scan_start(void) { A.scanK = A.traj.n > 1 && A.colOn ? 0 : -1; A.nscan = 0; A.scanText[0] = 0; }

/* zdarzenia chwytania dla bieżącej trajektorii, zaczynając od obecnego stanu stanowiska */
static void sim_rebuild(void) {
    cellsim_build(&A.sim, &A.cell, &A.rob, &A.traj);
    scan_start();
}

/* zmiana układu stanowiska: wszystkie obiekty wracają na pozycje początkowe */
static void cell_edited(void) {
    cell_reset(&A.cell);
    if (A.traj.n > 1) sim_rebuild();
}

static unsigned long long state_hash(void) {
    unsigned long long h = 1469598103934665603ULL;
#define MIX(p, n) for (size_t i_ = 0; i_ < (n) / 4; i_++) h = (h ^ ((const unsigned *)(p))[i_]) * 1099511628211ULL
    MIX(A.q, sizeof A.q);
    MIX(&A.grip, sizeof A.grip);
    MIX(&A.copt, sizeof A.copt);
    MIX(&A.cell.held, sizeof A.cell.held);
    MIX(&A.crVer, sizeof A.crVer);
    for (int i = 0; i < A.cell.n; i++) { MIX(&A.cell.o[i].T, sizeof(M4)); MIX(&A.cell.o[i].size, sizeof(V3)); MIX(&A.cell.o[i].kind, 2 * sizeof(int)); }
#undef MIX
    return h;
}

/* wołane raz na klatkę po ustaleniu konfiguracji robota */
static void update_cell(int fromTraj) {
    M4 tcp = robot_fk_tcp(&A.rob, A.q);
    if (fromTraj) {
        static Cell st;
        cellsim_state(&A.sim, A.playT, tcp, &st);
        for (int i = 0; i < A.cell.n && i < st.n; i++) A.cell.o[i].T = st.o[i].T;
        A.cell.held = st.held; A.cell.rel = st.rel;
    } else {
        if (A.gripPrev >= 0.5f && A.grip < 0.5f) {
            int i = cell_grab(&A.cell, tcp, grab_tol(&A.rob));
            if (i >= 0) status(0, "Chwycono: %s", A.cell.o[i].name);
        } else if (A.gripPrev < 0.5f && A.grip >= 0.5f) cell_release(&A.cell);
        cell_follow(&A.cell, tcp);
    }
    A.gripPrev = A.grip;
    if (!A.colOn) { A.nhit = 0; A.hitMask = 0; A.colHash = 0; return; }
    unsigned long long h = state_hash();
    if (h != A.colHash) {
        A.colHash = h;
        int was = A.nhit;
        A.nhit = cell_check(&A.cr, &A.rob, A.q, A.grip, &A.cell, &A.copt, A.hits, MAX_HITS);
        A.hitMask = 0;
        for (int i = 0; i < A.nhit; i++) {
            if (A.hits[i].link >= 0) A.hitMask |= 1u << A.hits[i].link;
            if (A.hits[i].self) A.hitMask |= 1u << A.hits[i].other;
        }
        if (A.nhit && !was) {
            char t[120];
            hit_text(&A.hits[0], &A.cell, &A.rob, t, sizeof t);
            if (A.colStop && A.playing) { A.playing = 0; snprintf(A.pendAlarm, sizeof A.pendAlarm, "STOP: kolizja"); }
            status(2, "Kolizja: %s", t);
        }
    }
    /* przegląd całej trajektorii w tle, kilka ms na klatkę */
    if (A.scanK >= 0) {
        static Cell st;
        double t0 = plat_time();
        int step = A.traj.n / 1500 + 4;
        while (A.scanK < A.traj.n && plat_time() - t0 < 0.006) {
            const Sample *s = &A.traj.s[A.scanK];
            ColHit hit[MAX_HITS];
            cellsim_state(&A.sim, s->t, robot_fk_tcp(&A.rob, s->q), &st);
            if (cell_check(&A.cr, &A.rob, s->q, s->grip, &st, &A.copt, hit, MAX_HITS)) {
                if (!A.nscan) {
                    char t[120];
                    hit_text(&hit[0], &st, &A.rob, t, sizeof t);
                    if (s->line > 0) snprintf(A.scanText, sizeof A.scanText, "Kolizja w %.2f s (linia %d): %s", s->t, s->line, t);
                    else snprintf(A.scanText, sizeof A.scanText, "Kolizja w %.2f s: %s", s->t, t);
                }
                if (A.nscan < MAX_SCAN) A.scanT[A.nscan++] = (float)s->t;
            }
            A.scanK += step;
        }
        if (A.scanK >= A.traj.n) { A.scanK = -1; if (!A.nscan) snprintf(A.scanText, sizeof A.scanText, "Trajektoria bez kolizji"); }
    }
}

/* szczęki nie wnikają w trzymany detal */
static int robot_held(void);
static float shown_grip(void) {
    /* serwo zamyka lub otwiera chwytak w 0,3 s; E-STOP zatrzymuje je w miejscu */
    static float s = 1;
    float tg = (float)cell_grip(&A.cell, &A.rob, robot_fk_tcp(&A.rob, A.q), A.grip), d = fminf(GetFrameTime(), 0.05f) / 0.3f;
    if (!robot_held()) s += Clamp(tg - s, -d, d);
    return s;
}

static void draw_cell(void) {
    for (int i = 0; i < A.cell.n; i++) {
        const CellObj *o = &A.cell.o[i];
        int hit = 0;
        for (int k = 0; k < A.nhit; k++) if (!A.hits[k].self && (A.hits[k].other == i || (A.hits[k].link < 0 && i == A.cell.held))) hit = 1;
        Color c = hit ? (Color){229, 57, 53, 255} : hexcol(o->color, 255);
        if (A.tab == TAB_CELL && i == A.objSel && !hit) c = ColorBrightness(c, 0.25f);
        V3 z = m4_col(o->T, 2), p = m4_pos(o->T);
        switch (o->kind) {
        case OBJ_BOX: draw_box(o->T, o->size, c); break;
        case OBJ_CYL: draw_cyl(v3_sub(p, v3_scale(z, o->size.z / 2)), v3_add(p, v3_scale(z, o->size.z / 2)), (float)o->size.x / 2, c); break;
        case OBJ_SPHERE: draw_sphere(p, (float)o->size.x / 2, c); break;
        default: draw_stl(&A.objMesh[i], o->T, (float)o->scale, c);
        }
    }
}

/* ------------------------------------------------------------------ pliki */
static void cell_save_as(void) {
    char path[520] = "stanowisko.cela";
    if (!plat_file_dialog(1, "Zapisz stanowisko", "Stanowisko (*.cela)|*.cela", "cela", path, sizeof path)) return;
    if (cell_save(path, &A.cell, &A.rob, A.pts, A.npts, A.ed.buf)) status(0, "Zapisano stanowisko: %s", path);
    else status(2, "Nie można zapisać %s", path);
}

static void cell_open(const char *path) {
    static Cell c;
    static CellFile f;
    TeachPoint pts[MAX_POINTS];
    int np = 0, ri = -1;
    char err[200];
    if (!cell_load(path, &c, &f, pts, &np, err, sizeof err)) { status(2, "%s", err); return; }
    if (strcmp(f.robot, A.rob.name)) {
        for (int i = 0; i < A.nlib && ri < 0; i++) if (!strcmp(A.lib[i].name, f.robot)) ri = i;
        if (ri < 0) { status(2, "W bibliotece nie ma robota „%s” z tego stanowiska", f.robot); return; }
        set_robot(&A.lib[ri]);
    }
    int own = 0;
    for (int i = 0; i < A.rob.nMesh; i++) own |= A.rob.mesh[i].hasGripperMove;
    if (f.hasGripper && !own) fit_gripper(f.stroke / 1000, f.len / 1000);
    cell_clear();
    A.cell = c;
    int bad = 0;
    for (int i = 0; i < A.cell.n; i++) if (A.cell.o[i].kind == OBJ_MESH && !obj_mesh_load(i)) bad++;
    for (int k = 0; k < np; k++) for (int i = 0; i < A.rob.n; i++) pts[k].q[i] = from_disp(i, pts[k].q[i]);
    memcpy(A.pts, pts, sizeof(TeachPoint) * np);
    A.npts = np;
    ted_set(&A.ed, f.program);
    traj_clear(&A.traj);
    if (!bad) status(0, "Wczytano stanowisko: %d obiektów, %d punktów", A.cell.n, np);
}

static void run_demo(void) {
    static char src[4096];
    int np = 0;
    TeachPoint pts[MAX_POINTS];
    static Cell c;
    BeginDrawing(); /* krótki komunikat na czas szukania układu */
    DrawRectangle(0, 0, GetScreenWidth(), GetScreenHeight(), (Color){255, 255, 255, 150});
    ui_text("Szukam układu stanowiska bez kolizji…", A.view.width / 2 - 130, A.view.height / 2, COL_TEXT);
    EndDrawing();
    cell_init(&c);
    if (!cell_demo(&A.rob, &A.cr, &c, &A.lim, pts, &np, src, sizeof src)) { A.crVer++; status(2, "Nie znaleziono układu paletyzacji dla tego robota"); return; }
    A.crVer++;
    cell_clear();
    A.cell = c;
    memcpy(A.pts, pts, sizeof(TeachPoint) * np);
    A.npts = np;
    ted_set(&A.ed, src);
    memcpy(A.q, A.rob.qHome, sizeof A.q);
    A.grip = A.gripPrev = 1;
    A.tab = TAB_PROG;
    run_program();
}

/* ------------------------------------------------------------------ zakładka */
static void obj_new(int kind, int movable) {
    double s = clampd(A.rob.reach * (movable ? 0.05 : 0.2), 0.01, 0.6);
    V3 p = m4_pos(robot_fk_tcp(&A.rob, A.q));
    char nm[32];
    snprintf(nm, sizeof nm, "%s %d", movable ? "Detal" : "Przeszkoda", A.cell.n + 1);
    CellObj *o = cell_add(&A.cell, kind, movable, v3(s, s, s), m4_trans(p.x, p.y, s / 2), movable ? 0xf59e0b : 0x94a3b8, nm);
    if (!o) { status(2, "Stanowisko mieści najwyżej %d obiektów", MAX_OBJ); return; }
    A.objSel = A.cell.n - 1;
    cell_edited();
}

static int num_row(const char *lbl, double *v, const char *nm[3], int n, int id) {
    int ch = 0;
    label(lbl, px, py);
    for (int k = 0; k < n; k++) {
        ui_text_small(nm[k], px + 118 + k * 130, py + 5, COL_MUTED);
        ch |= ui_num((Rectangle){px + 150 + k * 130, py, 84, 24}, &v[k], "%.1f", 5, id + k);
    }
    py += 30;
    return ch;
}

static void tab_cell(void) {
    sec("Stanowisko");
    if (btn(px, py, 170, "Demo: paletyzacja")) { A.demoReq = 1; }
    if (btn(px + 178, py, 110, "Otwórz…")) {
        char path[520] = "";
        if (plat_file_dialog(0, "Otwórz stanowisko", "Stanowisko (*.cela)|*.cela", NULL, path, sizeof path)) cell_open(path);
    }
    if (btn(px + 296, py, 110, "Zapisz…")) cell_save_as();
    if (btn(px + 414, py, 110, "Wyczyść")) { cell_clear(); if (A.traj.n > 1) sim_rebuild(); }
    py += 32;
    ui_text_small("Plik .cela zapisuje robota, chwytak, obiekty, punkty i program.", px, py, COL_MUTED);
    py += 20;

    sec("Chwytak");
    int own = 0;
    for (int i = 0; i < A.rob.nMesh; i++) own |= A.rob.mesh[i].hasGripperMove;
    if (own) { ui_text_small("Robot ma własny chwytak w modelu.", px, py, COL_MUTED); py += 22; }
    else {
        double st = A.rob.gripStroke * 1000, ln = A.rob.gripLength * 1000;
        int has = A.rob.hasGripper;
        if (btn(px, py, 170, has ? "Zdejmij chwytak" : "Załóż chwytak")) {
            double s = clampd(A.rob.reach * 0.05, 0.012, 0.09);
            fit_gripper(has ? 0 : s * 1.5, s * 1.4);
        } else if (has) {
            label("rozwarcie [mm]", px + 184, py);
            int c1 = ui_num((Rectangle){px + 280, py, 60, 24}, &st, "%.0f", 5, 6000);
            label("długość [mm]", px + 354, py);
            c1 |= ui_num((Rectangle){px + 446, py, 60, 24}, &ln, "%.0f", 5, 6001);
            if (c1) fit_gripper(fmax(1, st) / 1000, fmax(5, ln) / 1000);
        }
        py += 32;
        ui_text_small("Założenie chwytaka przesuwa TCP na końce palców.", px, py, COL_MUTED);
        py += 20;
    }

    sec("Obiekty");
    if (btn(px, py, 126, "+ skrzynka")) obj_new(OBJ_BOX, 0);
    if (btn(px + 132, py, 126, "+ walec")) obj_new(OBJ_CYL, 0);
    if (btn(px + 264, py, 126, "+ detal")) obj_new(OBJ_BOX, 1);
    if (btn(px + 396, py, 128, "+ plik STL…")) {
        char path[520] = "";
        if (plat_file_dialog(0, "Dodaj siatkę STL [mm]", "Siatka STL (*.stl)|*.stl", NULL, path, sizeof path)) {
            if (strlen(path) >= sizeof A.cell.o[0].file) status(2, "Za długa ścieżka pliku");
            else {
                obj_new(OBJ_MESH, 0);
                int i = A.cell.n - 1;
                snprintf(A.cell.o[i].file, sizeof A.cell.o[i].file, "%s", path);
                if (!obj_mesh_load(i)) obj_delete(i);
                cell_edited();
            }
        }
    }
    py += 34;
    if (!A.cell.n) { ui_text_small("Brak obiektów. Dodaj przeszkodę lub detal albo uruchom demo.", px, py, COL_MUTED); py += 22; }
    for (int i = 0; i < A.cell.n; i++) {
        CellObj *o = &A.cell.o[i];
        Rectangle r = {px, py, pw, 24};
        if (i == A.objSel) DrawRectangleRec(r, (Color){224, 235, 253, 255});
        else if (ui_mouse_in(r)) DrawRectangleRec(r, (Color){236, 239, 243, 255});
        DrawRectangle((int)px + 6, (int)py + 6, 12, 12, hexcol(o->color, 255));
        ui_text_small(o->name, px + 26, py + 4, COL_TEXT);
        V3 p = m4_pos(o->T);
        char t[120];
        snprintf(t, sizeof t, "%s%s", o->movable ? "detal" : "przeszkoda", i == A.cell.held ? ", w chwytaku" : "");
        ui_text_small(t, px + 200, py + 4, COL_MUTED);
        snprintf(t, sizeof t, "%.0f, %.0f, %.0f mm", p.x * 1000, p.y * 1000, p.z * 1000);
        ui_text_small(t, px + 350, py + 4, COL_MUTED);
        if (ui_clicked(r)) A.objSel = i;
        py += 24;
    }
    if (A.objSel >= 0 && A.objSel < A.cell.n) {
        CellObj *o = &A.cell.o[A.objSel];
        sec("Wybrany obiekt");
        label("nazwa", px, py);
        ui_textfield((Rectangle){px + 118, py, 200, 24}, o->name, sizeof o->name, 6010 + A.objSel);
        if (btn(px + 330, py - 1, 92, "Powiel")) {
            CellObj c = *o;
            c.home.m[3] += c.size.x * 1.3;
            CellObj *n = cell_add(&A.cell, c.kind, c.movable, c.size, c.home, c.color, c.name);
            if (n) {
                n->scale = c.scale; memcpy(n->file, c.file, sizeof c.file);
                A.objSel = A.cell.n - 1;
                if (c.kind == OBJ_MESH) obj_mesh_load(A.objSel);
                cell_edited();
            }
            o = &A.cell.o[A.objSel];
        }
        if (btn(px + 430, py - 1, 94, "Usuń")) { obj_delete(A.objSel); cell_edited(); return; }
        py += 32;
        const char *xyz[3] = {"X", "Y", "Z"}, *rpy[3] = {"R", "P", "Y"};
        V3 p = m4_pos(o->home), e = r_to_rpy(m4_rot(o->home));
        double v[3] = {p.x * 1000, p.y * 1000, p.z * 1000}, a[3] = {e.x / DEG, e.y / DEG, e.z / DEG}, s[3] = {o->size.x * 1000, o->size.y * 1000, o->size.z * 1000};
        int id = 6100 + A.objSel * 12, ch = 0;
        ch |= num_row("środek [mm]", v, xyz, 3, id);
        ch |= num_row("obrót [°]", a, rpy, 3, id + 3);
        if (o->kind == OBJ_BOX) ch |= num_row("wymiary [mm]", s, xyz, 3, id + 6);
        else if (o->kind == OBJ_CYL) {
            const char *dh[3] = {"⌀", "h", ""};
            double w[2] = {s[0], s[2]};
            ch |= num_row("wymiary [mm]", w, dh, 2, id + 6);
            s[0] = s[1] = w[0]; s[2] = w[1];
        }
        if (ch) {
            o->home = m4_xyz_rpy(v3(v[0] / 1000, v[1] / 1000, v[2] / 1000), v3(a[0] * DEG, a[1] * DEG, a[2] * DEG));
            if (o->kind != OBJ_MESH) o->size = v3(fmax(1, s[0]) / 1000, fmax(1, s[1]) / 1000, fmax(1, s[2]) / 1000);
            cell_edited();
        }
        bool mv = o->movable;
        GuiCheckBox((Rectangle){px + 118, py + 2, 18, 18}, "detal (można chwycić)", &mv);
        if (mv != (o->movable != 0)) { o->movable = mv; cell_edited(); }
        static const unsigned pal[8] = {0x94a3b8, 0xb08968, 0x64748b, 0xef4444, 0xf59e0b, 0x10b981, 0x3b82f6, 0x8b5cf6};
        for (int k = 0; k < 8; k++) {
            Rectangle r = {px + 330 + k * 24, py + 1, 20, 20};
            DrawRectangleRec(r, hexcol(pal[k], 255));
            if (o->color == pal[k]) DrawRectangleLinesEx(r, 2, COL_TEXT);
            if (ui_clicked(r)) o->color = pal[k];
        }
        py += 28;
        ui_text_small("Strzałki gizma w widoku 3D przesuwają wybrany obiekt.", px, py, COL_MUTED);
        py += 20;
    }

    sec("Kolizje");
    bool fl = A.copt.floor, se = A.copt.self, was = A.colOn;
    GuiCheckBox((Rectangle){px, py, 18, 18}, "wykrywaj kolizje", &A.colOn);
    GuiCheckBox((Rectangle){px + 180, py, 18, 18}, "z podłogą", &fl);
    GuiCheckBox((Rectangle){px + 320, py, 18, 18}, "robota z samym sobą", &se);
    py += 28;
    GuiCheckBox((Rectangle){px, py, 18, 18}, "zatrzymaj ruch przy kolizji", &A.colStop);
    double mg = A.copt.margin * 1000;
    label("odstęp bezpieczeństwa [mm]", px + 250, py - 3);
    int ch = ui_num((Rectangle){px + 440, py - 3, 60, 24}, &mg, "%.0f", 1, 6050);
    if (ch || fl != (A.copt.floor != 0) || se != (A.copt.self != 0) || was != A.colOn) {
        A.copt.floor = fl; A.copt.self = se; A.copt.margin = clampd(mg, 0, 500) / 1000;
        if (A.traj.n > 1) scan_start();
    }
    py += 30;
    if (!A.colOn) ui_text_small("Wykrywanie wyłączone.", px, py, COL_MUTED);
    else if (!A.nhit) ui_text_small("Bieżąca poza: brak kolizji.", px, py, COL_GOOD);
    for (int i = 0; i < A.nhit && i < 6; i++) {
        char t[140], b[120];
        hit_text(&A.hits[i], &A.cell, &A.rob, b, sizeof b);
        snprintf(t, sizeof t, "Kolizja: %s", b);
        ui_text_small(t, px, py, COL_BAD);
        py += 18;
    }
    if (!A.nhit) py += 18;
    if (A.colOn && A.traj.n > 1) {
        ui_text_small(A.scanK >= 0 ? "Sprawdzam trajektorię…" : A.scanText, px, py, A.scanK >= 0 ? COL_MUTED : A.nscan ? COL_BAD : COL_GOOD);
        py += 20;
    }
}
