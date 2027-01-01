/* Część app.c: teach pendant (pływający panel uczenia robota). */
#define PEND_W 316
#define PEND_H 566
#define PC_BODY ((Color){52, 58, 68, 255})
#define PC_KEY ((Color){84, 93, 107, 255})
#define PC_ON ((Color){37, 99, 235, 255})
#define PC_TXT ((Color){241, 245, 249, 255})
#define PC_LCD ((Color){214, 232, 214, 255})
#define PC_INK ((Color){20, 48, 32, 255})

static const double PEND_SPEED[] = {1, 5, 10, 25, 50, 75, 100};

static Rectangle pend_rect(void) {
    A.pendPos.x = Clamp(A.pendPos.x, 0, fmaxf(0, A.view.width - PEND_W));
    A.pendPos.y = Clamp(A.pendPos.y, A.view.y, fmaxf(A.view.y, A.view.y + A.view.height - PEND_H));
    return (Rectangle){A.pendPos.x, A.pendPos.y, PEND_W, PEND_H};
}
static int over_pendant(void) { return A.pendOpen && (A.pendDrag || CheckCollisionPointRec(GetMousePosition(), pend_rect())); }

static void pend_alarm(const char *t) { snprintf(A.pendAlarm, sizeof A.pendAlarm, "%s", t); }
static int robot_held(void) { return A.estop || !A.servo; }
static void robot_hold(int estop) {
    if (estop) { A.estop = 1; pend_alarm("E-STOP"); }
    A.servo = 0;
    A.playing = 0;
    memcpy(A.holdQ, A.q, sizeof A.holdQ);
    A.holdGrip = A.grip;
}

/* wstawia instrukcję pod linią widoczną na pendancie: ostatnio wykonaną, a gdy jej nie ma – pod kursorem */
static void prog_insert(const char *line) {
    TextEd *e = &A.ed;
    if (A.execLine > 0) {
        int k = 0;
        for (int l = 1; l < A.execLine && k < e->len; k++) l += e->buf[k] == '\n';
        e->cur = k;
        A.execLine = 0;
    }
    int c = e->cur;
    while (c < e->len && e->buf[c] != '\n') c++;
    size_t cap = (size_t)e->len + strlen(line) + 3;
    char *b = (char *)malloc(cap);
    int empty = e->len == 0;
    snprintf(b, cap, "%.*s%s%s%s", c, e->buf, empty ? "" : "\n", line, e->buf + c);
    int cur = c + (empty ? 0 : 1) + (int)strlen(line), sc = e->scroll;
    ted_set(e, b);
    e->cur = cur;
    e->scroll = sc;
    free(b);
}

static void pend_record(int linear) {
    char nm[32], ln[64];
    int n = 1, used = 1;
    while (used) {
        snprintf(nm, sizeof nm, "p%d", n++);
        used = 0;
        for (int k = 0; k < A.npts; k++) if (!_stricmp(A.pts[k].name, nm)) used = 1;
    }
    if (A.npts >= MAX_POINTS) { pend_alarm("Brak miejsca na punkty"); return; }
    TeachPoint *p = &A.pts[A.npts++];
    memset(p, 0, sizeof *p);
    snprintf(p->name, sizeof p->name, "%s", nm);
    memcpy(p->q, A.q, sizeof p->q);
    snprintf(ln, sizeof ln, "%s %s", linear ? "LMOVE" : "JMOVE", nm);
    prog_insert(ln);
    status(0, "Zapisano punkt %s i instrukcję %s", nm, ln);
}

/* czy przeliczona trajektoria odpowiada programowi, a robot stoi na niej */
static int prog_current(void) {
    if (!A.trajFromProgram || A.traj.n < 2 || prog_hash() != A.progHash) return 0;
    double q[MAXJ], d = 0;
    traj_sample_at(&A.traj, A.playT, q, NULL);
    for (int i = 0; i < A.rob.n; i++) d = fmax(d, fabs(q[i] - A.q[i]));
    return d < 1e-3;
}

static int pend_ready(void) {
    if (A.estop) { pend_alarm("Zwolnij E-STOP"); return 0; }
    if (!A.servo) { pend_alarm("Włącz silniki (MOTOR)"); return 0; }
    return 1;
}

static void pend_step(int dir) {
    if (!pend_ready()) return;
    if (!prog_current()) {
        if (dir < 0) { pend_alarm("Najpierw wykonaj krok w przód"); return; }
        run_program();
        A.playing = 0;
        if (A.pres->nerr) { char t[80]; snprintf(t, sizeof t, "Błąd w linii %d", A.pres->err[0].line); pend_alarm(t); return; }
    }
    const Traj *T = &A.traj;
    int k = 0;
    if (dir > 0) {
        while (k < T->n && T->s[k].t <= A.playT + 1e-6) k++;
        if (k >= T->n) { pend_alarm("Koniec programu"); return; }
        while (k + 1 < T->n && T->s[k + 1].line == T->s[k].line) k++;
    } else {
        k = T->n - 1;
        while (k > 0 && T->s[k].t >= A.playT - 1e-6) k--;
        if (k <= 0 && A.playT < 1e-6) { pend_alarm("Początek programu"); return; }
        int line = T->s[k].line;
        while (k > 0 && T->s[k].line == line) k--;
    }
    A.stepStop = T->s[k].t;
    A.stepping = 1;
    A.playDir = dir;
    A.playing = 1;
}

/* JOG ciągły: k – numer osi / kierunku, dir ±1; prędkość narasta płynnie i w trybie TEACH nie przekracza 250 mm/s */
static void pend_jog(const int dirs[MAXJ]) {
    Robot *r = &A.rob;
    double dt = fmin(GetFrameTime(), 0.05), ov = PEND_SPEED[A.pendSpeed] / 100;
    int any = 0, jn = A.pendCoord == 0 ? r->n : 6;
    double vmax[MAXJ];
    for (int i = 0; i < MAXJ; i++) {
        vmax[i] = i >= jn ? 1 : A.pendCoord == 0 ? r->L[i].vmax * 0.5 * ov : i < 3 ? 0.25 * ov : 60 * DEG * ov;
        double tg = i < jn ? dirs[i] * vmax[i] : 0, dv = vmax[i] * dt / 0.2;
        A.jogV[i] += clampd(tg - A.jogV[i], -dv, dv);
        if (fabs(A.jogV[i]) > 1e-9) any = 1; else A.jogV[i] = 0;
    }
    if (!any) return;
    A.playing = 0;
    if (A.pendCoord == 0) {
        MN J = robot_jacobian(r, A.q, NULL);
        double v[3] = {0}, sp, k = 1;
        for (int a = 0; a < 3; a++) for (int i = 0; i < r->n; i++) v[a] += J.a[a][i] * A.jogV[i];
        sp = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (sp > 0.25) k = 0.25 / sp;
        for (int i = 0; i < r->n; i++) {
            double q = A.q[i] + A.jogV[i] * dt * k, c = clampd(q, r->L[i].qlim[0], r->L[i].qlim[1]);
            if (c != q && dirs[i]) { char t[80]; snprintf(t, sizeof t, "Ograniczenie osi J%d", i + 1); pend_alarm(t); A.jogV[i] = 0; }
            A.q[i] = c;
        }
        return;
    }
    M4 T = robot_fk_tcp(r, A.q), Tn;
    V3 w = v3(A.jogV[3], A.jogV[4], A.jogV[5]);
    double wn = v3_norm(w);
    M3 R = wn > 1e-12 ? m3_rotaxis(v3_scale(w, 1 / wn), wn * dt) : m3_identity();
    V3 d = v3(A.jogV[0] * dt, A.jogV[1] * dt, A.jogV[2] * dt);
    if (A.pendCoord == 2) Tn = m4_mul(T, m4_from_rp(R, d));
    else Tn = m4_from_rp(m3_mul(R, m4_rot(T)), v3_add(m4_pos(T), d));
    IKRes ik = solve_ik(r, Tn, A.q, IK_AUTO, 60);
    double jump = 0;
    for (int i = 0; i < r->n; i++) jump = fmax(jump, fabs(ik.q[i] - A.q[i]));
    if (ik.ok && jump < 0.35) memcpy(A.q, ik.q, sizeof A.q);
    else { pend_alarm(ik.ok ? "Osobliwość – użyj JOG osi" : "Poza zasięgiem lub zakresem osi"); memset(A.jogV, 0, sizeof A.jogV); }
}

/* klawisz pendanta; zwraca 1 w chwili naciśnięcia, *held = przytrzymany */
static int pend_key(Rectangle r, const char *t, Color c, int id, int *held) {
    int in = ui_mouse_in(r), press = in && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
    if (press) A.pendHeld = id;
    int h = A.pendHeld == id && in && IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    DrawRectangleRounded((Rectangle){r.x, r.y + 2, r.width, r.height}, 0.25f, 5, (Color){28, 32, 39, 255});
    if (h) r.y += 1;
    DrawRectangleRounded(r, 0.25f, 5, h ? ColorBrightness(c, -0.25f) : in ? ColorBrightness(c, 0.12f) : c);
    float w = ui_text_small_w(t);
    ui_text_small(t, r.x + (r.width - w) / 2, r.y + (r.height - 18) / 2, PC_TXT);
    if (held) *held = h;
    return press;
}

static void pend_logic_and_draw(void) {
    int dirs[MAXJ] = {0};
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) A.pendHeld = 0;
    if (!A.pendOpen) return;
    Rectangle b = pend_rect();
    Vector2 m = GetMousePosition();
    Rectangle bar = {b.x, b.y, b.width - 34, 28};
    if (ui_clicked(bar)) A.pendDrag = 1;
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) A.pendDrag = 0;
    if (A.pendDrag) { Vector2 d = GetMouseDelta(); A.pendPos.x += d.x; A.pendPos.y += d.y; b = pend_rect(); }
    float x = b.x + 12, y = b.y + 32, w = b.width - 24;
    DrawRectangleRounded((Rectangle){b.x + 3, b.y + 4, b.width, b.height}, 0.06f, 8, (Color){0, 0, 0, 60});
    DrawRectangleRounded(b, 0.06f, 8, PC_BODY);
    ui_text_small("TEACH PENDANT", b.x + 12, b.y + 7, (Color){203, 213, 225, 255});
    if (pend_key((Rectangle){b.x + b.width - 30, b.y + 5, 22, 20}, "×", PC_KEY, 1, NULL)) A.pendOpen = false;

    /* tryb, silniki, E-STOP */
    if (pend_key((Rectangle){x, y + 4, 66, 28}, "TEACH", A.pendMode == 0 ? PC_ON : PC_KEY, 2, NULL)) { A.pendMode = 0; A.playing = 0; }
    if (pend_key((Rectangle){x + 70, y + 4, 66, 28}, "REPEAT", A.pendMode == 1 ? PC_ON : PC_KEY, 3, NULL)) A.pendMode = 1;
    if (pend_key((Rectangle){x + 146, y + 4, 72, 28}, "MOTOR", A.servo ? (Color){22, 130, 66, 255} : PC_KEY, 4, NULL)) {
        if (A.estop) pend_alarm("Zwolnij E-STOP");
        else if (A.servo) robot_hold(0);
        else { A.servo = 1; A.pendAlarm[0] = 0; }
    }
    Vector2 ec = {b.x + b.width - 38, y + 19};
    int eh = !g_uiBlocked && CheckCollisionPointCircle(m, ec, 21);
    DrawCircleV(ec, 24, (Color){234, 179, 8, 255});
    DrawCircleV(ec, A.estop ? 17 : 20, A.estop ? (Color){127, 29, 29, 255} : eh ? (Color){239, 68, 68, 255} : (Color){220, 38, 38, 255});
    ui_text_small("STOP", ec.x - ui_text_small_w("STOP") / 2, ec.y - 9, PC_TXT);
    if (eh && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        if (A.estop) { A.estop = 0; pend_alarm("Włącz silniki (MOTOR)"); } else robot_hold(1);
    }
    y += 50;

    /* wyświetlacz */
    Rectangle lcd = {x, y, w, 132};
    DrawRectangleRounded((Rectangle){lcd.x - 3, lcd.y - 3, lcd.width + 6, lcd.height + 6}, 0.05f, 4, (Color){22, 26, 32, 255});
    DrawRectangleRec(lcd, PC_LCD);
    static const char *CN[] = {"OSIE", "BAZA", "NARZĘDZIE"};
    char t[160];
    float ly = y + 4;
    snprintf(t, sizeof t, "%s  %s  %.0f%%", A.pendMode ? "REPEAT" : "TEACH", CN[A.pendCoord], PEND_SPEED[A.pendSpeed]);
    ui_text_mono(t, x + 6, ly, PC_INK);
    ly += 19;
    M4 T = robot_fk_tcp(&A.rob, A.q);
    V3 p = m4_pos(T), e = r_to_rpy(m4_rot(T));
    if (A.pendCoord == 0) {
        for (int i = 0; i < A.rob.n; i++) {
            snprintf(t, sizeof t, "J%d%9.2f", i + 1, to_disp(i, A.q[i]));
            ui_text_mono(t, x + 6 + (i % 2) * 138, ly + (i / 2) * 17, PC_INK);
        }
    } else {
        double v[6] = {p.x * 1000, p.y * 1000, p.z * 1000, e.x / DEG, e.y / DEG, e.z / DEG};
        static const char *nm[6] = {"X", "Y", "Z", "R", "P", "Y"};
        for (int i = 0; i < 6; i++) {
            snprintf(t, sizeof t, "%s %9.2f", nm[i], v[i]);
            ui_text_mono(t, x + 6 + (i / 3) * 138, ly + (i % 3) * 17, PC_INK);
        }
    }
    ly += 17 * (A.rob.n > 6 && A.pendCoord == 0 ? 4 : 3) + 4;
    DrawLine((int)x + 4, (int)ly, (int)(x + w - 4), (int)ly, (Color){120, 150, 125, 255});
    ly += 3;
    /* linia programu: wykonywana albo z kursorem */
    int line = 1;
    if (A.execLine > 0) line = A.execLine; else for (int i = 0; i < A.ed.cur; i++) line += A.ed.buf[i] == '\n';
    const char *lp = A.ed.buf;
    for (int i = 1; i < line && lp; i++) { lp = strchr(lp, '\n'); if (lp) lp++; }
    while (lp && *lp == ' ') lp++;
    int ll = lp ? (int)strcspn(lp, "\n") : 0;
    BeginScissorMode((int)x, (int)y, (int)w, (int)lcd.height);
    snprintf(t, sizeof t, "%3d>%.*s", line, ll > 120 ? 120 : ll, lp ? lp : "");
    ui_text_mono(t, x + 6, ly, PC_INK);
    EndScissorMode();
    const char *al = A.pendAlarm[0] ? A.pendAlarm : A.nhit ? "KOLIZJA" : "";
    if (al[0]) {
        DrawRectangle((int)x, (int)(y + lcd.height - 20), (int)w, 20, (Color){185, 28, 28, 255});
        ui_text_small(al, x + 6, y + lcd.height - 19, PC_TXT);
    }
    y += lcd.height + 10;

    /* układ i prędkość */
    for (int k = 0; k < 3; k++) {
        static const char *cn[] = {"Osie", "Baza", "Narzędzie"};
        float bw = k == 2 ? 72 : 46;
        if (pend_key((Rectangle){x + k * 50, y, bw, 26}, cn[k], A.pendCoord == k ? PC_ON : PC_KEY, 10 + k, NULL)) { A.pendCoord = k; memset(A.jogV, 0, sizeof A.jogV); }
    }
    if (pend_key((Rectangle){x + 182, y, 28, 26}, "−", PC_KEY, 14, NULL) && A.pendSpeed > 0) A.pendSpeed--;
    snprintf(t, sizeof t, "%.0f%%", PEND_SPEED[A.pendSpeed]);
    ui_text_small(t, x + 237 - ui_text_small_w(t) / 2, y + 4, PC_TXT);
    if (pend_key((Rectangle){x + w - 28, y, 28, 26}, "+", PC_KEY, 15, NULL) && A.pendSpeed < 6) A.pendSpeed++;
    y += 34;

    /* JOG: przytrzymaj */
    static const char *cart[6] = {"X", "Y", "Z", "Rx", "Ry", "Rz"};
    int nj = A.pendCoord == 0 ? A.rob.n : 6, h;
    float rh = nj > 6 ? 27 : 32;
    for (int i = 0; i < nj; i++) {
        char lb[24];
        if (A.pendCoord == 0) snprintf(lb, sizeof lb, "J%d", i + 1); else snprintf(lb, sizeof lb, "%s", cart[i]);
        char a[32], c[32];
        snprintf(a, sizeof a, "%s −", lb); snprintf(c, sizeof c, "%s +", lb);
        pend_key((Rectangle){x, y, 92, rh - 5}, a, PC_KEY, 20 + 2 * i, &h); if (h) dirs[i] = -1;
        pend_key((Rectangle){x + w - 92, y, 92, rh - 5}, c, PC_KEY, 21 + 2 * i, &h); if (h) dirs[i] = 1;
        /* położenie w zakresie osi */
        Rectangle g = {x + 100, y + rh / 2 - 6, w - 200, 6};
        if (A.pendCoord == 0) {
            const Link *L = &A.rob.L[i];
            float f = (float)((A.q[i] - L->qlim[0]) / fmax(1e-9, L->qlim[1] - L->qlim[0]));
            DrawRectangleRounded(g, 1, 4, (Color){30, 35, 43, 255});
            DrawCircleV((Vector2){g.x + g.width * f, g.y + 3}, 5, f < 0.03 || f > 0.97 ? (Color){248, 113, 113, 255} : (Color){147, 197, 253, 255});
        }
        y += rh;
    }
    y += 5;

    /* nagrywanie i chwytak */
    float kw = (w - 18) / 4;
    int rec = A.pendMode == 0;
    if (pend_key((Rectangle){x, y, kw, 28}, "+JMOVE", PC_KEY, 40, NULL)) { if (rec) pend_record(0); else pend_alarm("Nagrywanie tylko w TEACH"); }
    if (pend_key((Rectangle){x + kw + 6, y, kw, 28}, "+LMOVE", PC_KEY, 41, NULL)) { if (rec) pend_record(1); else pend_alarm("Nagrywanie tylko w TEACH"); }
    for (int k = 0; k < 2; k++)
        if (pend_key((Rectangle){x + (2 + k) * (kw + 6), y, kw, 28}, k ? "Zamknij" : "Otwórz", (A.grip < 0.5f) == k ? PC_ON : PC_KEY, 42 + k, NULL) && pend_ready()) {
            A.playing = 0;
            A.grip = k ? 0 : 1;
            if (rec && (IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL))) prog_insert(k ? "CLOSEI" : "OPENI");
        }
    y += 35;

    /* wykonanie */
    if (pend_key((Rectangle){x, y, kw, 32}, "|< krok", PC_KEY, 50, NULL)) pend_step(-1);
    if (pend_key((Rectangle){x + kw + 6, y, kw, 32}, "krok >|", PC_KEY, 51, NULL)) pend_step(1);
    if (pend_key((Rectangle){x + 2 * (kw + 6), y, kw, 32}, "HOLD", (Color){180, 83, 9, 255}, 52, NULL)) A.playing = 0;
    if (pend_key((Rectangle){x + 3 * (kw + 6), y, kw, 32}, "RUN", (Color){22, 130, 66, 255}, 53, NULL) && pend_ready()) {
        A.pendAlarm[0] = 0;
        if (A.pendMode == 0) pend_alarm("RUN działa w trybie REPEAT");
        else if (prog_current() && A.playT < traj_duration(&A.traj) - 1e-6) A.playing = 1;
        else run_program();
    }
    y += 40;
    ui_text_small("klawisze 1–6: oś +, Shift: oś −, Ctrl+chwytak: nagraj", x, y, (Color){160, 172, 188, 255});

    /* klawiatura */
    if (!ui_editing() && !A.ed.focused && !g_uiBlocked)
        for (int i = 0; i < nj; i++)
            if (IsKeyDown(KEY_ONE + i)) dirs[i] = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT) ? -1 : 1;
    int any = 0;
    for (int i = 0; i < nj; i++) any |= dirs[i];
    if (any) {
        if (A.pendMode == 1) { pend_alarm("JOG działa w trybie TEACH"); memset(dirs, 0, sizeof dirs); }
        else if (!pend_ready()) memset(dirs, 0, sizeof dirs);
        else if (!A.pendJogging) A.pendAlarm[0] = 0;
    }
    A.pendJogging = any;
    if (!robot_held()) pend_jog(dirs);
}
