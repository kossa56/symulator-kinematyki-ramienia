#include "ui.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

Font g_font, g_fontSmall, g_fontMono;
int g_uiBlocked = 0;
int g_wheelFields = 1;
static float g_fs = 18, g_fss = 15, g_fsm = 15;

/* Okabe–Ito (bezpieczna dla daltonistów), w stałej kolejności */
const Color SERIES[8] = {{0, 114, 178, 255}, {230, 159, 0, 255}, {0, 158, 115, 255}, {204, 121, 167, 255},
                         {86, 180, 233, 255}, {213, 94, 0, 255}, {77, 77, 77, 255}, {160, 120, 40, 255}};

static Font load_font(const char *const *paths, int n, int size) {
    static int cps[512];
    static int ncp = 0;
    if (!ncp) {
        for (int c = 32; c < 127; c++) cps[ncp++] = c;
        const char *extra = "ąćęłńóśźżĄĆĘŁŃÓŚŹŻ°±×·–—„”“…→←↑↓↔⌀≤≥≈≠√∞²³⁻¹θαλσωπφψβγδεκΔΣµ⁺∑ᵀ€§•●○⚠▾−₀₁₂₃₄₅₆₇ₙₜ¼½";
        int i = 0, len = (int)strlen(extra);
        while (i < len && ncp < 512) {
            int bytes = 0;
            int cp = GetCodepointNext(extra + i, &bytes);
            cps[ncp++] = cp;
            i += bytes > 0 ? bytes : 1;
        }
    }
    for (int i = 0; i < n; i++) {
        if (FileExists(paths[i])) {
            Font f = LoadFontEx(paths[i], size, cps, ncp);
            if (f.texture.id) {
                SetTextureFilter(f.texture, TEXTURE_FILTER_BILINEAR);
                return f;
            }
        }
    }
    return GetFontDefault();
}

void ui_load_fonts(void) {
    const char *sans[] = {"C:/Windows/Fonts/segoeui.ttf", "C:/Windows/Fonts/arial.ttf", "C:/Windows/Fonts/tahoma.ttf"};
    const char *mono[] = {"C:/Windows/Fonts/consola.ttf", "C:/Windows/Fonts/cour.ttf", "C:/Windows/Fonts/lucon.ttf"};
    g_font = load_font(sans, 3, (int)g_fs);
    g_fontSmall = load_font(sans, 3, (int)g_fss);
    g_fontMono = load_font(mono, 3, (int)g_fsm);
}

void ui_text(const char *t, float x, float y, Color c) { DrawTextEx(g_font, t, (Vector2){floorf(x), floorf(y)}, g_fs, 0, c); }
void ui_text_small(const char *t, float x, float y, Color c) { DrawTextEx(g_fontSmall, t, (Vector2){floorf(x), floorf(y)}, g_fss, 0, c); }
void ui_text_mono(const char *t, float x, float y, Color c) { DrawTextEx(g_fontMono, t, (Vector2){floorf(x), floorf(y)}, g_fsm, 0, c); }
float ui_text_w(const char *t) { return MeasureTextEx(g_font, t, g_fs, 0).x; }
float ui_text_small_w(const char *t) { return MeasureTextEx(g_fontSmall, t, g_fss, 0).x; }

float ui_text_wrap(const char *t, Rectangle r, Color c, int small) {
    Font f = small ? g_fontSmall : g_font;
    float fs = small ? g_fss : g_fs, lh = fs + 3, y = r.y;
    char line[512] = "", word[256];
    const char *p = t;
    while (*p) {
        int wl = 0;
        while (*p == ' ') p++;
        while (*p && *p != ' ' && *p != '\n' && wl < 255) word[wl++] = *p++;
        word[wl] = 0;
        char trial[800];
        snprintf(trial, sizeof trial, "%s%s%s", line, line[0] ? " " : "", word);
        if (MeasureTextEx(f, trial, fs, 0).x > r.width && line[0]) {
            DrawTextEx(f, line, (Vector2){r.x, floorf(y)}, fs, 0, c);
            y += lh;
            snprintf(line, sizeof line, "%s", word);
        } else snprintf(line, sizeof line, "%s", trial);
        if (*p == '\n') {
            DrawTextEx(f, line, (Vector2){r.x, floorf(y)}, fs, 0, c);
            y += lh;
            line[0] = 0;
            p++;
        }
    }
    if (line[0]) { DrawTextEx(f, line, (Vector2){r.x, floorf(y)}, fs, 0, c); y += lh; }
    return y - r.y;
}

int ui_mouse_in(Rectangle r) { return !g_uiBlocked && CheckCollisionPointRec(GetMousePosition(), r); }
int ui_clicked(Rectangle r) { return ui_mouse_in(r) && IsMouseButtonPressed(MOUSE_BUTTON_LEFT); }

/* ------------------------------------------------------------------ pola edycyjne */
static int g_activeId = 0, g_seenActive = 0;
static char g_ebuf[128];
static double *g_eval = NULL;
static char *g_etext = NULL;
static int g_etextCap = 0;
static Rectangle g_erect;
static int g_commitFlag = 0;

int ui_editing(void) { return g_activeId != 0; }

static void commit_active(void) {
    if (g_eval) {
        char *end;
        double v = strtod(g_ebuf, &end);
        if (end != g_ebuf) { *g_eval = v; g_commitFlag = g_activeId; }
    }
    if (g_etext) { snprintf(g_etext, g_etextCap, "%s", g_ebuf); g_commitFlag = g_activeId; }
    g_activeId = 0; g_eval = NULL; g_etext = NULL;
}

void ui_end_frame(void) {
    if (g_activeId && (!g_seenActive || (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !CheckCollisionPointRec(GetMousePosition(), g_erect))))
        commit_active();
    g_seenActive = 0;
}

static void edit_keys(int numeric) {
    int ch;
    while ((ch = GetCharPressed())) {
        if (numeric && ch == ',') ch = '.';
        if (numeric && !((ch >= '0' && ch <= '9') || ch == '.' || ch == '-' || ch == '+' || ch == 'e' || ch == 'E')) continue;
        int bytes = 0;
        const char *u = CodepointToUTF8(ch, &bytes);
        size_t l = strlen(g_ebuf);
        if (l + (size_t)bytes < sizeof g_ebuf - 1) { memcpy(g_ebuf + l, u, (size_t)bytes); g_ebuf[l + bytes] = 0; }
    }
    if (IsKeyPressed(KEY_BACKSPACE) || IsKeyPressedRepeat(KEY_BACKSPACE)) {
        size_t l = strlen(g_ebuf);
        while (l > 0 && ((unsigned char)g_ebuf[l - 1] & 0xC0) == 0x80) l--;
        if (l > 0) l--;
        g_ebuf[l] = 0;
    }
}

static void draw_field(Rectangle r, const char *txt, int active, int hover) {
    DrawRectangleRec(r, active ? WHITE : (hover ? (Color){252, 252, 253, 255} : (Color){255, 255, 255, 255}));
    DrawRectangleLinesEx(r, 1, active ? COL_ACCENT : (hover ? (Color){150, 160, 175, 255} : COL_BORDER));
    BeginScissorMode((int)r.x + 1, (int)r.y, (int)r.width - 2, (int)r.height);
    float tw = ui_text_small_w(txt);
    float x = active ? r.x + 5 : r.x + r.width - tw - 5;
    if (active && tw > r.width - 10) x = r.x + r.width - 8 - tw;
    ui_text_small(txt, x, r.y + (r.height - 15) / 2 - 1, COL_TEXT);
    if (active && fmod(GetTime(), 1.0) < 0.6) DrawRectangle((int)(x + tw + 1), (int)r.y + 4, 1, (int)r.height - 8, COL_TEXT);
    EndScissorMode();
}

int ui_num(Rectangle r, double *v, const char *fmt, double step, int id) {
    int hover = ui_mouse_in(r), changed = 0;
    if (g_commitFlag == id) { g_commitFlag = 0; changed = 1; }
    if (g_activeId == id) {
        g_seenActive = 1;
        g_erect = r;
        g_eval = v;
        edit_keys(1);
        if (IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_KP_ENTER) || IsKeyPressed(KEY_TAB)) { commit_active(); changed = g_commitFlag == id; g_commitFlag = 0; }
        else if (IsKeyPressed(KEY_ESCAPE)) { g_activeId = 0; g_eval = NULL; }
        draw_field(r, g_ebuf, 1, hover);
        return changed;
    }
    if (hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        if (g_activeId) commit_active();
        g_activeId = id;
        g_eval = v;
        g_seenActive = 1;
        g_erect = r;
        snprintf(g_ebuf, sizeof g_ebuf, fmt, *v);
        /* usuń spacje wiodące */
        char *s = g_ebuf;
        while (*s == ' ') s++;
        memmove(g_ebuf, s, strlen(s) + 1);
    }
    float wh = GetMouseWheelMove();
    if (hover && g_wheelFields && step > 0 && wh != 0) {
        double k = IsKeyDown(KEY_LEFT_SHIFT) ? 10 : (IsKeyDown(KEY_LEFT_CONTROL) ? 0.1 : 1);
        *v += wh * step * k;
        changed = 1;
    }
    char txt[64];
    snprintf(txt, sizeof txt, fmt, *v);
    draw_field(r, txt, 0, hover);
    return changed;
}

int ui_textfield(Rectangle r, char *buf, int cap, int id) {
    int hover = ui_mouse_in(r), changed = 0;
    if (g_commitFlag == id) { g_commitFlag = 0; changed = 1; }
    if (g_activeId == id) {
        g_seenActive = 1;
        g_erect = r;
        g_etext = buf; g_etextCap = cap;
        edit_keys(0);
        if (IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_KP_ENTER)) { commit_active(); changed = 1; g_commitFlag = 0; }
        else if (IsKeyPressed(KEY_ESCAPE)) { g_activeId = 0; g_etext = NULL; }
        draw_field(r, g_ebuf, 1, hover);
        return changed;
    }
    if (hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        if (g_activeId) commit_active();
        g_activeId = id;
        g_etext = buf; g_etextCap = cap;
        g_seenActive = 1;
        g_erect = r;
        snprintf(g_ebuf, sizeof g_ebuf, "%s", buf);
    }
    DrawRectangleRec(r, WHITE);
    DrawRectangleLinesEx(r, 1, hover ? (Color){150, 160, 175, 255} : COL_BORDER);
    BeginScissorMode((int)r.x + 1, (int)r.y, (int)r.width - 2, (int)r.height);
    ui_text_small(buf, r.x + 5, r.y + (r.height - 15) / 2 - 1, COL_TEXT);
    EndScissorMode();
    return changed;
}

/* ------------------------------------------------------------------ edytor tekstu */
void ted_init(TextEd *e, const char *text) {
    memset(e, 0, sizeof *e);
    ted_set(e, text);
}

void ted_set(TextEd *e, const char *text) {
    int l = (int)strlen(text);
    if (e->cap < l + 1) { e->cap = l + 4096; e->buf = (char *)realloc(e->buf, (size_t)e->cap); }
    /* bez znaków CR */
    int k = 0;
    for (int i = 0; i < l; i++) if (text[i] != '\r') e->buf[k++] = text[i];
    e->buf[k] = 0;
    e->len = k;
    e->cur = 0;
    e->scroll = 0;
    e->changed = 1;
}

void ted_free(TextEd *e) { free(e->buf); memset(e, 0, sizeof *e); }

static void ted_insert(TextEd *e, const char *s, int n) {
    if (e->len + n + 1 > e->cap) { e->cap = (e->len + n + 1) * 2; e->buf = (char *)realloc(e->buf, (size_t)e->cap); }
    memmove(e->buf + e->cur + n, e->buf + e->cur, (size_t)(e->len - e->cur + 1));
    memcpy(e->buf + e->cur, s, (size_t)n);
    e->len += n;
    e->cur += n;
    e->changed = 1;
}

static void ted_delete(TextEd *e, int from, int to) {
    if (from < 0) from = 0;
    if (to > e->len) to = e->len;
    if (to <= from) return;
    memmove(e->buf + from, e->buf + to, (size_t)(e->len - to + 1));
    e->len -= to - from;
    e->cur = from;
    e->changed = 1;
}

static int line_start(const TextEd *e, int pos) { while (pos > 0 && e->buf[pos - 1] != '\n') pos--; return pos; }
static int line_end(const TextEd *e, int pos) { while (pos < e->len && e->buf[pos] != '\n') pos++; return pos; }
static int utf8_cols(const char *s, int n) { int c = 0; for (int i = 0; i < n; i++) if (((unsigned char)s[i] & 0xC0) != 0x80) c++; return c; }
static int col_to_pos(const TextEd *e, int ls, int col) {
    int p = ls, c = 0, le = line_end(e, ls);
    while (p < le && c < col) { p++; while (p < le && ((unsigned char)e->buf[p] & 0xC0) == 0x80) p++; c++; }
    return p;
}
static int line_of(const TextEd *e, int pos) { int l = 0; for (int i = 0; i < pos; i++) if (e->buf[i] == '\n') l++; return l; }
static int pos_of_line(const TextEd *e, int line) {
    int p = 0;
    for (int l = 0; l < line && p < e->len; p++) if (e->buf[p] == '\n') l++;
    return p;
}

void ted_draw(TextEd *e, Rectangle r) {
    float lh = 18, cw = MeasureTextEx(g_fontMono, "M", 15, 0).x;
    float gut = 40;
    int visible = (int)((r.height - 8) / lh);
    int nLines = 1;
    for (int i = 0; i < e->len; i++) if (e->buf[i] == '\n') nLines++;
    int hover = ui_mouse_in(r);
    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !g_uiBlocked) e->focused = hover;
    if (hover) {
        e->scroll -= (int)(GetMouseWheelMove() * 3);
    }
    if (hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        Vector2 m = GetMousePosition();
        int line = e->scroll + (int)((m.y - r.y - 4) / lh);
        if (line >= nLines) line = nLines - 1;
        if (line < 0) line = 0;
        int col = (int)((m.x - r.x - gut - 4) / cw + 0.5f);
        if (col < 0) col = 0;
        e->cur = col_to_pos(e, pos_of_line(e, line), col);
        e->blink = GetTime();
    }
    if (e->focused && !ui_editing()) {
        int ch;
        while ((ch = GetCharPressed())) {
            int bytes = 0;
            const char *u = CodepointToUTF8(ch, &bytes);
            ted_insert(e, u, bytes);
            e->blink = GetTime();
        }
        int ctrl = IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL);
#define KP(k) (IsKeyPressed(k) || IsKeyPressedRepeat(k))
        if (KP(KEY_ENTER) || KP(KEY_KP_ENTER)) {
            int ls = line_start(e, e->cur), ind = 0;
            while (ls + ind < e->cur && e->buf[ls + ind] == ' ') ind++;
            char tmp[64] = "\n";
            for (int i = 0; i < ind && i < 60; i++) tmp[1 + i] = ' ';
            ted_insert(e, tmp, 1 + (ind < 60 ? ind : 60));
        }
        if (KP(KEY_TAB)) ted_insert(e, "  ", 2);
        if (KP(KEY_BACKSPACE) && e->cur > 0) {
            int p = e->cur - 1;
            while (p > 0 && ((unsigned char)e->buf[p] & 0xC0) == 0x80) p--;
            ted_delete(e, p, e->cur);
        }
        if (KP(KEY_DELETE) && e->cur < e->len) {
            int p = e->cur + 1;
            while (p < e->len && ((unsigned char)e->buf[p] & 0xC0) == 0x80) p++;
            ted_delete(e, e->cur, p);
        }
        if (KP(KEY_LEFT) && e->cur > 0) { e->cur--; while (e->cur > 0 && ((unsigned char)e->buf[e->cur] & 0xC0) == 0x80) e->cur--; }
        if (KP(KEY_RIGHT) && e->cur < e->len) { e->cur++; while (e->cur < e->len && ((unsigned char)e->buf[e->cur] & 0xC0) == 0x80) e->cur++; }
        if (KP(KEY_UP) || KP(KEY_DOWN) || KP(KEY_PAGE_UP) || KP(KEY_PAGE_DOWN)) {
            int ls = line_start(e, e->cur), col = utf8_cols(e->buf + ls, e->cur - ls), line = line_of(e, e->cur);
            int d = KP(KEY_UP) ? -1 : KP(KEY_DOWN) ? 1 : KP(KEY_PAGE_UP) ? -visible : visible;
            line += d;
            if (line < 0) line = 0;
            if (line >= nLines) line = nLines - 1;
            e->cur = col_to_pos(e, pos_of_line(e, line), col);
        }
        if (KP(KEY_HOME)) e->cur = ctrl ? 0 : line_start(e, e->cur);
        if (KP(KEY_END)) e->cur = ctrl ? e->len : line_end(e, e->cur);
        if (ctrl && IsKeyPressed(KEY_V)) {
            const char *clip = GetClipboardText();
            if (clip) {
                int n = (int)strlen(clip);
                char *tmp = (char *)malloc((size_t)n + 1);
                int k = 0;
                for (int i = 0; i < n; i++) if (clip[i] != '\r') tmp[k++] = clip[i];
                ted_insert(e, tmp, k);
                free(tmp);
            }
        }
        if (ctrl && IsKeyPressed(KEY_C)) SetClipboardText(e->buf); /* kopiuje cały program */
#undef KP
        /* przewiń do kursora */
        int cl = line_of(e, e->cur);
        if (cl < e->scroll) e->scroll = cl;
        if (cl >= e->scroll + visible) e->scroll = cl - visible + 1;
    }
    if (e->scroll > nLines - visible) e->scroll = nLines - visible;
    if (e->scroll < 0) e->scroll = 0;

    DrawRectangleRec(r, WHITE);
    DrawRectangle((int)r.x, (int)r.y, (int)gut, (int)r.height, (Color){241, 243, 246, 255});
    DrawRectangleLinesEx(r, 1, e->focused ? COL_ACCENT : COL_BORDER);
    BeginScissorMode((int)r.x + 1, (int)r.y + 1, (int)r.width - 2, (int)r.height - 2);
    int p = pos_of_line(e, e->scroll);
    for (int l = e->scroll; l < nLines && l < e->scroll + visible + 1; l++) {
        float y = r.y + 4 + (l - e->scroll) * lh;
        int le = line_end(e, p);
        int isErr = 0;
        for (int k = 0; k < e->nErr; k++) if (e->errLines[k] == l + 1) isErr = 1;
        if (isErr) DrawRectangle((int)(r.x + gut), (int)y - 1, (int)(r.width - gut), (int)lh, (Color){254, 226, 226, 255});
        if (e->execLine == l + 1) DrawRectangle((int)(r.x + gut), (int)y - 1, (int)(r.width - gut), (int)lh, (Color){254, 243, 199, 255});
        char num[16];
        snprintf(num, sizeof num, "%3d", l + 1);
        ui_text_mono(num, r.x + 6, y, isErr ? COL_BAD : (Color){150, 156, 166, 255});
        char line[512];
        int n = le - p < 511 ? le - p : 511;
        memcpy(line, e->buf + p, (size_t)n);
        line[n] = 0;
        /* kolorowanie: komentarze na szaro */
        char *cm = NULL;
        for (char *c = line; *c; c++) if (*c == ';' || *c == '\'' || (c[0] == '/' && c[1] == '/')) { cm = c; break; }
        if (cm) {
            char save = *cm;
            *cm = 0;
            ui_text_mono(line, r.x + gut + 4, y, COL_TEXT);
            float off = utf8_cols(line, (int)strlen(line)) * cw;
            *cm = save;
            ui_text_mono(cm, r.x + gut + 4 + off, y, (Color){100, 140, 100, 255});
        } else ui_text_mono(line, r.x + gut + 4, y, COL_TEXT);
        if (e->focused && e->cur >= p && e->cur <= le && fmod(GetTime() - e->blink, 1.0) < 0.6) {
            float cx = r.x + gut + 4 + utf8_cols(e->buf + p, e->cur - p) * cw;
            DrawRectangle((int)cx, (int)y, 2, (int)lh - 2, COL_ACCENT);
        }
        p = le + 1;
    }
    EndScissorMode();
}

/* ------------------------------------------------------------------ wykres */
static void nice_range(double lo, double hi, double *a, double *b, double *step) {
    if (hi - lo < 1e-9) { lo -= 1; hi += 1; }
    double span = hi - lo, raw = span / 4, mag = pow(10, floor(log10(raw)));
    double f = raw / mag, s = f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10;
    *step = s * mag;
    *a = floor(lo / *step) * *step;
    *b = ceil(hi / *step) * *step;
}

void ui_chart(Rectangle r, const Chart *c) {
    DrawRectangleRec(r, WHITE);
    DrawRectangleLinesEx(r, 1, COL_BORDER);
    char ttl[96];
    snprintf(ttl, sizeof ttl, "%s [%s]", c->title, c->unit);
    ui_text_small(ttl, r.x + 8, r.y + 4, COL_TEXT);
    Rectangle p = {r.x + 52, r.y + 24, r.width - 62, r.height - 46};
    if (c->nSamples < 2) {
        ui_text_small("brak danych – zaplanuj ruch lub uruchom program", p.x + 10, p.y + p.height / 2 - 8, COL_MUTED);
        return;
    }
#define TT(k) (*(const double *)((const char *)c->t + (size_t)(k) * c->tStride))
    double t0 = TT(0), t1 = TT(c->nSamples - 1);
    if (t1 <= t0) t1 = t0 + 1;
    double lo = 1e300, hi = -1e300;
    for (int s = 0; s < c->nSeries; s++)
        for (int k = 0; k < c->nSamples; k++) {
            double v = c->get(c->ctx, k, s);
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
    double a, b, st;
    nice_range(lo, hi, &a, &b, &st);
    /* siatka i opisy osi */
    for (double v = a; v <= b + st * 0.5; v += st) {
        float y = (float)(p.y + p.height - (v - a) / (b - a) * p.height);
        DrawLineEx((Vector2){p.x, y}, (Vector2){p.x + p.width, y}, 1, fabs(v) < st * 1e-6 ? (Color){170, 176, 186, 255} : (Color){232, 235, 239, 255});
        char lab[32];
        snprintf(lab, sizeof lab, fabs(st) >= 1 ? "%.0f" : fabs(st) >= 0.1 ? "%.1f" : "%.2f", v);
        ui_text_small(lab, p.x - 6 - ui_text_small_w(lab), y - 8, COL_MUTED);
    }
    double ts, ta, tb;
    nice_range(t0, t1, &ta, &tb, &ts);
    for (double v = ta; v <= t1 + 1e-9; v += ts) {
        if (v < t0 - 1e-9) continue;
        float x = (float)(p.x + (v - t0) / (t1 - t0) * p.width);
        DrawLineEx((Vector2){x, p.y}, (Vector2){x, p.y + p.height}, 1, (Color){240, 242, 245, 255});
        char lab[32];
        snprintf(lab, sizeof lab, ts >= 1 ? "%.0f" : "%.1f", v);
        ui_text_small(lab, x - ui_text_small_w(lab) / 2, p.y + p.height + 3, COL_MUTED);
    }
    ui_text_small("t [s]", p.x + p.width - 30, r.y + 4, COL_MUTED);
    BeginScissorMode((int)p.x, (int)p.y - 2, (int)p.width + 1, (int)p.height + 4);
    int step = c->nSamples > p.width * 2 ? (int)(c->nSamples / (p.width * 2)) : 1;
    for (int s = 0; s < c->nSeries; s++) {
        Vector2 prev = {0};
        for (int k = 0; k < c->nSamples; k += step) {
            double v = c->get(c->ctx, k, s);
            Vector2 pt = {(float)(p.x + (TT(k) - t0) / (t1 - t0) * p.width), (float)(p.y + p.height - (v - a) / (b - a) * p.height)};
            if (k) DrawLineEx(prev, pt, 2, c->colors[s]);
            prev = pt;
        }
    }
    if (c->cursor >= t0 && c->cursor <= t1) {
        float x = (float)(p.x + (c->cursor - t0) / (t1 - t0) * p.width);
        DrawLineEx((Vector2){x, p.y}, (Vector2){x, p.y + p.height}, 1, (Color){80, 80, 80, 200});
    }
    EndScissorMode();
    /* legenda */
    float lx = r.x + 8 + ui_text_small_w(ttl) + 16;
    for (int s = 0; s < c->nSeries && c->names; s++) {
        DrawRectangle((int)lx, (int)r.y + 10, 12, 3, c->colors[s]);
        ui_text_small(c->names[s], lx + 15, r.y + 4, COL_TEXT);
        lx += 22 + ui_text_small_w(c->names[s]);
    }
    /* podpowiedź pod kursorem myszy */
    Vector2 m = GetMousePosition();
    if (!g_uiBlocked && CheckCollisionPointRec(m, p)) {
        double tm = t0 + (m.x - p.x) / p.width * (t1 - t0);
        int lo2 = 0, hi2 = c->nSamples - 1;
        while (hi2 - lo2 > 1) { int mid = (lo2 + hi2) / 2; if (TT(mid) <= tm) lo2 = mid; else hi2 = mid; }
        DrawLineEx((Vector2){m.x, p.y}, (Vector2){m.x, p.y + p.height}, 1, (Color){37, 99, 235, 120});
        float bw = 118, bh = 20 + 16 * c->nSeries, bx = m.x + 12, by = p.y + 4;
        if (bx + bw > r.x + r.width) bx = m.x - bw - 12;
        DrawRectangleRec((Rectangle){bx, by, bw, bh}, (Color){255, 255, 255, 240});
        DrawRectangleLinesEx((Rectangle){bx, by, bw, bh}, 1, COL_BORDER);
        char tl[48];
        snprintf(tl, sizeof tl, "t = %.3f s", TT(lo2));
        ui_text_small(tl, bx + 6, by + 3, COL_TEXT);
        for (int s = 0; s < c->nSeries; s++) {
            char vl[64];
            snprintf(vl, sizeof vl, "%s: %.3f", c->names ? c->names[s] : "", c->get(c->ctx, lo2, s));
            DrawRectangle((int)bx + 6, (int)(by + 26 + 16 * s), 8, 3, c->colors[s]);
            ui_text_small(vl, bx + 18, by + 19 + 16 * s, COL_TEXT);
        }
    }
#undef TT
}
