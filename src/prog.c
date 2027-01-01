#include "prog.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { OP_MOVE, OP_DEPART, OP_HOME, OP_CIRC, OP_VIA, OP_SPEED, OP_LSPEED, OP_ACCEL, OP_WAIT, OP_GRIP, OP_LABEL, OP_GOTO, OP_CALL, OP_RET,
       OP_REPEAT, OP_FOR, OP_WHILE, OP_IF, OP_ELSE, OP_END, OP_STOP, OP_LET, OP_HERE, OP_POINT, OP_PRINT, OP_SIGNAL, OP_SWAIT, OP_NOP };

typedef char Expr[64];

typedef struct {
    int isJoints;
    Expr deg[MAXJ]; int ndeg;
    char name[32];
    int hasShift; double sign; Expr shift[3];
} Target;

typedef struct {
    int op, line;
    int linear;                /* L / J */
    Target tg, tg2;            /* tg2: koniec łuku */
    int hasApproach, absApproach;
    Expr approach;             /* mm */
    Expr value, to, step;
    int neg;                   /* SIGNAL −n / SWAIT −n */
    int ifGoto;                /* IF w GOTO */
    int jump;                  /* pętla/IF: koniec bloku; END/ELSE: początek bloku */
    int left; double dto, dstep; /* stan pętli */
    char text[120];
} Cmd;

typedef struct { Cmd *c; int n, cap; } CmdList;

static void err_add(ProgResult *r, int line, const char *fmt, const char *arg) {
    if (r->nerr >= MAX_ERRORS) return;
    r->err[r->nerr].line = line;
    snprintf(r->err[r->nerr].msg, sizeof r->err[0].msg, fmt, arg ? arg : "");
    r->nerr++;
}

static void log_add(ProgResult *r, double t, int line, const char *text) {
    if (r->nlog >= MAX_LOG) return;
    r->log[r->nlog].t = t; r->log[r->nlog].line = line;
    snprintf(r->log[r->nlog].text, sizeof r->log[0].text, "%s", text);
    r->nlog++;
}

static char *trim(char *s) {
    while (*s && isspace((unsigned char)*s)) s++;
    char *e = s + strlen(s);
    while (e > s && isspace((unsigned char)e[-1])) *--e = 0;
    return s;
}

/* dzieli po przecinkach poza nawiasami; modyfikuje s */
static int split_args(char *s, char **out, int maxOut) {
    int n = 0, depth = 0;
    char *start = s;
    if (!*trim(s)) return 0;
    for (char *p = s;; p++) {
        if (*p == '(' || *p == '[') depth++;
        if (*p == ')' || *p == ']') depth--;
        if ((*p == ',' && depth == 0) || *p == 0) {
            int last = *p == 0;
            *p = 0;
            if (n < maxOut) out[n++] = trim(start);
            if (last) break;
            start = p + 1;
        }
    }
    return n;
}

static int is_ident_start(int c) { return isalpha(c) || c == '_'; }
static int is_ident(int c) { return isalnum(c) || c == '_' || c == '.'; }

static int ieq_prefix(const char *s, const char *p) {
    while (*p) { if (toupper((unsigned char)*s) != *p) return 0; s++; p++; }
    return 1;
}

/* ------------------------------------------------------------------ wyrażenia */
typedef struct { char name[24]; double v; } Var;
typedef struct { Var v[128]; int n; const int *in, *out; } Env;
typedef struct { const char *p; Env *env; char err[100]; int depth; } Ev; /* env == NULL: tylko kontrola składni */

static double ev_or(Ev *e);
static void ev_ws(Ev *e) { while (*e->p == ' ' || *e->p == '\t') e->p++; }
static void ev_fail(Ev *e, const char *fmt, const char *a) { if (!e->err[0]) snprintf(e->err, sizeof e->err, fmt, a); }
static int ev_word(Ev *e, const char *w) {
    ev_ws(e);
    size_t n = strlen(w);
    if (!ieq_prefix(e->p, w) || is_ident((unsigned char)e->p[n])) return 0;
    e->p += n;
    return 1;
}
static int ev_sym(Ev *e, const char *w) {
    ev_ws(e);
    if (strncmp(e->p, w, strlen(w))) return 0;
    e->p += strlen(w);
    return 1;
}

static Var *var_find(Env *v, const char *n) {
    for (int i = 0; i < v->n; i++) if (!_stricmp(v->v[i].name, n)) return &v->v[i];
    return NULL;
}

static double ev_prim(Ev *e) {
    ev_ws(e);
    if (++e->depth > 60) { ev_fail(e, "zbyt złożone wyrażenie%s", ""); return 0; }
    double v = 0;
    if (ev_sym(e, "(")) {
        v = ev_or(e);
        if (!ev_sym(e, ")")) ev_fail(e, "brak nawiasu zamykającego%s", "");
    } else if (ev_sym(e, "-")) v = -ev_prim(e);
    else if (ev_sym(e, "+")) v = ev_prim(e);
    else if (isdigit((unsigned char)*e->p) || *e->p == '.') {
        char *end;
        v = strtod(e->p, &end);
        if (end == e->p) { ev_fail(e, "nieprawidłowa liczba „%s”", e->p); end++; }
        e->p = end;
    } else if (is_ident_start((unsigned char)*e->p)) {
        char id[24];
        int k = 0;
        while (is_ident((unsigned char)*e->p)) { if (k < 23) id[k++] = *e->p; e->p++; }
        id[k] = 0;
        if (ev_sym(e, "(")) {
            double a = ev_or(e);
            if (!ev_sym(e, ")")) ev_fail(e, "brak nawiasu po %s(", id);
            int n = (int)floor(a + 0.5);
            const int *in = e->env ? e->env->in : NULL, *out = e->env ? e->env->out : NULL;
            if (!_stricmp(id, "ABS")) v = fabs(a);
            else if (!_stricmp(id, "INT")) v = floor(a + 1e-9);
            else if (!_stricmp(id, "SQRT") || !_stricmp(id, "SQR")) v = sqrt(fmax(0, a));
            else if (!_stricmp(id, "SIN")) v = sin(a * DEG);
            else if (!_stricmp(id, "COS")) v = cos(a * DEG);
            else if (!_stricmp(id, "M_IN")) v = in && n > 0 && n < 64 ? in[n] : 0;
            else if (!_stricmp(id, "M_OUT")) v = out && n > 0 && n < 64 ? out[n] : 0;
            else if (!_stricmp(id, "SIG")) v = in && n > 1000 && n < 1064 ? in[n - 1000] : out && n > 0 && n < 64 ? out[n] : 0;
            else ev_fail(e, "nieznana funkcja %s", id);
        } else if (e->env) {
            Var *x = var_find(e->env, id);
            if (x) v = x->v; else ev_fail(e, "nieznana zmienna „%s”", id);
        }
    } else ev_fail(e, *e->p ? "oczekiwano liczby, jest „%s”" : "niepełne wyrażenie%s", e->p);
    e->depth--;
    return v;
}
static double ev_mul(Ev *e) {
    double v = ev_prim(e);
    for (; !e->err[0];) {
        int op = ev_sym(e, "*") ? 1 : ev_sym(e, "/") ? 2 : ev_word(e, "MOD") ? 3 : 0;
        if (!op) break;
        double b = ev_prim(e);
        if (op == 1) v *= b;
        else if (b == 0) { if (e->env) ev_fail(e, "dzielenie przez zero%s", ""); }
        else v = op == 2 ? v / b : v - b * floor(v / b);
    }
    return v;
}
static double ev_add(Ev *e) {
    double v = ev_mul(e);
    for (; !e->err[0];) {
        if (ev_sym(e, "+")) v += ev_mul(e);
        else if (ev_sym(e, "-")) v -= ev_mul(e);
        else break;
    }
    return v;
}
static double ev_cmp(Ev *e) {
    double v = ev_add(e), b;
    if (ev_sym(e, "<=")) { b = ev_add(e); return v <= b + 1e-9; }
    if (ev_sym(e, ">=")) { b = ev_add(e); return v >= b - 1e-9; }
    if (ev_sym(e, "<>") || ev_sym(e, "!=")) { b = ev_add(e); return fabs(v - b) > 1e-9; }
    if (ev_sym(e, "==") || ev_sym(e, "=")) { b = ev_add(e); return fabs(v - b) <= 1e-9; }
    if (ev_sym(e, "<")) { b = ev_add(e); return v < b - 1e-9; }
    if (ev_sym(e, ">")) { b = ev_add(e); return v > b + 1e-9; }
    return v;
}
static double ev_not(Ev *e) { return ev_word(e, "NOT") ? !ev_not(e) : ev_cmp(e); }
static double ev_and(Ev *e) {
    double v = ev_not(e);
    while (!e->err[0] && ev_word(e, "AND")) { double b = ev_not(e); v = v != 0 && b != 0; }
    return v;
}
static double ev_or(Ev *e) {
    double v = ev_and(e);
    while (!e->err[0] && ev_word(e, "OR")) { double b = ev_and(e); v = v != 0 || b != 0; }
    return v;
}

/* oblicza wyrażenie (env) albo sprawdza składnię (env == NULL); 0 = błąd w emsg */
static int eval(const char *src, Env *env, double *v, char *emsg) {
    Ev e = {.p = src, .env = env};
    *v = ev_or(&e);
    ev_ws(&e);
    if (*e.p) ev_fail(&e, "nadmiarowy tekst „%s”", e.p);
    if (e.err[0]) { snprintf(emsg, 160, "%s", e.err); return 0; }
    return 1;
}

/* kopiuje wyrażenie do dst po sprawdzeniu składni */
static int expr_set(Expr dst, const char *src, char *emsg) {
    double v;
    if (strlen(src) >= sizeof(Expr)) { snprintf(emsg, 160, "za długie wyrażenie"); return 0; }
    strcpy(dst, src);
    return eval(dst, NULL, &v, emsg);
}

static int parse_shift(char *s, Target *t, char *emsg) {
    char *a[4];
    int n = split_args(s, a, 4);
    if (n < 1 || n > 3) { snprintf(emsg, 160, "nieprawidłowe przesunięcie"); return 0; }
    for (int i = 0; i < 3; i++) if (!expr_set(t->shift[i], i < n ? a[i] : "0", emsg)) return 0;
    t->hasShift = 1;
    return 1;
}

static int parse_target(const char *src, Target *t, char *emsg) {
    char buf[300];
    snprintf(buf, sizeof buf, "%s", src);
    char *s = trim(buf);
    memset(t, 0, sizeof *t);
    t->sign = 1;
    size_t L = strlen(s);
    if (!L) { snprintf(emsg, 160, "brak celu ruchu"); return 0; }
    /* #[..] lub J(..) */
    if ((s[0] == '#' && strchr(s, '[') && s[L - 1] == ']') ||
        (toupper((unsigned char)s[0]) == 'J' && s[L - 1] == ')' && *trim(s + 1) == '(')) {
        char *b = strchr(s, s[0] == '#' ? '[' : '('), *a[MAXJ + 1];
        s[L - 1] = 0;
        t->ndeg = split_args(b + 1, a, MAXJ + 1);
        if (t->ndeg < 1 || t->ndeg > MAXJ) { snprintf(emsg, 160, "nieprawidłowe wartości przegubów"); return 0; }
        for (int i = 0; i < t->ndeg; i++) if (!expr_set(t->deg[i], a[i], emsg)) return 0;
        t->isJoints = 1;
        return 1;
    }
    /* SHIFT(p BY x,y,z) */
    if (ieq_prefix(s, "SHIFT") && *trim(s + 5) == '(' && s[L - 1] == ')') {
        char *b = strchr(s, '(') + 1;
        s[L - 1] = 0;
        char *by = NULL;
        for (char *p = b; *p; p++) if (ieq_prefix(p, " BY ")) { by = p; break; }
        if (!by) { snprintf(emsg, 160, "składnia: SHIFT(p BY x, y, z)"); return 0; }
        *by = 0;
        snprintf(t->name, sizeof t->name, "%s", trim(b));
        return parse_shift(by + 4, t, emsg);
    }
    /* nazwa [+|- (x,y,z)] */
    char *p = s;
    if (*p == '#') p++;
    if (!is_ident_start((unsigned char)*p)) { snprintf(emsg, 160, "nieprawidłowy cel ruchu „%s”", s); return 0; }
    char *q = p;
    while (is_ident((unsigned char)*q)) q++;
    size_t nl = (size_t)(q - p);
    if (nl >= sizeof t->name) nl = sizeof t->name - 1;
    memcpy(t->name, p, nl); t->name[nl] = 0;
    char *rest = trim(q);
    if (!*rest) return 1;
    if ((*rest == '+' || *rest == '-')) {
        if (*rest == '-') t->sign = -1;
        char *b = trim(rest + 1);
        size_t bl = strlen(b);
        if (*b == '(' && bl > 1 && b[bl - 1] == ')') { b[bl - 1] = 0; return parse_shift(b + 1, t, emsg); }
    }
    snprintf(emsg, 160, "nieprawidłowy cel ruchu „%s”", s);
    return 0;
}

static Cmd *cmd_push(CmdList *l, int op, int line) {
    if (l->n == l->cap) {
        l->cap = l->cap ? l->cap * 2 : 64;
        l->c = (Cmd *)realloc(l->c, sizeof(Cmd) * l->cap);
    }
    Cmd *c = &l->c[l->n++];
    memset(c, 0, sizeof *c);
    c->op = op; c->line = line;
    return c;
}

static void upcase(char *s) { for (; *s; s++) *s = (char)toupper((unsigned char)*s); }

static int kw_is(const char *kw, const char *list) {
    /* list: "A|B|C" */
    size_t n = strlen(kw);
    const char *p = list;
    while (*p) {
        const char *e = strchr(p, '|');
        size_t l = e ? (size_t)(e - p) : strlen(p);
        if (l == n && strncmp(p, kw, n) == 0) return 1;
        if (!e) break;
        p = e + 1;
    }
    return 0;
}

static void set_label(Cmd *c, char *s) {
    if (ieq_prefix(s, "TO ")) s = trim(s + 3);
    if (*s == '*') s++;
    snprintf(c->text, sizeof c->text, "%s", trim(s));
    upcase(c->text);
}

/* położenie słowa kluczowego (osobny wyraz) w tekście */
static char *find_word(char *s, const char *w) {
    size_t n = strlen(w);
    for (char *p = s; *p; p++)
        if (ieq_prefix(p, w) && !is_ident((unsigned char)p[n]) && (p == s || !is_ident((unsigned char)p[-1]))) return p;
    return NULL;
}

/* jedna instrukcja; rest = tekst po słowie kluczowym, argsbuf = jego kopia robocza; błąd w emsg */
static void parse_cmd(CmdList *cl, int line, const char *kw, char *rest, char *argsbuf, char *emsg) {
    int n0 = cl->n;
    if (rest[0] == '=' && rest[1] != '=') { /* przypisanie */
        Cmd *c = cmd_push(cl, OP_LET, line);
        snprintf(c->text, 24, "%s", kw);
        expr_set(c->value, trim(rest + 1), emsg);
    } else if (kw_is(kw, "POINT") && strchr(rest, '=')) {
        char *eq = strchr(rest, '=');
        *eq = 0;
        Cmd *c = cmd_push(cl, OP_POINT, line);
        snprintf(c->text, 32, "%s", trim(rest));
        parse_target(eq + 1, &c->tg, emsg);
    } else if (kw_is(kw, "IF|WHILE")) {
        int wh = kw[0] == 'W';
        Cmd *c = cmd_push(cl, wh ? OP_WHILE : OP_IF, line);
        char *th = find_word(rest, wh ? "DO" : "THEN"), *go = wh ? NULL : find_word(rest, "GOTO"), *cut = th ? th : go;
        if (go) { c->ifGoto = 1; set_label(c, trim(go + 4)); }
        else if (th && *trim(th + (wh ? 2 : 4))) snprintf(emsg, 160, "po %s zacznij nową linię (blok kończy END)", wh ? "DO" : "THEN");
        else if (!th && !wh) snprintf(emsg, 160, "składnia: IF warunek THEN … END lub IF warunek GOTO etykieta");
        if (cut) *cut = 0;
        if (!emsg[0]) expr_set(c->value, trim(rest), emsg);
    } else if (kw_is(kw, "FOR")) {
        Cmd *c = cmd_push(cl, OP_FOR, line);
        char *eq = strchr(rest, '='), *to = find_word(rest, "TO"), *st = find_word(rest, "STEP");
        if (!eq || !to || to < eq || (st && st < to)) snprintf(emsg, 160, "składnia: FOR I = a TO b [STEP s]");
        else {
            *eq = *to = 0;
            if (st) *st = 0;
            snprintf(c->text, 24, "%s", trim(rest));
            if (!is_ident_start((unsigned char)c->text[0])) snprintf(emsg, 160, "składnia: FOR I = a TO b [STEP s]");
            else if (expr_set(c->value, trim(eq + 1), emsg) && expr_set(c->to, trim(to + 2), emsg)) expr_set(c->step, st ? trim(st + 4) : "1", emsg);
        }
    } else if (kw_is(kw, "M_OUT")) {
        char *cp = strchr(rest, ')'), *eq = cp ? strchr(cp, '=') : NULL;
        if (rest[0] != '(' || !eq) snprintf(emsg, 160, "składnia: M_OUT(n) = 0|1");
        else {
            *cp = 0;
            Cmd *c = cmd_push(cl, OP_SIGNAL, line);
            if (expr_set(c->value, trim(rest + 1), emsg)) expr_set(c->to, trim(eq + 1), emsg);
        }
    } else if (kw_is(kw, "PRINT|TYPE")) {
        Cmd *c = cmd_push(cl, OP_PRINT, line);
        char *q = rest[0] == '"' ? strchr(rest + 1, '"') : NULL;
        if (rest[0] == '"' && !q) snprintf(c->text, 120, "%s", rest + 1);
        else if (q) {
            *q = 0;
            snprintf(c->text, 120, "%s", rest + 1);
            char *e = trim(q + 1);
            if (*e == ',' || *e == ';') e = trim(e + 1);
            if (*e) expr_set(c->value, e, emsg);
        } else if (*rest) expr_set(c->value, rest, emsg);
    } else {
        char *args[12];
        int na = split_args(argsbuf, args, 12);
        if (kw_is(kw, "JMOVE|MOV|MOVE|LMOVE|MVS|JAPPRO|LAPPRO")) {
            int ap = kw_is(kw, "JAPPRO|LAPPRO");
            if (na < 1) snprintf(emsg, 160, "brak celu ruchu");
            else if (ap && na < 2) snprintf(emsg, 160, "%s wymaga punktu i odległości", kw);
            else {
                Cmd *c = cmd_push(cl, OP_MOVE, line);
                c->linear = kw_is(kw, "LMOVE|MVS|LAPPRO");
                c->absApproach = !ap;
                if (parse_target(args[0], &c->tg, emsg) && na > 1) { c->hasApproach = 1; expr_set(c->approach, args[1], emsg); }
            }
        } else if (kw_is(kw, "C1MOVE|C2MOVE|CIRC|MVR")) {
            int need = kw_is(kw, "MVR") ? 3 : kw_is(kw, "CIRC") ? 2 : 1;
            if (na != need) snprintf(emsg, 160, "%s: podaj punkty (%s)", kw, need == 3 ? "start, pośredni, koniec" : need == 2 ? "pośredni, koniec" : "jeden punkt");
            else {
                if (need == 3) { Cmd *m = cmd_push(cl, OP_MOVE, line); m->linear = 1; parse_target(args[0], &m->tg, emsg); }
                Cmd *c = cmd_push(cl, kw_is(kw, "C1MOVE") ? OP_VIA : OP_CIRC, line);
                if (need == 1) parse_target(args[0], c->op == OP_VIA ? &c->tg : &c->tg2, emsg);
                else if (!emsg[0] && parse_target(args[need - 2], &c->tg, emsg)) parse_target(args[need - 1], &c->tg2, emsg);
            }
        } else if (kw_is(kw, "JDEPART|LDEPART|DEPART|SPEED|OVRD|LSPEED|SPD|ACCEL|ACCURACY|TWAIT|DLY|DELAY|WAIT|REPEAT|SIGNAL|SWAIT")) {
            int op = kw_is(kw, "JDEPART|LDEPART|DEPART") ? OP_DEPART : kw_is(kw, "SPEED|OVRD") ? OP_SPEED : kw_is(kw, "LSPEED|SPD") ? OP_LSPEED
                   : kw_is(kw, "ACCEL") ? OP_ACCEL : kw_is(kw, "ACCURACY") ? OP_NOP : kw_is(kw, "REPEAT") ? OP_REPEAT
                   : kw_is(kw, "SIGNAL") ? OP_SIGNAL : kw_is(kw, "SWAIT") ? OP_SWAIT : OP_WAIT;
            Cmd *c = cmd_push(cl, op, line);
            c->linear = kw[0] != 'J';
            if (!na) snprintf(emsg, 160, "%s: brak wartości", kw);
            else expr_set(c->value, args[0], emsg);
        } else if (kw_is(kw, "HOME")) cmd_push(cl, OP_HOME, line);
        else if (kw_is(kw, "OPENI|OPEN|HOPEN")) cmd_push(cl, OP_GRIP, line)->linear = 1;
        else if (kw_is(kw, "CLOSEI|CLOSE|HCLOSE")) cmd_push(cl, OP_GRIP, line)->linear = 0;
        else if (kw_is(kw, "GOTO|GO")) set_label(cmd_push(cl, OP_GOTO, line), rest);
        else if (kw_is(kw, "CALL|GOSUB")) set_label(cmd_push(cl, OP_CALL, line), rest);
        else if (kw_is(kw, "RETURN|RET")) cmd_push(cl, OP_RET, line);
        else if (kw_is(kw, "ELSE")) cmd_push(cl, OP_ELSE, line);
        else if (kw_is(kw, "NEXT|ENDREPEAT|END|ENDIF|WEND")) cmd_push(cl, OP_END, line); /* zamyka blok albo kończy program */
        else if (kw_is(kw, "HALT|STOP|HLT")) cmd_push(cl, OP_STOP, line);
        else if (kw_is(kw, "HERE|POINT")) {
            if (!*rest) snprintf(emsg, 160, "brak nazwy punktu");
            else snprintf(cmd_push(cl, OP_HERE, line)->text, 32, "%s", rest);
        } else snprintf(emsg, 160, "nieznana instrukcja %s", kw);
    }
    if (emsg[0]) cl->n = n0;
}

static void parse_program(const char *src, CmdList *cl, ProgResult *res) {
    int line = 0;
    const char *p = src;
    while (*p || line == 0) {
        line++;
        const char *e = strchr(p, '\n');
        size_t len = e ? (size_t)(e - p) : strlen(p);
        char raw[512];
        if (len >= sizeof raw) len = sizeof raw - 1;
        memcpy(raw, p, len); raw[len] = 0;
        p = e ? e + 1 : p + len;
        /* komentarze (poza cudzysłowem) */
        int inq = 0;
        for (char *c = raw; *c; c++) {
            if (*c == '"') inq = !inq;
            if (inq) continue;
            if (*c == ';' || *c == '\'' || (c[0] == '/' && c[1] == '/')) { *c = 0; break; }
        }
        char *s = trim(raw);
        /* numer kroku */
        if (isdigit((unsigned char)*s)) {
            char *q = s;
            while (isdigit((unsigned char)*q)) q++;
            if (isspace((unsigned char)*q)) {
                char *r2 = trim(q);
                if (isalpha((unsigned char)*r2) || *r2 == '*') s = r2;
            }
        }
        if (*s) {
            char emsg[160] = "";
            if (*s == '*') {
                Cmd *c = cmd_push(cl, OP_LABEL, line);
                char *nm = trim(s + 1);
                size_t nlen = strlen(nm);
                if (nlen && nm[nlen - 1] == ':') nm[nlen - 1] = 0;
                snprintf(c->text, sizeof c->text, "%s", trim(nm));
                upcase(c->text);
            } else if (!is_ident_start((unsigned char)*s)) {
                snprintf(emsg, sizeof emsg, "nieznana instrukcja");
            } else {
                char kw[32];
                int k = 0;
                while ((isalnum((unsigned char)*s) || *s == '_') && k < 31) kw[k++] = *s++;
                kw[k] = 0;
                upcase(kw);
                char restbuf[480];
                snprintf(restbuf, sizeof restbuf, "%s", trim(s));
                char argsbuf[480];
                snprintf(argsbuf, sizeof argsbuf, "%s", restbuf);
                parse_cmd(cl, line, kw, restbuf, argsbuf, emsg);
            }
            if (emsg[0]) err_add(res, line, "%s", emsg);
        }
        if (!e) break;
    }
    /* łączenie bloków; END, które nie zamyka bloku, kończy program */
    int st[64], sp = 0;
    for (int i = 0; i < cl->n; i++) {
        Cmd *c = &cl->c[i];
        c->jump = -1;
        if (c->op == OP_REPEAT || c->op == OP_FOR || c->op == OP_WHILE || (c->op == OP_IF && !c->ifGoto)) {
            if (sp < 64) st[sp++] = i;
        } else if (c->op == OP_ELSE) {
            if (!sp || cl->c[st[sp - 1]].op != OP_IF) err_add(res, c->line, "%s", "ELSE bez IF");
            else { cl->c[st[sp - 1]].jump = i; st[sp - 1] = i; }
        } else if (c->op == OP_END) {
            if (!sp) c->op = OP_STOP;
            else { int o = st[--sp]; cl->c[o].jump = i; c->jump = o; }
        }
    }
    if (sp && !res->nerr) err_add(res, cl->c[st[sp - 1]].line, "%s", "blok bez zamykającego END/NEXT");
}

static TeachPoint *find_point(ProgResult *res, const char *name) {
    for (int i = 0; i < res->npts; i++)
        if (_stricmp(res->pts[i].name, name) == 0) return &res->pts[i];
    return NULL;
}

typedef struct { int hasQ; double q[MAXJ]; M4 T; } Resolved;

/* cel ruchu → konfiguracja lub poza; 0 = błąd w msg */
static int resolve(const Robot *r, ProgResult *res, Env *env, const Target *t, Resolved *o, char *msg) {
    memset(o, 0, sizeof *o);
    if (t->isJoints) {
        if (t->ndeg != r->n) { snprintf(msg, 160, "cel przegubowy wymaga %d wartości", r->n); return 0; }
        for (int i = 0; i < r->n; i++) {
            double v;
            if (!eval(t->deg[i], env, &v, msg)) return 0;
            o->q[i] = r->L[i].type == JP ? v / 1000 : v * DEG;
        }
        o->hasQ = 1;
    } else {
        TeachPoint *tp = find_point(res, t->name);
        if (!tp) { snprintf(msg, 160, "nieznany punkt „%s” (naucz go w zakładce Program)", t->name); return 0; }
        memcpy(o->q, tp->q, sizeof o->q);
        if (t->hasShift) {
            double v[3];
            for (int i = 0; i < 3; i++) if (!eval(t->shift[i], env, &v[i], msg)) return 0;
            double k = t->sign / 1000;
            o->T = m4_mul(m4_trans(v[0] * k, v[1] * k, v[2] * k), robot_fk_tcp(r, tp->q));
            return 1;
        }
        o->hasQ = 1;
    }
    o->T = robot_fk_tcp(r, o->q);
    return 1;
}

void prog_run(const Robot *r, const char *src, const double *q0, const TeachPoint *pts, int npts,
              const MotionLimits *limits, float grip0, ProgResult *res) {
    Traj keep = res->traj;
    int in[64];
    memcpy(in, res->in, sizeof in);
    memset(res, 0, sizeof *res);
    res->traj = keep;
    memcpy(res->in, in, sizeof in);
    traj_clear(&res->traj);
    res->traj.nj = r->n;
    if (npts > MAX_POINTS) npts = MAX_POINTS;
    memcpy(res->pts, pts, sizeof(TeachPoint) * npts);
    res->npts = npts;
    CmdList cl = {0};
    parse_program(src, &cl, res);
    MotionLimits lim = *limits;
    Env env = {.in = res->in, .out = res->signals};
    double q[MAXJ];
    memcpy(q, q0, sizeof q);
    float grip = grip0;
    if (res->nerr) goto done;

    int ncmd = cl.n, pc = 0, steps = 0, call[64], nc = 0, hasVia = 0;
    V3 via = {0};
    char msg[160];
    while (pc < ncmd && res->nerr == 0) {
        double t = traj_duration(&res->traj), v = 0;
        if (++steps > 20000 || t > 1200) {
            log_add(res, t, cl.c[pc].line, "przerwano: przekroczono limit kroków/czasu (pętla nieskończona?)");
            break;
        }
        Cmd *c = &cl.c[pc];
        msg[0] = 0;
        if (c->value[0] && !eval(c->value, &env, &v, msg)) { err_add(res, c->line, "%s", msg); break; }
        switch (c->op) {
        case OP_MOVE:
        case OP_DEPART:
        case OP_HOME: {
            Resolved tg;
            memset(&tg, 0, sizeof tg);
            int linear = c->linear;
            if (c->op == OP_HOME) {
                tg.hasQ = 1; memcpy(tg.q, r->qHome, sizeof tg.q); linear = 0;
                tg.T = robot_fk_tcp(r, tg.q);
            } else if (c->op == OP_DEPART) tg.T = m4_mul(robot_fk_tcp(r, q), m4_trans(0, 0, -v / 1000));
            else if (!resolve(r, res, &env, &c->tg, &tg, msg)) break;
            if (c->op == OP_MOVE && c->hasApproach) {
                double d;
                if (!eval(c->approach, &env, &d, msg)) break;
                tg.T = m4_mul(tg.T, m4_trans(0, 0, -(c->absApproach ? fabs(d) : d) / 1000));
                tg.hasQ = 0;
            }
            int ok;
            if (!linear) {
                if (!tg.hasQ) {
                    IKRes ik = solve_ik(r, tg.T, q, IK_AUTO, 150);
                    if (!ik.ok) { snprintf(msg, sizeof msg, "cel poza zasięgiem (%s)", ik.msg ? ik.msg : "IK"); break; }
                    memcpy(tg.q, ik.q, sizeof tg.q);
                }
                ok = plan_ptp(r, q, tg.q, &lim, 0, &res->traj, c->line, grip);
            } else ok = plan_lin(r, q, tg.T, &lim, &res->traj, c->line, grip);
            if (!ok) { snprintf(msg, sizeof msg, "%.150s", res->traj.err[0] ? res->traj.err : "błąd ruchu"); break; }
            memcpy(q, res->traj.s[res->traj.n - 1].q, sizeof q);
            break;
        }
        case OP_VIA:
        case OP_CIRC: {
            Resolved a, b;
            if (c->op == OP_VIA || c->tg.name[0] || c->tg.isJoints) {
                if (!resolve(r, res, &env, &c->tg, &a, msg)) break;
                via = m4_pos(a.T); hasVia = 1;
            }
            if (c->op == OP_VIA) break;
            if (!hasVia) { snprintf(msg, sizeof msg, "C2MOVE wymaga wcześniejszego C1MOVE"); break; }
            hasVia = 0;
            if (!resolve(r, res, &env, &c->tg2, &b, msg)) break;
            if (!plan_circ(r, q, via, b.T, &lim, &res->traj, c->line, grip)) { snprintf(msg, sizeof msg, "%.150s", res->traj.err); break; }
            memcpy(q, res->traj.s[res->traj.n - 1].q, sizeof q);
            break;
        }
        case OP_SPEED: lim.speed = clampd(v, 1, 100); break;
        case OP_LSPEED: lim.vLin = fmax(0.001, v / 1000); break;
        case OP_ACCEL: lim.accTime = limits->accTime * (100 / clampd(v, 1, 100)); break;
        case OP_WAIT: plan_dwell(r, q, clampd(v, 0, 1200), lim.dt, &res->traj, c->line, grip); break;
        case OP_GRIP: {
            int from = res->traj.n;
            float g1 = c->linear ? 1.f : 0.f;
            plan_dwell(r, q, 0.3, lim.dt, &res->traj, c->line, g1);
            double ta = from > 0 ? res->traj.s[from - 1].t : 0, tb = traj_duration(&res->traj);
            for (int k = from; k < res->traj.n; k++) {
                double u = tb > ta ? (res->traj.s[k].t - ta) / (tb - ta) : 1;
                res->traj.s[k].grip = grip + (g1 - grip) * (float)u;
            }
            grip = g1;
            log_add(res, tb, c->line, g1 > 0 ? "chwytak: otwórz" : "chwytak: zamknij");
            break;
        }
        case OP_IF:
            if (!c->ifGoto) { if (v == 0) pc = c->jump; break; } /* ELSE lub END; dalej pc++ */
            if (v == 0) break;
            /* fall through */
        case OP_GOTO:
        case OP_CALL: {
            int target = -1;
            for (int i = 0; i < ncmd; i++)
                if (cl.c[i].op == OP_LABEL && strcmp(cl.c[i].text, c->text) == 0) { target = i; break; }
            if (target < 0) { snprintf(msg, sizeof msg, "nieznana etykieta *%s", c->text); break; }
            if (c->op == OP_CALL) {
                if (nc >= 64) { snprintf(msg, sizeof msg, "zbyt głębokie wywołania podprogramów"); break; }
                call[nc++] = pc;
            }
            pc = target;
            break;
        }
        case OP_RET:
            if (!nc) { snprintf(msg, sizeof msg, "RETURN bez CALL/GOSUB"); break; }
            pc = call[--nc];
            break;
        case OP_ELSE: pc = c->jump; break; /* koniec gałęzi THEN */
        case OP_WHILE: if (v == 0) pc = c->jump; break;
        case OP_REPEAT:
            c->left = (int)clampd(floor(v + 0.5), 0, 1e6);
            if (!c->left) pc = c->jump;
            break;
        case OP_FOR:
            if (!eval(c->to, &env, &c->dto, msg) || !eval(c->step, &env, &c->dstep, msg)) break;
            if (c->dstep == 0) { snprintf(msg, sizeof msg, "STEP nie może być 0"); break; }
            /* fall through */
        case OP_LET: {
            Var *x = var_find(&env, c->text);
            if (!x) {
                if (env.n >= 128) { snprintf(msg, sizeof msg, "za dużo zmiennych"); break; }
                x = &env.v[env.n++];
                snprintf(x->name, sizeof x->name, "%s", c->text);
            }
            x->v = v;
            if (c->op == OP_FOR && (c->dstep > 0 ? v > c->dto + 1e-9 : v < c->dto - 1e-9)) pc = c->jump;
            break;
        }
        case OP_END: {
            Cmd *o = &cl.c[c->jump];
            if (o->op == OP_WHILE) pc = c->jump - 1;
            else if (o->op == OP_REPEAT) { if (--o->left > 0) pc = c->jump; }
            else if (o->op == OP_FOR) {
                Var *x = var_find(&env, o->text);
                if (!x) break; /* skok GOTO do wnętrza pętli */
                x->v += o->dstep;
                if (o->dstep > 0 ? x->v <= o->dto + 1e-9 : o->dstep < 0 && x->v >= o->dto - 1e-9) pc = c->jump;
            }
            break;
        }
        case OP_STOP: pc = ncmd; continue;
        case OP_HERE:
        case OP_POINT: {
            double qp[MAXJ];
            memcpy(qp, q, sizeof qp);
            if (c->op == OP_POINT) {
                Resolved p;
                if (!resolve(r, res, &env, &c->tg, &p, msg)) break;
                memcpy(qp, p.q, sizeof qp);
                if (!p.hasQ) {
                    IKRes ik = solve_ik(r, p.T, p.q, IK_AUTO, 150);
                    if (!ik.ok) { snprintf(msg, sizeof msg, "punkt %s poza zasięgiem", c->text); break; }
                    memcpy(qp, ik.q, sizeof qp);
                }
            }
            TeachPoint *tp = find_point(res, c->text);
            if (!tp && res->npts < MAX_POINTS) {
                tp = &res->pts[res->npts++];
                snprintf(tp->name, sizeof tp->name, "%s", c->text);
            }
            if (tp) memcpy(tp->q, qp, sizeof tp->q);
            char lt[160];
            snprintf(lt, sizeof lt, "zapamiętano punkt %s", c->text);
            log_add(res, t, c->line, lt);
            break;
        }
        case OP_PRINT: {
            char lt[160];
            if (c->value[0]) snprintf(lt, sizeof lt, "%s%s%.6g", c->text, c->text[0] ? " " : "", v);
            else snprintf(lt, sizeof lt, "%s", c->text);
            log_add(res, t, c->line, lt);
            break;
        }
        case OP_SIGNAL: {
            double on = v > 0;
            if (c->to[0] && !eval(c->to, &env, &on, msg)) break;
            int n = (int)floor(fabs(v) + 0.5);
            if (n < 1 || n > 63) { snprintf(msg, sizeof msg, "wyjście musi mieć numer 1–63"); break; }
            res->signals[n] = on != 0;
            if (res->nsig < MAX_LOG) res->sig[res->nsig++] = (SigEvent){t, n, on != 0};
            char lt[160];
            snprintf(lt, sizeof lt, "wyjście %d = %s", n, on != 0 ? "ON" : "OFF");
            log_add(res, t, c->line, lt);
            break;
        }
        case OP_SWAIT: {
            int n = (int)floor(fabs(v) + 0.5), st = n > 1000 && n < 1064 ? res->in[n - 1000] : n > 0 && n < 64 ? res->signals[n] : -1;
            if (st < 0) snprintf(msg, sizeof msg, "sygnał: wyjścia 1–63, wejścia 1001–1063");
            else if ((st != 0) != (v > 0)) snprintf(msg, sizeof msg, "SWAIT: sygnał %d jest %s – program czekałby bez końca", n, st ? "ON" : "OFF");
            break;
        }
        default: break;
        }
        if (msg[0]) { err_add(res, c->line, "%s", msg); break; }
        pc++;
    }
done:
    if (res->traj.n == 0) plan_dwell(r, q0, 0, lim.dt, &res->traj, -1, grip);
    res->cycleTime = traj_duration(&res->traj);
    free(cl.c);
}
