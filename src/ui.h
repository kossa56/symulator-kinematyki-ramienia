/* Elementy interfejsu uzupełniające raygui: czcionki z polskimi znakami, pola liczbowe, edytor tekstu, wykresy. */
#ifndef UI_H
#define UI_H

#include "raylib.h"

extern Font g_font, g_fontSmall, g_fontMono;
extern int g_uiBlocked; /* otwarte okno podręczne – reszta interfejsu ignoruje mysz */
extern int g_wheelFields; /* 0: kółko myszy przewija panel zamiast zmieniać pola liczbowe */

#define COL_TEXT ((Color){33, 37, 41, 255})
#define COL_MUTED ((Color){100, 108, 118, 255})
#define COL_PANEL ((Color){246, 247, 249, 255})
#define COL_BORDER ((Color){206, 211, 218, 255})
#define COL_ACCENT ((Color){37, 99, 235, 255})
#define COL_WARN ((Color){180, 83, 9, 255})
#define COL_BAD ((Color){185, 28, 28, 255})
#define COL_GOOD ((Color){21, 128, 61, 255})

void ui_load_fonts(void);
void ui_text(const char *t, float x, float y, Color c);
void ui_text_small(const char *t, float x, float y, Color c);
void ui_text_mono(const char *t, float x, float y, Color c);
float ui_text_w(const char *t);
float ui_text_small_w(const char *t);
/* tekst zawijany w prostokącie; zwraca wysokość */
float ui_text_wrap(const char *t, Rectangle r, Color c, int small);
int ui_mouse_in(Rectangle r);
int ui_clicked(Rectangle r);

/* pole liczbowe: kliknij i wpisz (Enter zatwierdza, Esc anuluje), kółko myszy zmienia o step;
 * zwraca 1 gdy wartość zmieniona */
int ui_num(Rectangle r, double *v, const char *fmt, double step, int id);
/* czy jakiekolwiek pole tekstowe jest w trybie edycji (wtedy skróty klawiszowe są wyłączone) */
int ui_editing(void);
void ui_end_frame(void);
/* pole tekstowe jednowierszowe */
int ui_textfield(Rectangle r, char *buf, int cap, int id);

/* edytor tekstu wielowierszowego (program robota) */
typedef struct {
    char *buf;
    int len, cap;
    int cur;        /* pozycja kursora (bajty) */
    int scroll;     /* pierwsza widoczna linia */
    int focused;
    int changed;
    int execLine;   /* podświetlana linia wykonywana (1..), 0 = brak */
    int errLines[32]; int nErr;
    double blink;
} TextEd;

void ted_init(TextEd *e, const char *text);
void ted_set(TextEd *e, const char *text);
void ted_free(TextEd *e);
void ted_draw(TextEd *e, Rectangle r);

/* wykres liniowy wielu serii: get(k, s) zwraca y próbki k serii s */
typedef double (*ChartGet)(void *ctx, int k, int s);
typedef struct {
    const char *title, *unit;
    int nSeries, nSamples;
    const double *t;      /* czas próbek (stride w bajtach) */
    int tStride;
    ChartGet get;
    void *ctx;
    const char **names;
    const Color *colors;
    double cursor;        /* czas kursora (<0 brak) */
    const double *limits; /* opcjonalne ±limit dla serii (linia przerywana), NULL */
} Chart;
void ui_chart(Rectangle r, const Chart *c);

extern const Color SERIES[8];

#endif
