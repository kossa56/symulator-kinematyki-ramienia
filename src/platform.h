/* Funkcje zależne od Windows (oddzielone od raylib, który koliduje z windows.h). */
#ifndef PLATFORM_H
#define PLATFORM_H

#include <stdio.h>

/* fopen dla ścieżek UTF-8 (polskie znaki w nazwach folderów) */
FILE *plat_fopen(const char *utf8path, const char *mode);
int plat_file_exists(const char *utf8path);
/* lista plików o rozszerzeniu ext (np. ".robot") w katalogu i jego podkatalogach (1 poziom) */
int plat_list_files(const char *dir, const char *ext, char (*out)[260], int max);

/* okna dialogowe Windows; filter w stylu "Model robota (*.robot;*.urdf)|*.robot;*.urdf" */
int plat_file_dialog(int save, const char *title, const char *filter, const char *defExt, char *out, int cap);

/* port szeregowy (Win32) */
int serial_list(char (*names)[32], int max);
int serial_open(const char *name, int baud);
void serial_close(void);
int serial_is_open(void);
int serial_write(const char *data, int len);
int serial_read(char *buf, int cap);

double plat_time(void);

const void *plat_resource(const char *name, int *size); /* zasób RCDATA z pliku .exe; NULL, gdy go nie ma */

#endif
