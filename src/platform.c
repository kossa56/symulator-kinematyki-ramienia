#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <commdlg.h>
#include <string.h>
#include <stdlib.h>
#include "platform.h"

static void to_wide(const char *s, wchar_t *w, int cap) {
    if (!MultiByteToWideChar(CP_UTF8, 0, s, -1, w, cap)) w[0] = 0;
}
static void from_wide(const wchar_t *w, char *s, int cap) {
    if (!WideCharToMultiByte(CP_UTF8, 0, w, -1, s, cap, NULL, NULL)) s[0] = 0;
}

FILE *plat_fopen(const char *p, const char *mode) {
    wchar_t wp[MAX_PATH * 2], wm[16];
    to_wide(p, wp, MAX_PATH * 2);
    to_wide(mode, wm, 16);
    return _wfopen(wp, wm);
}

int plat_file_exists(const char *p) {
    wchar_t wp[MAX_PATH * 2];
    to_wide(p, wp, MAX_PATH * 2);
    DWORD a = GetFileAttributesW(wp);
    return a != INVALID_FILE_ATTRIBUTES && !(a & FILE_ATTRIBUTE_DIRECTORY);
}

static int list_rec(const char *dir, const char *ext, char (*out)[260], int n, int max, int depth) {
    char pat[600];
    wchar_t wpat[600];
    snprintf(pat, sizeof pat, "%s\\*", dir);
    to_wide(pat, wpat, 600);
    WIN32_FIND_DATAW fd;
    HANDLE h = FindFirstFileW(wpat, &fd);
    if (h == INVALID_HANDLE_VALUE) return n;
    do {
        char name[260];
        from_wide(fd.cFileName, name, 260);
        if (!strcmp(name, ".") || !strcmp(name, "..")) continue;
        char full[600];
        snprintf(full, sizeof full, "%s\\%s", dir, name);
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) {
            if (depth < 1) n = list_rec(full, ext, out, n, max, depth + 1);
        } else {
            size_t ln = strlen(name), le = strlen(ext);
            if (ln > le && _stricmp(name + ln - le, ext) == 0 && n < max && strlen(full) < 260) {
                strcpy(out[n++], full);
            }
        }
    } while (FindNextFileW(h, &fd));
    FindClose(h);
    return n;
}

int plat_list_files(const char *dir, const char *ext, char (*out)[260], int max) {
    return list_rec(dir, ext, out, 0, max, 0);
}

int plat_file_dialog(int save, const char *title, const char *filter, const char *defExt, char *out, int cap) {
    wchar_t wfilter[512], wtitle[128], wfile[MAX_PATH * 2] = {0}, wext[16];
    to_wide(filter, wfilter, 510);
    /* "|" -> "\0", zakończone podwójnym zerem */
    size_t n = wcslen(wfilter);
    for (size_t i = 0; i < n; i++) if (wfilter[i] == L'|') wfilter[i] = 0;
    wfilter[n] = 0; wfilter[n + 1] = 0;
    to_wide(title, wtitle, 128);
    to_wide(defExt ? defExt : "", wext, 16);
    if (out[0]) to_wide(out, wfile, MAX_PATH * 2);
    OPENFILENAMEW ofn;
    memset(&ofn, 0, sizeof ofn);
    ofn.lStructSize = sizeof ofn;
    ofn.hwndOwner = GetActiveWindow();
    ofn.lpstrFilter = wfilter;
    ofn.lpstrFile = wfile;
    ofn.nMaxFile = MAX_PATH * 2;
    ofn.lpstrTitle = wtitle;
    ofn.lpstrDefExt = defExt ? wext : NULL;
    ofn.Flags = OFN_NOCHANGEDIR | (save ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);
    BOOL ok = save ? GetSaveFileNameW(&ofn) : GetOpenFileNameW(&ofn);
    if (!ok) return 0;
    from_wide(wfile, out, cap);
    return 1;
}

/* ------------------------------------------------------------------ port szeregowy */
static HANDLE g_port = INVALID_HANDLE_VALUE;

int serial_list(char (*names)[32], int max) {
    HKEY key;
    int n = 0;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "HARDWARE\\DEVICEMAP\\SERIALCOMM", 0, KEY_READ, &key) != ERROR_SUCCESS) return 0;
    for (DWORD i = 0; n < max; i++) {
        char vname[256], data[64];
        DWORD vl = sizeof vname, dl = sizeof data, type;
        if (RegEnumValueA(key, i, vname, &vl, NULL, &type, (BYTE *)data, &dl) != ERROR_SUCCESS) break;
        if (type == REG_SZ) { data[sizeof data - 1] = 0; snprintf(names[n++], 32, "%s", data); }
    }
    RegCloseKey(key);
    /* sortowanie: COM3 < COM10 */
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++) {
            int a = atoi(names[i] + 3), b = atoi(names[j] + 3);
            if (b < a) { char t[32]; memcpy(t, names[i], 32); memcpy(names[i], names[j], 32); memcpy(names[j], t, 32); }
        }
    return n;
}

int serial_open(const char *name, int baud) {
    serial_close();
    char path[64];
    snprintf(path, sizeof path, "\\\\.\\%s", name);
    g_port = CreateFileA(path, GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, 0, NULL);
    if (g_port == INVALID_HANDLE_VALUE) return 0;
    DCB dcb;
    memset(&dcb, 0, sizeof dcb);
    dcb.DCBlength = sizeof dcb;
    GetCommState(g_port, &dcb);
    dcb.BaudRate = (DWORD)baud;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fOutX = dcb.fInX = FALSE;
    if (!SetCommState(g_port, &dcb)) { serial_close(); return 0; }
    COMMTIMEOUTS to;
    memset(&to, 0, sizeof to);
    to.ReadIntervalTimeout = MAXDWORD; /* odczyt nieblokujący */
    to.WriteTotalTimeoutConstant = 50;
    SetCommTimeouts(g_port, &to);
    PurgeComm(g_port, PURGE_RXCLEAR | PURGE_TXCLEAR);
    return 1;
}

void serial_close(void) {
    if (g_port != INVALID_HANDLE_VALUE) CloseHandle(g_port);
    g_port = INVALID_HANDLE_VALUE;
}

int serial_is_open(void) { return g_port != INVALID_HANDLE_VALUE; }

int serial_write(const char *data, int len) {
    if (g_port == INVALID_HANDLE_VALUE) return -1;
    DWORD w = 0;
    if (!WriteFile(g_port, data, (DWORD)len, &w, NULL)) { serial_close(); return -1; }
    return (int)w;
}

int serial_read(char *buf, int cap) {
    if (g_port == INVALID_HANDLE_VALUE) return -1;
    DWORD r = 0;
    if (!ReadFile(g_port, buf, (DWORD)cap, &r, NULL)) { serial_close(); return -1; }
    return (int)r;
}

double plat_time(void) {
    LARGE_INTEGER f, c;
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)f.QuadPart;
}

const void *plat_resource(const char *name, int *size) {
    HRSRC h = FindResourceA(NULL, name, (LPCSTR)RT_RCDATA);
    HGLOBAL g = h ? LoadResource(NULL, h) : NULL;
    *size = h ? (int)SizeofResource(NULL, h) : 0;
    return g ? LockResource(g) : NULL;
}
