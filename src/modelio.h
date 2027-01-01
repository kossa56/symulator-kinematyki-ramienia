/*
 * Pliki modeli robotów (*.robot, tekst UTF-8) i import URDF.
 *
 * Format .robot (jedna dyrektywa w linii, '#' = komentarz):
 *   name: PUMA 560
 *   manufacturer: Unimation
 *   group: Referencyjne (RTB)
 *   order: 10
 *   description: …
 *   approximate: 1
 *   convention: standard | modified
 *   units: m rad | mm deg          (dotyczy joint/base/tool/flange/home/vmax/gripper)
 *   joint: R|P theta d a alpha qmin qmax [vmax] [nazwa]
 *   urdfjoint: R|P x y z roll pitch yaw ax ay az qmin qmax [vmax] [nazwa]
 *   base | tool | flange: x y z roll pitch yaw      (R = Rz(yaw)·Ry(pitch)·Rx(roll))
 *   home: q1 … qn
 *   mask: 1 1 1 1 1 1               (składowe zadania x y z rx ry rz)
 *   colors: #ogniwo #przegub #akcent
 *   gripper: skok długość
 *   fourbar: nr  A(xyz) B(xyz) C(xyz) D(xyz) kąt    (mm, stopnie; mechanizm palca w układzie członu, poza zamknięta:
 *            koło A–B, łącznik C–D, palec w B i D; kąt = obrót koła do pełnego otwarcia wokół (B−A)×(C−A))
 *   skeleton: 0|1                   (rysuj uproszczone człony także przy siatkach)
 *   mesh: "plik.stl" ramka zero|link x y z r p y skala #kolor [move gx gy gz | fourbar nr crank|rocker|coupler] ["nazwa"]
 *         (x y z w mm, r p y w stopniach; "zero" = poza części w świecie przy q = 0)
 */
#ifndef MODELIO_H
#define MODELIO_H

#include "robot.h"

void robot_defaults(Robot *r);
int robot_load(const char *path, Robot *r, char *err, int errCap);
int robot_save(const char *path, const Robot *r);
int urdf_import(const char *path, Robot *r, char *err, int errCap);
int urdf_export(const char *path, const Robot *r);

/* trójkąty z pliku STL (9 float na trójkąt, jednostki pliku); wynik zwalnia free() */
float *stl_read(const char *path, int *nt, char *err, int cap);

#endif
