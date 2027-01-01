# KR 6 R900 sixx – parametry DH wyznaczone z wymiarów katalogowych (przybliżone)
name: KR 6 R900 sixx
manufacturer: KUKA
group: Inne przemysłowe
order: 520
description: Robot 6-osiowy KR AGILUS, udźwig 6 kg, zasięg 901 mm (wymiary z karty katalogowej).
approximate: 1
convention: standard
units: mm deg
#      typ theta   d      a     alpha  qmin  qmax  vmax[°/s] nazwa
joint: R 0 400 25 -90 -170 170 360 J1 obrót
joint: R -90 0 455 0 -190 45 300 J2 ramię
joint: R 0 0 35 -90 -120 156 360 J3 przedramię
joint: R 0 420 0 90 -185 185 381 J4 obrót przedr.
joint: R 0 0 0 -90 -120 120 388 J5 nadgarstek
joint: R 0 80 0 0 -350 350 615 J6 kołnierz
home: 0 0 0 0 90 0
colors: #f28c00 #3b3b3b #3b3b3b
gripper: 40 60
