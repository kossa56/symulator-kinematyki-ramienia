# LR Mate 200iD – parametry DH wyznaczone z wymiarów katalogowych (przybliżone)
name: LR Mate 200iD
manufacturer: FANUC
group: Inne przemysłowe
order: 500
description: Robot 6-osiowy, udźwig 7 kg, zasięg 717 mm (wymiary z karty katalogowej).
approximate: 1
convention: standard
units: mm deg
#      typ theta   d      a     alpha  qmin  qmax  vmax[°/s] nazwa
joint: R 0 330 50 -90 -170 170 450 J1 obrót
joint: R -90 0 330 0 -100 145 380 J2 ramię
joint: R 0 0 35 -90 -140 205 520 J3 przedramię
joint: R 0 335 0 90 -190 190 550 J4 obrót przedr.
joint: R 0 0 0 -90 -125 125 545 J5 nadgarstek
joint: R 0 80 0 0 -360 360 1000 J6 kołnierz
home: 0 0 0 0 90 0
colors: #f5d000 #3a3a3a #d10000
gripper: 40 60
