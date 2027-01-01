# IRB 120 – parametry DH wyznaczone z wymiarów katalogowych (przybliżone)
name: IRB 120
manufacturer: ABB
group: Inne przemysłowe
order: 510
description: Robot 6-osiowy, udźwig 3 kg, zasięg 580 mm (wymiary z karty katalogowej).
approximate: 1
convention: standard
units: mm deg
#      typ theta   d      a     alpha  qmin  qmax  vmax[°/s] nazwa
joint: R 0 290 0 -90 -165 165 250 J1 obrót
joint: R -90 0 270 0 -110 110 250 J2 ramię
joint: R 0 0 70 -90 -110 70 250 J3 przedramię
joint: R 0 302 0 90 -160 160 320 J4 obrót przedr.
joint: R 0 0 0 -90 -120 120 320 J5 nadgarstek
joint: R 0 72 0 0 -400 400 420 J6 kołnierz
home: 0 0 0 0 90 0
colors: #ededed #5b5b5b #ff000f
gripper: 40 60
