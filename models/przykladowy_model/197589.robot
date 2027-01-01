# Robot 197589: ramię drukowane 3D na serwach FeeTech STS (6 osi + chwytak = 7 serw).
# Kinematyka wg rysunku osie_wymiary.png: ① obrót podstawy, ② bark, ③ łokieć, ④ pochylenie
# przedramienia, ⑤ obrót przedramienia (oś wzdłuż przedramienia), ⑥ pochylenie chwytaka.
#   ② leży 89,5 mm nad spodem podstawy i 24,4 mm przed osią ①; ②–③ = ③–④ = 68,5 mm;
#   ④–⑥ = 93,5 mm wzdłuż osi ⑤; ⑥–koniec chwytaka = 102,5 mm.
#   d4 = −14,5 mm: przesunięcie boczne osi ⑤ względem osi ① (z złożenia ramie.iam).
# q = 0: ramię wyprostowane pionowo w górę. Pozycja domowa = poza ze złożenia/rysunku.
# Położenia siatek ("link") odczytane ze złożenia ramie.iam i dosadzone do osi:
# x y z [mm], roll pitch yaw [°] względem układu członu (0 = baza, i = za przegubem i).
name: 197589
group: 197589
order: 1
description: Ramię na serwach FeeTech STS: obrót podstawy, bark, łokieć, pochylenie przedramienia, obrót przedramienia, pochylenie chwytaka + chwytak zębaty (7. serwo). Wymiary wg osie_wymiary.png, części wg złożenia ramie.iam.
convention: standard
units: mm deg
#      typ theta  d      a     alpha  qmin  qmax  vmax nazwa
joint: R   0      89.5   24.4  -90    -170  170   180  Podstawa
joint: R   -90    0      68.5  0      -110  110   180  Bark
joint: R   0      0      68.5  0      -140  140   180  Łokieć
joint: R   90     -14.5  0     90     -125  125   180  Przedramię
joint: R   0      93.5   0     -90    -170  170   240  Obrót przedr.
joint: R   0      0      0     90     -115  115   240  Chwytak
tool: 0 -2.6 102.5 0 0 0
home: 0 -57 105 59 0 -4
mask: 1 1 1 1 1 1
colors: #e8e4da #3c3f44 #2f7de1
gripper: 40 50
# Chwytak: serwo obraca koło napędzane (chwytak1), a ono zębami koło bierne (chwytak1_prawo), 1:1, w przeciwną stronę.
# Oba koła mają 24 zęby na obwód i tę samą fazę zębów względem ramienia, więc ramiona różnią się o pół podziałki (7,5°)
# i palce schodzą się 2,6 mm od osi członu ⑥ (stąd y w "tool"). Koło, łącznik (chwytak4), palec (chwytak2) i korpus
# tworzą czworobok przegubowy. Osie odczytano z otworów w plikach STL.
# nr  A: oś koła  B: koło–palec  C: oś łącznika  D: łącznik–palec [mm, poza zamknięta]  kąt otwarcia koła [°]
fourbar: 1 -9.777 13.147 26.633  -5.376 11.695 57.397  -6.818 4.139 47.312  -2.429 4.557 77.997  -45.75
fourbar: 2 -9.777 -14.611 26.633  -5.387 -17.227 57.321  -6.818 -6.361 47.312  -2.455 -9.777 77.813  -45.75
linkradius: 12
skeleton: 0
# plik                          ramka umieszcz.  x        y        z         roll      pitch     yaw    skala  kolor
mesh: "PODSTAWA.stl"             0 zero    -20      -40       26.5      90         0       180     0.001  #d9d4c7 "Podstawa"
mesh: "nakladka_na_podstawe.stl" 1 link   30.717    0.962    0.983    -90.000     0.000    45.000  0.001  #2f7de1 "Nakładka (obrotnica)"
mesh: "ramie1.stl"               2 link  -40.030  -16.770    6.800     90.000     0.000   -90.000  0.001  #e8e4da "Ramię 1 (bark–łokieć)"
mesh: "ramie1.stl"               3 link  -40.030   16.770   -3.960    -90.000     0.000    90.000  0.001  #e8e4da "Ramię 1 (łokieć–przedramię)"
mesh: "RAMIE2.stl"               4 link   88.600  -59.570   59.570    180.000     0.000   180.000  0.001  #2f7de1 "Ramię 2 (przedramię)"
mesh: "ramie3.stl"               5 link    0.000    4.650  -10.000      0.000     0.000     0.000  0.001  #e8e4da "Ramię 3 (obrót przedramienia)"
mesh: "chwytak3.stl"             6 link   -2.731    1.089   26.453    -81.859     0.000    90.000  0.001  #3c3f44 "Chwytak – korpus"
mesh: "chwytak1.stl"             6 link   -6.367   11.095   39.876   -22.154   -81.205    22.392  0.001  #e8e4da fourbar 1 crank "Chwytak – koło napędzane (serwo)"
mesh: "chwytak1_prawo.stl"       6 link  -10.305  -14.351   40.592  -127.261   -76.473   -53.513  0.001  #e8e4da fourbar 2 crank "Chwytak – koło bierne"
mesh: "chwytak2_prawo.stl"       6 link   -4.424   -1.159   53.458  -113.793   -69.451   -67.567  0.001  #2f7de1 fourbar 1 coupler "Chwytak – palec przy kole napędzanym"
mesh: "chwytak2.stl"             6 link    0.983   -4.431   52.413   -67.100   -68.659    68.522  0.001  #2f7de1 fourbar 2 coupler "Chwytak – palec przy kole biernym"
mesh: "chwytak4.stl"             6 link   -3.190    4.353   62.086    -5.380   -81.823     5.435  0.001  #3c3f44 fourbar 1 rocker "Chwytak – łącznik 1"
mesh: "chwytak4.stl"             6 link   -3.202   -8.020   61.997    37.610   -79.703   -38.060  0.001  #3c3f44 fourbar 2 rocker "Chwytak – łącznik 2"
