# Symulator kinematyki ramienia robota

Program okienkowy dla Windows (`symulator.exe`) napisany w C (raylib + raygui, statycznie
linkowany, bez instalacji i bez serwera). Realizuje projekt z `r_Symulator_kinematyki_ramienia.pdf`;
obsługa wzorowana na K-ROSET (Kawasaki) i RT ToolBox (Mitsubishi).

Uruchomienie: dwuklik na `symulator.exe`. Program szuka modeli w katalogu `models/` obok pliku `.exe`.

## Możliwości

| Zakładka | Zawartość |
|---|---|
| **Robot** | tabela DH (standardowa / zmodyfikowana, przeguby R/P, ograniczenia), narzędzie i baza, pozycja HOME, położenie siatek STL, zapis modelu `.robot`, eksport URDF |
| **Sterowanie** | JOG osiowy (suwaki, ±1°), JOG kartezjański w układzie bazy lub narzędzia, chwytak, poza TCP (xyz, RPY, kwaternion), macierz T |
| **IK** | zadana poza TCP; IK analityczna (6R z nadgarstkiem sferycznym, do 8 rozwiązań z flagami R/L, A/B, N/F) lub numeryczna DLS/Levenberg–Marquardt; podgląd rozwiązania, ruch PTP/LIN do celu |
| **Analiza** | manipulowalność w = √det(JJᵀ) z ostrzeżeniem o osobliwości, wartości osobliwe, κ, elipsoida manipulowalności, jakobian 6×n, macierze Aᵢ i T₀ᵢ, chmura przestrzeni roboczej barwiona manipulowalnością |
| **Trajektoria** | PTP (wielomian 5. stopnia, synchronizacja osi), LIN (profil trapezowy + SLERP, IK w każdej próbce, wykrywanie przejścia przez osobliwość), wykresy q, dq/dt, d²q/dt², prędkość TCP, eksport CSV |
| **Program** | edytor programu w składni Kawasaki AS i MELFA BASIC, czas cyklu, podświetlanie wykonywanej linii i błędów, punkty uczone, zapis/odczyt `.as`/`.prg` (punkty zapisywane w nagłówku), podgląd wyjść i ustawianie wejść, dziennik |
| **Stanowisko** | przeszkody i detale (skrzynka, walec, plik STL), chwytak, kolizje, gotowe demo paletyzacji, zapis stanowiska `.cela` |
| **Połączenie** | port szeregowy (Win32) do ESP32: ramki `J …` (stopnie), `S …` (kroki serw FeeTech STS 0–4095) lub JSON, wysyłanie na żywo |

Sterowanie widokiem: lewy lub prawy przycisk myszy obraca widok, Shift + przeciąganie lub środkowy przycisk przesuwa, kółko przybliża,
`F` dopasowuje widok, `Spacja` uruchamia odtwarzanie. Strzałki gizma przy TCP można przeciągać myszą (IK w czasie rzeczywistym).

### Teach pendant

Przycisk „Pendant” na górnym pasku lub klawisz `P`. Panel można przesuwać za nagłówek.

- **JOG**: ruch trwa, dopóki klawisz jest wciśnięty (osie, układ bazy lub narzędzia). Z klawiatury: `1`–`6` w plus, z `Shift` w minus.
  W trybie TEACH prędkość TCP nie przekracza 250 mm/s.
- **+JMOVE / +LMOVE**: uczy bieżącą pozę jako nowy punkt i dopisuje instrukcję pod bieżącą linią programu.
  `Ctrl` + Otwórz/Zamknij dopisuje także instrukcję chwytaka.
- **krok >| / |< krok**: wykonanie programu po jednej instrukcji w przód lub w tył. **RUN** działa w trybie REPEAT, **HOLD** wstrzymuje ruch.
  Po zmianie programu krok zaczyna od pierwszej linii.
- **STOP** (E-STOP) i **MOTOR**: robot trzyma pozycję niezależnie od źródła polecenia. Ponowne kliknięcie STOP zwalnia
  przycisk, potem trzeba włączyć MOTOR.

> E-STOP istnieje tylko w symulatorze. Przy sterowaniu prawdziwym ramieniem przez port szeregowy **nie zastępuje** sprzętowego
> wyłącznika bezpieczeństwa.

### Stanowisko i kolizje

„Demo: paletyzacja” buduje dla bieżącego robota stół, paletę i detale oraz układa program. Zamknięcie chwytaka
przy detalu chwyta go, a otwarcie odkłada na powierzchnię poniżej (opadanie jest natychmiastowe). Wybrany obiekt można przesuwać gizmem.

Kolizje liczone są na siatkach STL robota: z obiektami, z podłogą i między członami. Kolidujące części świecą na czerwono,
a cała trajektoria jest sprawdzana w tle (znaczniki na pasku odtwarzania). Ograniczenia:

- nie są sprawdzane człony sąsiednie ani pary, które stykają się już w pozycji HOME lub zerowej,
- podstawa robota nie jest sprawdzana z podłogą ani z obiektami, a pierwszy człon ruchomy – z podłogą,
- ostatni człon i chwytak mogą dotykać detali (inaczej nie dałoby się ich chwycić),
- trajektoria jest sprawdzana co kilka próbek, więc bardzo krótkie zetknięcie może zostać pominięte,
- „zatrzymaj ruch przy kolizji” dotyczy odtwarzania programu, a nie ruchu JOG.

### Przykład programu (AS)

```
SPEED 60
HOME
JAPPRO p1, 40      ; podejście 40 mm nad p1 (wzdłuż −Z narzędzia)
LMOVE p1
CLOSEI
LDEPART 40
REPEAT 2
  JMOVE p2
  LMOVE p2 + (0, 30, 0)
END
```

Dostępne są też zmienne i wyrażenia, warunki, pętle, podprogramy, łuki i sygnały:

```
FOR i = 0 TO 3
  dx = (i MOD 2) * 60
  IF SIG(1001) THEN
    CALL *ODLOZ
  ELSE
    LMOVE SHIFT(p1 BY dx, 0, 0)
  END
NEXT
C1MOVE p2          ; łuk przez p2 do p3
C2MOVE p3
SIGNAL 1
HALT
*ODLOZ            ; podprogram: etykieta z gwiazdką
OPENI
RETURN
```

Pełną listę instrukcji pokazuje pomoc na dole zakładki Program.

To samo co w pierwszym przykładzie, w MELFA BASIC: `OVRD 60`, `MOV P1, -40`, `MVS P1`, `HCLOSE 1`, `FOR I=1 TO 2 … NEXT`.

## Modele robotów (`models/`)

> **W publicznym repozytorium nie ma modeli Kawasaki i Mitsubishi MELFA** (199 plików), bo ich dane i siatki należą do producentów.
> Jest 15 pozostałych modeli i to wystarcza do pracy z programem. Mając własną instalację K-ROSET lub RT ToolBox2,
> modele można zaimportować skryptem opisanym niżej. Testy, które ich wymagają, są bez nich pomijane.
> Opis w PDF i zrzuty ekranu pokazują wersję z kompletem 214 modeli.

Każdy robot to osobny plik tekstowy `.robot` (format opisany w `src/modelio.h`). Model można edytować w
programie i zapisać albo poprawić w edytorze tekstu.

- **197589**: `models/przykladowy_model/197589.robot`, robot na serwach FeeTech STS z 6 osiami i chwytakiem, z siatkami STL
  z folderu `przykladowy_model`. Osie i wymiary wzięte z rysunku `osie_wymiary.png`: ② leży 89,5 mm nad spodem
  i 24,4 mm przed osią ①, odcinki ②–③ i ③–④ mają po 68,5 mm, ④–⑥ ma 93,5 mm, a od ⑥ do końca chwytaka jest 102,5 mm.
  Położenia części odczytano ze złożenia `ramie.iam`, z pamięci podręcznej grafiki Inventora. Złożenie daje też
  boczne przesunięcie osi ⑤ równe d4 = −14,5 mm. W pozycji q = 0 ramię stoi pionowo, a HOME to poza z rysunku.
  Gdy q5 = 0, osie ②③④⑥ są równoległe i układ jest w osobliwości. Wynika to z budowy ramienia, a nie z błędu modelu.
  Chwytak jest liczony jako mechanizm: serwo obraca koło napędzane (`chwytak1`), ono zębami koło bierne (`chwytak1_prawo`)
  w przeciwną stronę 1:1, a koła i łączniki (`chwytak4`) prowadzą palce (`chwytak2`) jako czworobok przegubowy. Osie odczytano
  z otworów w plikach STL. Koła mają zęby w tej samej fazie względem ramion, więc po zazębieniu jedno ramię wyprzedza drugie
  o 7,5° (pół zęba; tak samo jest w `ramie.iam`) i palce schodzą się 2,6 mm z boku osi członu ⑥. O tyle przesunięto TCP.
  Rozwarcie 40 mm jest przyjęte; zmienia je kąt w liniach `fourbar` i wartość `gripper` w pliku `.robot`.
- **Referencyjne (RTB)**: PUMA 560, UR3/5/10, Stanford, Panda, LWR4, KR5, IRB 140, Cobra 600, Planar 3R.
  Parametry są identyczne jak w Robotics Toolbox for Python 1.6.
- **Kawasaki** (`models/kawasaki/`, 101 modeli): osie, siatki, zakresy i prędkości przegubów z K-ROSET 1.8.4.
  Układ współrzędnych i zwroty osi są takie jak u Kawasaki: przód robota to oś **+Y**, a pozycja q = 0 to ramię wyprostowane
  w górę (w robotach półkowych BT i ZT: wyciągnięte do przodu). Z = 0 to podłoga. Wysokość układu bazowego sterownika nad
  podłogą podaje opis modelu.
- **Mitsubishi MELFA** (`models/mitsubishi/`, 98 modeli RV i RH): geometria i siatki z RT ToolBox2, przód robota to oś **+X**.
  Pliki modeli RT ToolBox2 nie zawierają zakresów ani prędkości osi, więc wpisano **wartości typowe dla serii**. Przed
  użyciem w obliczeniach trzeba je sprawdzić w karcie katalogowej.
- **Inne**: FANUC LR Mate 200iD, ABB IRB 120, KUKA KR 6 R900. Parametry przybliżone, wyznaczone z wymiarów katalogowych,
  oznaczone w programie (≈). Nadają się do nauki, nie do programowania prawdziwej celi.
- Listę modeli otwiera przycisk „Model: …”. Modele są pogrupowane: producent → seria → model; kliknięcie nagłówka zwija lub rozwija
  grupę. Wpisanie fragmentu nazwy, producenta lub serii zawęża listę, Enter wybiera pierwszy wynik. Grupę określa linia
  `group: Producent – seria` w pliku `.robot`.
- Przycisk „Otwórz model…” wczytuje dowolny plik `.robot` lub **URDF** (siatki STL wyszukiwane obok pliku i w `meshes/`).

### Import z programów producentów

```
python tools\import_vendor_models.py melfa  E:\Mitsubishi
python tools\import_vendor_models.py kroset files.tsv <katalog z plikami wypakowanymi z Data1.cab>
```

Skrypt (numpy, a dla K-ROSET także olefile) zamienia łańcuch osi producenta na tablicę DH i dla każdego robota sprawdza na 50 losowych
pozach, że obie kinematyki są zgodne (różnica < 1e-5 mm). Pomija roboty, których nie opisuje prosty łańcuch osi:

- Kawasaki: 84 z osiami sprzężonymi (równoległobok lub nadgarstek zależny, m.in. CP, MX, ZD, KJ, BX200X/250L/300L), 6 z osią
  zewnętrzną przed J1 (KJ312, KJ314), 12 zestawów dwuramiennych (WD) i 2 bez danych o zakresach (ZX100L-S001, ZX200S-S501),
- MELFA: RP (równoległe), SCARA podwieszane (RH-1FHR, RH-3FHR, RH-3SHR) i 5-osiowy RV-3SJ.

## Budowanie ze źródeł

Wymagany MinGW-w64 gcc (np. Strawberry Perl: `C:\Strawberry\c\bin`, albo MSYS2 UCRT64).

```
build.bat          → symulator.exe
build.bat test     → testy jądra obliczeniowego (tests\test_core.exe)
```

Biblioteka `third_party/raylib/lib/libraylib.a` (raylib 5.5, OpenGL 3.3) jest skompilowana gcc 13 (UCRT).
Przy innym kompilatorze może być konieczne przebudowanie raylib ze źródeł (https://github.com/raysan5/raylib).

Struktura źródeł:

```
src/mat.*       wektory, macierze 3×3/4×4/N×M, RPY, kwaterniony, ZYZ, SLERP, wartości własne
src/robot.*     model (DH std/mod, URDF), FK, jakobian, manipulowalność, IK analityczna i numeryczna
src/traj.*      profile (wielomian 5. stopnia, trapez), planowanie PTP/LIN/łuk
src/prog.*      interpreter programu AS / MELFA BASIC
src/cell.*      stanowisko: obiekty, chwytanie, kolizje (GJK + BVH), demo, pliki .cela
src/modelio.*   pliki .robot, import/eksport URDF (własny parser XML)
src/platform.*  Win32: okna dialogowe, port szeregowy, ścieżki UTF-8
src/render.*    STL, oświetlenie, rysowanie robota
src/ui.*        czcionki z polskimi znakami, pola liczbowe, edytor programu, wykresy
src/app.c       okno i zakładki
src/res/        logo Koła Naukowego SafeIDEA: ikona programu i znak na górnym pasku
src/app_cell.inc, src/app_pendant.inc   zakładka Stanowisko i teach pendant (dołączane do app.c)
```

Opcje wiersza poleceń: `--model <fragment nazwy>`, `--cell <plik.cela>`, `--demo`, `--pendant`, `--tab <0–7>`, `--shot <plik.png>`.

## Weryfikacja

`build.bat test` sprawdza (1071 testów, biblioteka modeli dzielona na równoległe procesy):

- FK, jakobian i manipulowalność dla 11 modeli × 250 losowych konfiguracji względem **Robotics Toolbox for Python**
  (`tests/fixtures/rtb_models.txt`, błąd < 1e-12),
- IK analityczną PUMA 560: wszystkie rozwiązania `ikine_a` z RTB są znajdowane, błąd < 1e-9,
- IK analityczną dla wszystkich robotów z nadgarstkiem sferycznym (1500 póz na robota, błąd < 1e-9) i numeryczną
  dla wszystkich modeli z biblioteki,
- jakobian względem różnic skończonych, profile ruchu, prostoliniowość LIN, interpreter programu,
- mechanizm chwytaka robota 197589 (sworznie, przełożenie kół, rozwarcie),
- kolizje (GJK względem metody osi rozdzielających), chwytanie i demo paletyzacji na 9 robotach,
- zapis/odczyt `.robot` oraz eksport i ponowny import URDF.

Dane referencyjne można wygenerować ponownie:

```
python -m venv .venv
.venv\Scripts\python -m pip install roboticstoolbox-python
.venv\Scripts\python tools\gen_rtb_fixtures.py
```

## Licencje

Siatki i dane w `models/kawasaki` i `models/mitsubishi` pochodzą z oprogramowania Kawasaki i Mitsubishi. Przed udostępnieniem
ich poza kołem (np. w publicznym repozytorium) trzeba sprawdzić warunki licencji tych programów.

raylib i raygui: licencja zlib/libpng (`third_party/raylib/LICENSE`, nagłówek `raygui.h`).
