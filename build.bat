@echo off
rem Budowanie symulatora (MinGW-w64 gcc, np. Strawberry Perl lub MSYS2 UCRT64).
rem   build.bat        -> symulator.exe
rem   build.bat test   -> tests\test_core.exe + uruchomienie testow
setlocal
cd /d "%~dp0"
where gcc >nul 2>nul || set "PATH=C:\Strawberry\c\bin;C:\msys64\ucrt64\bin;%PATH%"
where gcc >nul 2>nul || (echo Nie znaleziono gcc. Zainstaluj MinGW-w64 ^(np. Strawberry Perl lub MSYS2 UCRT64^). & exit /b 1)

set CORE=src\mat.c src\robot.c src\traj.c src\prog.c src\cell.c src\modelio.c src\platform.c
set CF=-O2 -flto -std=gnu11 -Wall -Wno-format-truncation -Wno-unused-function

if /i "%1"=="test" goto test

echo [1/1] symulator.exe
set "RES=%TEMP%\symulator_res.o"
windres src\res\app.rc -O coff -o "%RES%"
if errorlevel 1 exit /b 1
gcc %CF% -Ithird_party\raylib\include -Ithird_party\raygui src\app.c src\ui.c src\render.c %CORE% "%RES%" ^
    -o symulator.exe -Lthird_party\raylib\lib -lraylib -lopengl32 -lgdi32 -lwinmm -lcomdlg32 -ladvapi32 -static -mwindows
if errorlevel 1 exit /b 1
echo OK: symulator.exe
exit /b 0

:test
chcp 65001 >nul
echo [1/2] tests\test_core.exe
gcc %CF% tests\test_core.c %CORE% -o tests\test_core.exe -lcomdlg32 -ladvapi32 -static
if errorlevel 1 exit /b 1
echo [2/2] uruchamianie testow
tests\test_core.exe
exit /b %errorlevel%
