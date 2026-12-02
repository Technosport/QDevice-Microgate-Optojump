@echo off
setlocal
if "%~1"=="" (
    echo Glissez-deposez un fichier QTM .tsv sur ce script pour generer le CSV pas-a-pas.
    pause
    exit /b 1
)
set "EXE=%~dp0..\build\Release\optojump_reprocess.exe"
if not exist "%EXE%" (
    echo [ERREUR] %EXE% introuvable. Lancez build_windows.ps1 d'abord.
    pause
    exit /b 1
)
set /p SPEED="Vitesse tapis en km/h (entree = 10.0, ou 0 pour Overground): "
if "%SPEED%"=="" set SPEED=10.0
if "%SPEED%"=="0" (
    "%EXE%" "%~1" --mode overground
) else (
    "%EXE%" "%~1" --mode treadmill --speed %SPEED%
)
echo.
pause
