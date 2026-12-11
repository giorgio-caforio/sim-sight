@echo off
setlocal
cd /d "%~dp0"

echo ============================================================
echo   SimSight Tracker - Setup Ambiente Windows
echo ============================================================
echo.

echo [1/5] Ricerca interprete Python 3.12+...
set "PY_CMD="
call :try_python "py -3.14"
if not defined PY_CMD call :try_python "py -3.13"
if not defined PY_CMD call :try_python "py -3.12"
if not defined PY_CMD call :try_python "python"

if not defined PY_CMD (
    echo [ERRORE] Python 3.12 o superiore non trovato.
    echo          Installa Python 3.12 - 3.14 da https://www.python.org/downloads/
    echo          ^(assicurati di selezionare "Add Python to PATH" durante l'installazione^)
    echo          e riesegui setup.bat.
    exit /b 1
)
echo       Trovato: %PY_CMD%
echo.

if not exist ".venv\Scripts\python.exe" (
    echo [2/5] Creazione ambiente virtuale .venv...
    %PY_CMD% -m venv .venv
    if errorlevel 1 (
        echo [ERRORE] Impossibile creare l'ambiente virtuale .venv.
        exit /b 1
    )
) else (
    echo [2/5] Ambiente virtuale .venv gia presente, salto creazione.
)
echo.

echo [3/5] Aggiornamento di pip...
".\.venv\Scripts\python.exe" -m pip install --upgrade pip
if errorlevel 1 (
    echo [ERRORE] Aggiornamento di pip fallito.
    exit /b 1
)
echo.

echo [4/5] Installazione del pacchetto e delle dipendenze ^(.[dev]^)...
".\.venv\Scripts\python.exe" -m pip install -e ".[dev]"
if errorlevel 1 (
    echo [ERRORE] Installazione delle dipendenze fallita.
    exit /b 1
)
echo.

echo [5/5] Pre-download del modello MediaPipe...
".\.venv\Scripts\python.exe" -c "from tracker.vision import ensure_model_downloaded; print('Model ready:', ensure_model_downloaded())"
if errorlevel 1 (
    echo [ERRORE] Download del modello MediaPipe fallito. Verifica la connessione Internet e riprova.
    exit /b 1
)
echo.

echo ============================================================
echo   Setup completato con successo!
echo   Avvia il tracker con: run.bat
echo   Oppure per accesso in rete locale: run.bat --lan
echo ============================================================
exit /b 0

:try_python
%~1 -c "import sys; sys.exit(0 if sys.version_info >= (3, 12) else 1)" >nul 2>&1
if not errorlevel 1 set "PY_CMD=%~1"
exit /b 0
