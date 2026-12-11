@echo off
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
    echo [ERRORE] Ambiente virtuale .venv non trovato.
    pause
    exit /b 1
)
".\.venv\Scripts\python.exe" -m tracker.main %*
