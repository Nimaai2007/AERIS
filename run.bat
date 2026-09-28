@echo off
cd /d "%~dp0"
setlocal
if not exist venv\Scripts\python.exe (
    echo Creating AERIS virtual environment...
    python -m venv venv
    call venv\Scripts\activate.bat
    python -m pip install --upgrade pip
    python -m pip install -r backend\requirements.txt
) else (
    call venv\Scripts\activate.bat
)
if not exist data\overture_nodes.csv (
    echo.
    echo ========================================================
    echo   AERIS - Importing Overture Transportation road data
    echo ========================================================
    python tools\import_overture.py
    if errorlevel 1 (
        echo.
        echo ERROR: Overture import failed.
        echo Check your internet connection and run run.bat again.
        pause
        exit /b 1
    )
)
if not exist data\overture_roads.csv (
    echo ERROR: Overture road graph was not created.
    pause
    exit /b 1
)
echo.
echo ========================================================
echo   AERIS - Emergency Route Intelligence System
echo ========================================================
echo   Local Overture Transportation graph: READY
echo   A* initial routing + D* Lite dynamic replanning
echo.
start "" http://127.0.0.1:8000/
python -m uvicorn backend.main:app --host 127.0.0.1 --port 8000
endlocal
