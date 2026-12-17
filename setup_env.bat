@echo off
chcp 65001 >nul
@echo off
echo ========================================
echo Setting up virtual environment and installing dependencies
echo ========================================
echo.

REM Check if Python is installed
python --version >nul 2>&1
if errorlevel 1 (
    echo Error: Python not found. Please install Python 3.8 or higher.
    pause
    exit /b 1
)

echo [1/3] Creating virtual environment PathVenv...
python -m venv PathVenv
if errorlevel 1 (
    echo Error: Failed to create virtual environment.
    pause
    exit /b 1
)

echo [2/3] Activating virtual environment...
call PathVenv\Scripts\activate.bat

echo [3/3] Installing dependencies...
pip install -r requirements.txt
if errorlevel 1 (
    echo Error: Failed to install dependencies.
    pause
    exit /b 1
)

echo.
echo ========================================
echo Virtual environment setup completed!
echo ========================================
echo.
echo To run experiments, execute:
echo   PathVenv\Scripts\activate.bat
echo   python main_experiment.py
echo.
pause
