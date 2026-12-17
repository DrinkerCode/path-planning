@echo off
chcp 65001 >nul
@echo off
echo ========================================
echo Running Simulation Experiments
echo ========================================
echo.

REM Check if virtual environment exists
if not exist "PathVenv\Scripts\activate.bat" (
    echo Error: Virtual environment not found. Please run setup_env.bat first.
    pause
    exit /b 1
)

echo Activating virtual environment...
call PathVenv\Scripts\activate.bat

echo.
echo Starting experiments...
echo.

python main_experiment.py

echo.
echo ========================================
echo Experiments completed!
echo Results saved to results/ directory
echo ========================================
echo.
pause
