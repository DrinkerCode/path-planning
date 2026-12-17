# PowerShell Virtual Environment Setup Script
# Set UTF-8 encoding for console output
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
$OutputEncoding = [System.Text.Encoding]::UTF8

Write-Host "========================================" -ForegroundColor Cyan
Write-Host "Setting up virtual environment and installing dependencies" -ForegroundColor Cyan
Write-Host "========================================" -ForegroundColor Cyan
Write-Host ""

# Check if Python is installed
try {
    $pythonVersion = python --version 2>&1
    Write-Host "Python detected: $pythonVersion" -ForegroundColor Green
} catch {
    Write-Host "Error: Python not found. Please install Python 3.8 or higher." -ForegroundColor Red
    Read-Host "Press Enter to exit"
    exit 1
}

# Create virtual environment
Write-Host "[1/3] Creating virtual environment PathVenv..." -ForegroundColor Yellow
try {
    python -m venv PathVenv
    Write-Host "  Virtual environment created successfully" -ForegroundColor Green
} catch {
    Write-Host "  Error: Failed to create virtual environment" -ForegroundColor Red
    Read-Host "Press Enter to exit"
    exit 1
}

# Activate virtual environment
Write-Host "[2/3] Activating virtual environment..." -ForegroundColor Yellow
try {
    & ".\PathVenv\Scripts\Activate.ps1"
    Write-Host "  Virtual environment activated" -ForegroundColor Green
} catch {
    Write-Host "  Error: Failed to activate virtual environment" -ForegroundColor Red
    Write-Host "  You may need to run: Set-ExecutionPolicy -ExecutionPolicy RemoteSigned -Scope CurrentUser" -ForegroundColor Yellow
    Read-Host "Press Enter to exit"
    exit 1
}

# Install dependencies
Write-Host "[3/3] Installing dependencies..." -ForegroundColor Yellow
try {
    pip install -r requirements.txt
    Write-Host "  Dependencies installed successfully" -ForegroundColor Green
} catch {
    Write-Host "  Error: Failed to install dependencies" -ForegroundColor Red
    Read-Host "Press Enter to exit"
    exit 1
}

Write-Host ""
Write-Host "========================================" -ForegroundColor Cyan
Write-Host "Virtual environment setup completed!" -ForegroundColor Green
Write-Host "========================================" -ForegroundColor Cyan
Write-Host ""
Write-Host "To run experiments, execute:" -ForegroundColor White
Write-Host "  .\PathVenv\Scripts\Activate.ps1" -ForegroundColor Gray
Write-Host "  python main_experiment.py" -ForegroundColor Gray
Write-Host ""
Read-Host "Press Enter to exit"
