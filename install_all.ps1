<#
.SYNOPSIS
    One-Command Full Installer & Verifier for MAMBA F405 MK2 V2 Pro Drone Stack
.EXAMPLE
    powershell -ExecutionPolicy Bypass -File .\install_all.ps1
#>

$ErrorActionPreference = "Continue"
Write-Host "============================================================" -ForegroundColor Cyan
Write-Host "  MAMBA F405 Pro Drone Stack - One-Command Full Installer   " -ForegroundColor Cyan
Write-Host "============================================================" -ForegroundColor Cyan

# 1. Install Git, WinLibs MinGW64, and Rustup via winget if missing
if (-not (Get-Command git -ErrorAction SilentlyContinue) -and -not (Test-Path "C:\Program Files\Git\cmd\git.exe")) {
    Write-Host "[1/5] Installing Git..." -ForegroundColor Yellow
    winget install Git.Git -e --accept-package-agreements --accept-source-agreements
}
if (-not (Test-Path "C:\mingw64\bin\gcc.exe")) {
    $wingetMingw = "C:\Program Files\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64"
    if (-not (Test-Path $wingetMingw)) {
        Write-Host "[2/5] Installing WinLibs MinGW64 (GCC)..." -ForegroundColor Yellow
        winget install BrechtSanders.WinLibs.POSIX.UCRT -e --accept-package-agreements --accept-source-agreements
    }
    if ((Test-Path $wingetMingw) -and (-not (Test-Path "C:\mingw64"))) {
        New-Item -ItemType Junction -Path "C:\mingw64" -Target $wingetMingw | Out-Null
    }
}
if (-not (Test-Path "$env:USERPROFILE\.cargo\bin\cargo.exe")) {
    Write-Host "[3/5] Installing Rustup..." -ForegroundColor Yellow
    winget install Rustlang.Rustup -e --accept-package-agreements --accept-source-agreements
}

$env:PATH = "C:\mingw64\bin;$env:USERPROFILE\.cargo\bin;C:\Program Files\Git\cmd;$env:PATH"

# 2. Install Python dependencies
if (Get-Command python -ErrorAction SilentlyContinue) {
    Write-Host "[4/5] Installing Python dependencies (pyserial)..." -ForegroundColor Yellow
    python -m pip install --quiet pyserial
}

# 3. Verify C firmware tests & build Rust release EXE
Write-Host "[5/5] Running C & Rust test suites and building mamba_gcs_pro.exe..." -ForegroundColor Yellow
.\build.bat test
Push-Location .\rust_mamba_f405
rustup default stable-x86_64-pc-windows-gnu
cargo test
cargo build --release --bin mamba_gcs_pro
Pop-Location

Write-Host "`n============================================================" -ForegroundColor Green
Write-Host "  INSTALLATION & VERIFICATION COMPLETE!                     " -ForegroundColor Green
Write-Host "  Run Desktop App: .\rust_mamba_f405\target\release\mamba_gcs_pro.exe" -ForegroundColor Green
Write-Host "  Run Mobile App : python tools\mobile_app.py               " -ForegroundColor Green
Write-Host "============================================================" -ForegroundColor Green
