@echo off
REM scripts\run_sim.bat -- Windows equivalent of scripts/run_sim.sh
REM
REM Requires Icarus Verilog (iverilog/vvp) on PATH.  Run from the project
REM root, or from anywhere (the script locates the root itself).
REM
REM   scripts\run_sim.bat            run the self-checking test suite
REM   scripts\run_sim.bat -v         verbose bus/queue tracing
REM   scripts\run_sim.bat -w         write the VCD and open it in GTKWave

setlocal enabledelayedexpansion
cd /d "%~dp0.."

set VERBOSE=0
set WAVE=0
:parse
if "%~1"=="" goto parsed
if /i "%~1"=="-v" set VERBOSE=1
if /i "%~1"=="--verbose" set VERBOSE=1
if /i "%~1"=="-w" set WAVE=1
if /i "%~1"=="--wave" set WAVE=1
shift
goto parse
:parsed

where iverilog >nul 2>nul
if errorlevel 1 (
    echo ERROR: iverilog not found on PATH.
    echo Install Icarus Verilog for Windows, e.g. from https://bleyer.org/icarus/
    exit /b 2
)

if not exist build mkdir build

iverilog -g2012 -Wall -o build\tb_spi_master.vvp ^
    rtl\fifo_sync.v ^
    rtl\spi_engine.v ^
    rtl\spi_master_top.v ^
    tb\spi_dev_model.v ^
    tb\tb_spi_master.v
if errorlevel 1 (
    echo ERROR: compilation failed.
    exit /b 1
)

if "%WAVE%"=="1" (
    vvp build\tb_spi_master.vvp +verbose +dump
    set RC=!errorlevel!
    echo waveform: build\tb_spi_master.vcd
    where gtkwave >nul 2>nul
    if !errorlevel!==0 (
        start "" gtkwave build\tb_spi_master.vcd
    ) else (
        echo gtkwave not found; open build\tb_spi_master.vcd manually
    )
    exit /b !RC!
)

if "%VERBOSE%"=="1" (
    vvp build\tb_spi_master.vvp +verbose
) else (
    vvp build\tb_spi_master.vvp
)
exit /b %errorlevel%
