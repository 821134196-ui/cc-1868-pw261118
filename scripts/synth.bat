@echo off
REM scripts\synth.bat -- Windows synthesis flow (Yosys).
REM
REM Requires yosys.exe on PATH (oss-cad-suite / yowasp builds include it).
REM Fails if the synthesized netlist contains any latch cell.

setlocal enabledelayedexpansion
cd /d "%~dp0.."

where yosys >nul 2>nul
if errorlevel 1 (
    echo ERROR: yosys not found on PATH.
    echo Install OSS CAD Suite for Windows, or use a yosys build with yosys.exe.
    exit /b 2
)

if not exist synth mkdir synth

yosys -s synth\synth.ys
if errorlevel 1 (
    echo FAIL: synthesis or latch check failed.
    exit /b 1
)
echo PASS: synthesis complete, no latches; netlist in synth\spi_master_top.json
exit /b 0
