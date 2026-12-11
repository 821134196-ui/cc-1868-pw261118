#!/usr/bin/env bash
# scripts/run_sim.sh -- compile and run the self-checking testbench.
#
# Usage (from the project root, under Git Bash / WSL / Linux / macOS):
#   scripts/run_sim.sh            # run the test suite
#   scripts/run_sim.sh -v         # run with verbose bus/queue tracing
#   scripts/run_sim.sh -w         # run and open the waveform in gtkwave
#
# Requires Icarus Verilog (iverilog).  Uses SystemVerilog-2012 features for
# the testbench only; the RTL is Verilog-2001.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

VERBOSE=0
WAVE=0
for arg in "$@"; do
    case "$arg" in
        -v|--verbose) VERBOSE=1 ;;
        -w|--wave)    WAVE=1 ;;
        *) echo "unknown option: $arg" >&2; exit 2 ;;
    esac
done

mkdir -p build

iverilog -g2012 -Wall -o build/tb_spi_master.vvp \
    rtl/fifo_sync.v \
    rtl/spi_engine.v \
    rtl/spi_master_top.v \
    tb/spi_dev_model.v \
    tb/tb_spi_master.v

if [ "$WAVE" -eq 1 ]; then
    vvp build/tb_spi_master.vvp +verbose +dump
    echo "waveform: build/tb_spi_master.vcd"
    if command -v gtkwave >/dev/null 2>&1; then
        gtkwave build/tb_spi_master.vcd &
    else
        echo "gtkwave not found; open build/tb_spi_master.vcd manually"
    fi
else
    if [ "$VERBOSE" -eq 1 ]; then
        vvp build/tb_spi_master.vvp +verbose
    else
        vvp build/tb_spi_master.vvp
    fi
fi

# The testbench prints PASS/FAIL and exits 0/1.
