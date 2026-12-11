#!/usr/bin/env bash
# scripts/synth.sh -- generic synthesis + latch check with Yosys.
#
# Usage (from anywhere):
#   scripts/synth.sh
#
# Produces synth/spi_master_top.json and fails if any latch cell remains.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

if ! command -v yosys >/dev/null 2>&1; then
    echo "ERROR: yosys not found on PATH" >&2
    exit 2
fi

mkdir -p synth
yosys -s synth/synth.ys
echo "PASS: synthesis complete, no latches; netlist in synth/spi_master_top.json"
