#!/usr/bin/env bash
#
# Synthesise i2c_recovery.v with Yosys and fail if any latch is inferred.
# Also prints the generated flip-flop and gate counts as a sanity check.
#
# Usage: scripts/synth.sh
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RTL="$ROOT/rtl/i2c_recovery.v"

if ! command -v yosys >/dev/null 2>&1; then
    echo "yosys not found; install yosys or run inside the Docker image." >&2
    exit 2
fi

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
LOG="$WORK/synth.log"

yosys -q -l "$LOG" -p "
    read_verilog $RTL
    synth -top i2c_recovery
    stat
    check -assert
" 2>&1 | tee "$WORK/console.txt"

# Yosys 'check -assert' already aborts on latch/loop issues; additionally
# grep the log for actual inferred latch cells/primitives. The bare word
# "latch" is deliberately NOT matched: every run prints the
# "Executing PROC_DLATCH pass (convert process syncs to latches)" banner even
# when the design is entirely flip-flop based (the stat table above contains
# only $_SDFF* cells).
if grep -Eq '\$_DLATCH|\$dlatch|ADLATCH|ALATCH|DLATCH_[PN][_0-9]' "$LOG"; then
    echo "SYNTH-FAIL: latch cell inferred" >&2
    grep -nE '\$_DLATCH|\$dlatch|ADLATCH|ALATCH|DLATCH_[PN][_0-9]' "$LOG" | head -20 >&2
    exit 1
fi

echo "SYNTH-OK: no latches inferred"
