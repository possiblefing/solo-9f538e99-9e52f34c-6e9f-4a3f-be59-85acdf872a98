#!/usr/bin/env bash
#
# Run all scenario files through either Icarus Verilog (real RTL) or the
# Python reference simulator. Defaults to iverilog when available.
#
# Usage: scripts/run_tests.sh [iverilog|reference]
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BACKEND="${1:-}"
if [[ -z "$BACKEND" ]]; then
    if command -v iverilog >/dev/null 2>&1; then BACKEND=iverilog
    else BACKEND=reference; fi
fi
echo "backend=$BACKEND"

status=0
for scen in "$ROOT"/tests/scenarios_*.txt; do
    echo "=== $scen ==="
    if [[ "$BACKEND" == "iverilog" ]]; then
        work="$(mktemp -d)"
        iverilog -g2012 -o "$work/a.out" \
            "$ROOT/rtl/i2c_recovery.v" "$ROOT/sim/tb_i2c_recovery.v"
        if vvp "$work/a.out" "+scen=$scen" | tee "$work/run.log" | \
                grep -E 'DONE|END|CHECK-FAIL'; then
            grep -q 'errors=0' "$work/run.log" || status=1
        else
            status=1
        fi
        rm -rf "$work"
    else
        if python3 -I "$ROOT/sim/ref_sim.py" --scen "$scen" | \
                tee /tmp/ref_run.log | grep -E 'DONE|END|CHECK-FAIL'; then
            grep -q 'errors=0' /tmp/ref_run.log || status=1
        else
            status=1
        fi
    fi
done

if [[ "$status" -eq 0 ]]; then
    echo "ALL TESTS PASSED ($BACKEND)"
else
    echo "TESTS FAILED ($BACKEND)" >&2
fi
exit "$status"
