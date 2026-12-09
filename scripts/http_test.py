#!/usr/bin/env python3
"""End-to-end tests against a running i2c-recovery HTTP service.

Usage: python3 -I scripts/http_test.py [base_url]
Exits non-zero on the first contract violation.
"""

import json
import sys
import urllib.request
import urllib.error

BASE = sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:8080"


def call(path, payload=None):
    data = None
    headers = {}
    if payload is not None:
        data = json.dumps(payload).encode()
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(BASE + path, data=data, headers=headers,
                                 method="POST" if payload is not None else "GET")
    try:
        with urllib.request.urlopen(req, timeout=30) as resp:
            return resp.status, json.loads(resp.read())
    except urllib.error.HTTPError as exc:
        return exc.code, json.loads(exc.read())


def check(cond, msg):
    if not cond:
        raise AssertionError(msg)
    print("  ok:", msg)


def main():
    print("health")
    code, body = call("/health")
    check(code == 200 and body["status"] == "ok", "health 200")
    print("backend:", body.get("backend"))

    print("sequential recovery in one simulation")
    scenarios = [
        # fast path: both lines free
        dict(sda_initial_released=1, scl_initial_released=1,
             sda_release_pulse=0, scl_stretch_cycles=0),
        # release after pulse 3
        dict(sda_initial_released=0, scl_initial_released=1,
             sda_release_pulse=3, scl_stretch_cycles=0),
        # never release -> failure, reads disabled
        dict(sda_initial_released=0, scl_initial_released=1,
             sda_release_pulse=-1, scl_stretch_cycles=0),
        # success re-enables reads after the failure
        dict(sda_initial_released=0, scl_initial_released=1,
             sda_release_pulse=1, scl_stretch_cycles=0),
        # permanent SCL hold -> timeout failure within 128 clocks
        dict(sda_initial_released=0, scl_initial_released=1,
             sda_release_pulse=-1, scl_stretch_cycles=-1),
        # clock stretching + late release
        dict(sda_initial_released=0, scl_initial_released=1,
             sda_release_pulse=5, scl_stretch_cycles=12),
    ]
    code, body = call("/simulate", {"scenarios": scenarios})
    check(code == 200, "simulate 200")
    check(body["summary"]["errors"] == 0, "self-checking TB reports 0 errors")
    check(not body["check_failures"], "no CHECK-FAIL lines")

    results = body["results"]
    check(len(results) == len(scenarios), "one result per scenario")
    expected_ok = [True, True, False, True, False, True]
    for r, want in zip(results, expected_ok):
        check(r["ok"] is want, f"scenario {r['n']} ok={r['ok']} want={want}")
        check(r["latency"] <= 128, f"scenario {r['n']} latency<=128")
        check(r["start_edges"] == 0, f"scenario {r['n']} no START")
        if want:
            check(r["allow_read"] is True, f"scenario {r['n']} reads enabled")
            check(r["stop_edges"] >= 1 or r["scl_rising_edges"] == 0,
                  f"scenario {r['n']} STOP or fast path")
        else:
            check(r["allow_read"] is False,
                  f"scenario {r['n']} reads stay disabled on failure")

    # allow_read sticky level visible in the trace
    trace = body["trace"]
    required = {"t", "scl", "sda", "scl_lo", "sda_lo", "result_valid",
                "result_ok", "allow_read", "state"}
    check(required.issubset(trace[0]), "trace rows carry required fields")
    check(all(row["scl_lo"] in (0, 1) and row["sda_lo"] in (0, 1)
              for row in trace), "pull-low enables are 0/1")

    print("input validation")
    code, _ = call("/simulate", {"nope": 1})
    check(code == 400, "missing scenarios -> 400")
    code, _ = call("/simulate", {"scenarios": [
        dict(sda_initial_released=0, scl_initial_released=1,
             sda_release_pulse=42, scl_stretch_cycles=0)]})
    check(code == 400, "out-of-range pulse -> 400")

    print("ALL HTTP TESTS PASSED")


if __name__ == "__main__":
    try:
        main()
    except AssertionError as exc:
        print("HTTP-TEST-FAIL:", exc, file=sys.stderr)
        sys.exit(1)
