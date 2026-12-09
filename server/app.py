#!/usr/bin/env python3
"""HTTP service for I2C bus-recovery co-simulation.

Runs the recovery testbench (real RTL under Icarus Verilog when available,
otherwise the cycle-accurate Python reference simulator) and returns the
per-clock trace as JSON. Several recovery requests can be issued in sequence
within a single simulation run.

Endpoints
  GET  /health                 -> service + backend status
  GET  /                       -> API documentation
  POST /simulate               -> run scenarios, return trace + summary

POST /simulate body (JSON):
{
  "scenarios": [
    {
      "sda_initial_released": 0,        # 1 = SDA free at request
      "scl_initial_released": 1,        # 1 = SCL high, 0 = slave holds it low
      "sda_release_pulse": 3,           # 1..9 release after that pulse,
                                        # 0 = released initially, -1 = hold low
      "scl_stretch_cycles": 8           # extra low beats on first pulse,
                                        # -1 = hold SCL low forever
    },
    ...
  ]
}

Each response row gives, per clock: bus levels (scl/sda), the module's pull-low
enables (scl_lo/sda_lo), the request/result handshake and allow_read.
"""

import json
import os
import re
import shutil
import subprocess
import tempfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RTL = os.path.join(ROOT, "rtl", "i2c_recovery.v")
TB = os.path.join(ROOT, "sim", "tb_i2c_recovery.v")
REF = os.path.join(ROOT, "sim", "ref_sim.py")

TRACE_RE = re.compile(
    r"TRACE t=(?P<t>\d+) scl=(?P<scl>[01]) sda=(?P<sda>[01]) "
    r"scl_lo=(?P<scl_lo>[01]) sda_lo=(?P<sda_lo>[01]) req=(?P<req>[01]) "
    r"valid=(?P<valid>[01]) ok=(?P<ok>[01]) allow=(?P<allow>[01]) "
    r"state=(?P<state>\d+) pulse=(?P<pulse>\d+) timer=(?P<timer>\d+) "
    r"level=(?P<level>\d+) ssl=(?P<ssl>[01]) ssd=(?P<ssd>[01])")
REQ_RE = re.compile(r"REQ n=(?P<n>\d+).*t=(?P<t>\d+)")
DONE_RE = re.compile(
    r"DONE n=(?P<n>\d+) t=(?P<t>\d+) latency=(?P<lat>\d+) ok=(?P<ok>[01]) "
    r"allow=(?P<allow>[01]) stop=(?P<stop>\d+) start=(?P<start>\d+) "
    r"rises=(?P<rises>\d+)")
END_RE = re.compile(r"END cycles=(?P<cycles>\d+) scenarios=(?P<n>\d+) "
                    r"errors=(?P<errors>\d+)")

INT_FIELDS = ("sda_initial_released", "scl_initial_released",
              "sda_release_pulse", "scl_stretch_cycles")
# accepted aliases for convenience
ALIASES = {
    "sda_init": "sda_initial_released",
    "scl_init": "scl_initial_released",
    "release_pulse": "sda_release_pulse",
    "release": "sda_release_pulse",
    "stretch": "scl_stretch_cycles",
    "scl_stretch": "scl_stretch_cycles",
}


def normalize_scenarios(payload):
    """Validate and convert the JSON payload into quadruples."""
    if not isinstance(payload, dict) or "scenarios" not in payload:
        raise ValueError("body must be an object with a 'scenarios' array")
    raw = payload["scenarios"]
    if not isinstance(raw, list) or not raw:
        raise ValueError("'scenarios' must be a non-empty array")
    if len(raw) > 32:
        raise ValueError("at most 32 scenarios per run")
    out = []
    for i, sc in enumerate(raw):
        if not isinstance(sc, dict):
            raise ValueError(f"scenario {i} must be an object")
        sc = {ALIASES.get(k, k): v for k, v in sc.items()}
        vals = []
        for f in INT_FIELDS:
            if f not in sc:
                raise ValueError(f"scenario {i} missing field {f}")
            if not isinstance(sc[f], int) or isinstance(sc[f], bool):
                raise ValueError(f"scenario {i} field {f} must be an integer")
            vals.append(sc[f])
        sda_init, scl_init, release, stretch = vals
        if sda_init not in (0, 1) or scl_init not in (0, 1):
            raise ValueError(f"scenario {i}: *_initial_released must be 0/1")
        if not (-1 <= release <= 9):
            raise ValueError(f"scenario {i}: sda_release_pulse in -1..9")
        if stretch < -1:
            raise ValueError(f"scenario {i}: scl_stretch_cycles >= -1")
        out.append((sda_init, scl_init, release, stretch))
    return out


def parse_output(text):
    """Turn simulator stdout into trace rows + per-scenario summaries."""
    trace, requests, results = [], [], []
    end = None
    check_fails = []
    for line in text.splitlines():
        m = TRACE_RE.match(line)
        if m:
            d = m.groupdict()
            trace.append({
                "t": int(d["t"]),
                "scl": int(d["scl"]),
                "sda": int(d["sda"]),
                "scl_lo": int(d["scl_lo"]),
                "sda_lo": int(d["sda_lo"]),
                "slave_scl_lo": int(d["ssl"]),
                "slave_sda_lo": int(d["ssd"]),
                "req": int(d["req"]),
                "result_valid": int(d["valid"]),
                "result_ok": int(d["ok"]),
                "allow_read": int(d["allow"]),
                "state": int(d["state"]),
                "pulse": int(d["pulse"]),
                "timer": int(d["timer"]),
                "level": int(d["level"]),
            })
            continue
        m = REQ_RE.match(line)
        if m:
            requests.append({"n": int(m["n"]), "t": int(m["t"])})
            continue
        m = DONE_RE.match(line)
        if m:
            d = m.groupdict()
            results.append({
                "n": int(d["n"]),
                "t": int(d["t"]),
                "latency": int(d["lat"]),
                "ok": bool(int(d["ok"])),
                "allow_read": bool(int(d["allow"])),
                "stop_edges": int(d["stop"]),
                "start_edges": int(d["start"]),
                "scl_rising_edges": int(d["rises"]),
            })
            continue
        m = END_RE.search(line)
        if m:
            d = m.groupdict()
            end = {"cycles": int(d["cycles"]),
                   "scenarios": int(d["n"]),
                   "errors": int(d["errors"])}
        if "CHECK-FAIL" in line:
            check_fails.append(line)
    return trace, requests, results, end, check_fails


def have_iverilog():
    return shutil.which("iverilog") is not None and shutil.which("vvp") is not None


def run_iverilog(scenarios):
    with tempfile.TemporaryDirectory() as tmp:
        scen_path = os.path.join(tmp, "scen.txt")
        with open(scen_path, "w", encoding="ascii") as fh:
            for q in scenarios:
                fh.write("%d %d %d %d\n" % q)
        sim = os.path.join(tmp, "a.out")
        compile_cmd = ["iverilog", "-g2012", "-o", sim, RTL, TB]
        proc = subprocess.run(compile_cmd, capture_output=True, text=True)
        if proc.returncode != 0:
            raise RuntimeError("iverilog compile failed: " + proc.stderr)
        proc = subprocess.run(["vvp", sim, "+scen=" + scen_path],
                              capture_output=True, text=True)
        return proc.stdout + proc.stderr, proc.returncode


def run_reference(scenarios):
    with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False) as fh:
        for q in scenarios:
            fh.write("%d %d %d %d\n" % q)
        scen_path = fh.name
    try:
        proc = subprocess.run(["python3", "-I", REF, "--scen", scen_path],
                              capture_output=True, text=True)
        return proc.stdout + proc.stderr, proc.returncode
    finally:
        os.unlink(scen_path)


class Handler(BaseHTTPRequestHandler):
    server_version = "I2CRecovery/1.0"

    def log_message(self, fmt, *args):  # quiet default logging
        return

    def _send(self, code, obj):
        body = json.dumps(obj, indent=2).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.rstrip("/") in ("", "/help"):
            self._send(200, {"service": "i2c-recovery", "docs": __doc__,
                             "backend": self.server.backend})
        elif self.path == "/health":
            self._send(200, {"status": "ok", "backend": self.server.backend,
                             "iverilog_available": have_iverilog()})
        else:
            self._send(404, {"error": "not found"})

    def do_POST(self):
        if self.path != "/simulate":
            self._send(404, {"error": "not found"})
            return
        try:
            length = int(self.headers.get("Content-Length", 0))
            payload = json.loads(self.rfile.read(length) or b"{}")
            scenarios = normalize_scenarios(payload)
        except (ValueError, json.JSONDecodeError) as exc:
            self._send(400, {"error": str(exc)})
            return
        try:
            if self.server.backend == "iverilog":
                text, rc = run_iverilog(scenarios)
            else:
                text, rc = run_reference(scenarios)
        except RuntimeError as exc:
            self._send(500, {"error": str(exc)})
            return
        trace, requests, results, end, fails = parse_output(text)
        self._send(200, {
            "backend": self.server.backend,
            "scenarios": [
                dict(zip(("sda_initial_released", "scl_initial_released",
                          "sda_release_pulse", "scl_stretch_cycles"), q))
                for q in scenarios],
            "requests": requests,
            "results": results,
            "summary": end,
            "check_failures": fails,
            "simulator_exit_code": rc,
            "trace": trace,
            "raw_log": text,
        })


def main():
    backend = "iverilog" if have_iverilog() else "reference"
    forced = os.environ.get("I2C_SIM_BACKEND")
    if forced in ("iverilog", "reference"):
        backend = forced
    port = int(os.environ.get("PORT", "8080"))
    httpd = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    httpd.backend = backend
    print(f"i2c-recovery service on :{port} backend={backend}", flush=True)
    httpd.serve_forever()


if __name__ == "__main__":
    main()
