#!/usr/bin/env python3
"""Cycle-accurate reference simulator for i2c_recovery.v.

The FSM, counters and timing rules mirror rtl/i2c_recovery.v one-to-one, and
the slave model mirrors sim/tb_i2c_recovery.v. It exists so the HTTP service
(and local regression) can run without an installed Verilog simulator; when
iverilog is available the server uses the real RTL instead.

Takes a scenario file (one "sda_init scl_init release stretch" quadruple per
line) and prints the same TRACE/REQ/DONE/END text the Verilog TB emits.
"""

import argparse
import sys

PHASE_LEN = 4
MAX_PULSES = 9
TIMEOUT = 128

(S_IDLE, S_FAST_OK, S_LOW, S_HIGH_SAMPLE, S_HIGH_HOLD, S_STOP_SETUP,
 S_STOP_HIGH, S_DONE_OK, S_DONE_FAIL) = range(9)
STATE_NAME = {
    S_IDLE: "0", S_FAST_OK: "1", S_LOW: "2", S_HIGH_SAMPLE: "3",
    S_HIGH_HOLD: "4", S_STOP_SETUP: "5", S_STOP_HIGH: "6",
    S_DONE_OK: "7", S_DONE_FAIL: "8",
}


class DUT:
    """Mirrors the single synchronous always block of i2c_recovery.v."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.state = S_IDLE
        self.timer = 0
        self.pulse_cnt = 0
        self.level_cnt = 0
        self.result_valid = 0
        self.result_ok = 0
        self.allow_read = 0
        self.scl_lo_n = 0
        self.sda_lo_n = 0

    def step(self, req, scl_i, sda_i):
        n = DUT()
        n.state, n.timer, n.pulse_cnt, n.level_cnt = (
            self.state, self.timer, self.pulse_cnt, self.level_cnt)
        n.result_valid, n.result_ok = 0, self.result_ok
        n.allow_read, n.scl_lo_n, n.sda_lo_n = (
            self.allow_read, self.scl_lo_n, self.sda_lo_n)
        n.timer = 0 if self.state == S_IDLE else self.timer + 1
        n.level_cnt = self.level_cnt + 1

        if self.state != S_IDLE and self.timer == TIMEOUT - 1:
            n.state = S_DONE_FAIL
            n.scl_lo_n = n.sda_lo_n = 0
            n.result_valid, n.result_ok = 1, 0
            n.allow_read, n.level_cnt, n.pulse_cnt = 0, 0, 0
            return n

        if self.state == S_IDLE:
            n.timer = n.level_cnt = n.pulse_cnt = 0
            n.scl_lo_n = n.sda_lo_n = 0
            if req:
                n.timer = 1
                if scl_i and sda_i:
                    n.state = S_FAST_OK
                    n.allow_read = 1
                else:
                    n.state = S_LOW
                    n.scl_lo_n = n.sda_lo_n = 1
                    n.pulse_cnt = 0

        elif self.state == S_FAST_OK:
            n.state, n.result_valid, n.result_ok = S_IDLE, 1, 1

        elif self.state == S_LOW:
            n.scl_lo_n, n.sda_lo_n = 1, 1
            if scl_i == 1:
                n.level_cnt = 0
            elif (self.pulse_cnt >= MAX_PULSES
                  and self.level_cnt >= PHASE_LEN - 1):
                n.state, n.scl_lo_n, n.sda_lo_n = S_DONE_FAIL, 0, 0
                n.result_valid, n.result_ok, n.allow_read = 1, 0, 0
                n.level_cnt = n.pulse_cnt = 0
            elif self.level_cnt >= PHASE_LEN - 1:
                n.scl_lo_n, n.sda_lo_n = 0, 0
                n.state, n.level_cnt = S_HIGH_SAMPLE, 0

        elif self.state == S_HIGH_SAMPLE:
            # hold SDA released for two high beats to give the slave a full
            # clock to free the line after its own reset
            n.scl_lo_n, n.sda_lo_n = 0, 0
            if scl_i == 0:
                n.level_cnt = 0
            elif sda_i:
                n.state, n.level_cnt = S_HIGH_HOLD, 0   # keep SDA high
            elif self.level_cnt >= 1:
                n.sda_lo_n, n.state, n.level_cnt = 1, S_HIGH_HOLD, 0

        elif self.state == S_HIGH_HOLD:
            n.scl_lo_n = 0
            if scl_i == 0:
                n.level_cnt = 0
            elif self.level_cnt >= PHASE_LEN - 1:
                if sda_i:
                    n.scl_lo_n, n.state, n.level_cnt = 1, S_STOP_SETUP, 0
                else:
                    n.scl_lo_n, n.sda_lo_n, n.state = 1, 1, S_LOW
                    n.level_cnt = 0
                    n.pulse_cnt = self.pulse_cnt + 1

        elif self.state == S_STOP_SETUP:
            n.scl_lo_n, n.sda_lo_n = 1, 0
            if scl_i == 1:
                n.level_cnt = 0
            elif self.level_cnt >= PHASE_LEN - 1:
                n.scl_lo_n, n.state, n.level_cnt = 0, S_STOP_HIGH, 0

        elif self.state == S_STOP_HIGH:
            n.scl_lo_n = n.sda_lo_n = 0
            if scl_i == 0:
                n.level_cnt = 0
            elif self.level_cnt >= PHASE_LEN - 1:
                n.state, n.level_cnt = S_DONE_OK, 0

        elif self.state == S_DONE_OK:
            n.scl_lo_n = n.sda_lo_n = 0
            n.state, n.result_valid, n.result_ok = S_IDLE, 1, 1
            n.allow_read = 1

        elif self.state == S_DONE_FAIL:
            n.scl_lo_n = n.sda_lo_n = 0
            n.state, n.result_valid, n.result_ok = S_IDLE, 1, 0
            n.allow_read = n.level_cnt = n.pulse_cnt = 0

        return n


def expected_success(sda_init, scl_init, release, stretch):
    """Physically expected outcome for a self-consistent scenario."""
    if sda_init == 1 and scl_init == 1:
        return True            # fast path: bus already free
    if stretch == -1:
        return False           # SCL held low forever: cannot finish
    if release == -1 and sda_init == 0:
        return False           # SDA never released
    return True


def run(scenarios):
    """scenarios: list of (sda_init, scl_init, release_pulse, stretch)."""
    dut = DUT()
    out = []
    t = 0
    errors = 0
    prev_scl = prev_sda = 1
    prev_m_scl_lo = 0

    # synchronous reset, 4 cycles like the Verilog TB
    for _ in range(4):
        t += 1
        out.append(_trace(t, 1, 1, dut, 0, 0, 0))
        dut.reset()
    t = 4
    dut = DUT()
    for _ in range(2):
        t += 1
        out.append(_trace(t, 1, 1, dut, 0, 0, 0))

    for idx, (sda_init, scl_init, release, stretch) in enumerate(scenarios):
        slave_scl_lo = 0 if scl_init else 1
        slave_sda_lo = 0 if sda_init else 1
        req_time = t
        rises = stop_seen = start_seen = 0
        low_run = high_run = 0
        scl_active = 0
        stretch_cnt = 0
        scl_hold_started = False
        got_result = False
        expect_ok = expected_success(sda_init, scl_init, release, stretch)
        out.append(f"REQ n={idx} sda_init={sda_init} scl_init={scl_init} "
                   f"release={release} stretch={stretch} t={t}")

        for cycle in range(TIMEOUT + 10):
            req = 1 if cycle == 0 else 0

            # slave combinational wire level this cycle
            scl_i = 0 if (dut.scl_lo_n or slave_scl_lo) else 1
            sda_i = 0 if (dut.sda_lo_n or slave_sda_lo) else 1

            # DUT rising edge
            nxt = dut.step(req, scl_i, sda_i)

            # ---- slave updates (negedge class, after the DUT edge) ----
            n_slave_scl, n_slave_sda = slave_scl_lo, slave_sda_lo

            # SCL clock stretching. Two entry points:
            #  (a) SCL already low at request time: when the master first
            #      drives SCL low the slave releases it immediately if
            #      stretch == 0, otherwise holds for `stretch` extra beats;
            #  (b) SCL high at request time: the hold starts the first time
            #      the master releases SCL.
            # stretch == -1 means a permanent hold (timeout test).
            if not scl_init and dut.scl_lo_n and not scl_hold_started:
                scl_hold_started = True
                stretch_cnt = 0
                n_slave_scl = 1 if stretch != 0 else 0
            elif (scl_init and prev_m_scl_lo and not dut.scl_lo_n
                  and rises == 0 and stretch != 0):
                n_slave_scl = 1
                scl_hold_started = True
                stretch_cnt = 0
            if scl_hold_started and slave_scl_lo:
                if stretch == -1:
                    n_slave_scl = 1
                elif stretch_cnt >= stretch:
                    n_slave_scl = 0
                else:
                    n_slave_scl = 1
                    stretch_cnt += 1

            # SDA release: the master only samples the wire during its
            # S_HIGH_SAMPLE beat (its own SDA released). On pulse #release the
            # master's pulse_cnt is release-1, so free SDA on that beat.
            if (release > 0 and dut.pulse_cnt == release - 1
                    and dut.state == S_HIGH_SAMPLE
                    and scl_i == 1 and slave_sda_lo):
                n_slave_sda = 0

            t += 1
            out.append(_trace(t, scl_i, sda_i, dut, req,
                              slave_scl_lo, slave_sda_lo))

            # edge / protocol bookkeeping
            if not prev_scl and scl_i:
                rises += 1
            if not prev_scl and scl_i and sda_i:
                stop_seen += 1
            if prev_sda and not sda_i and scl_i and dut.state not in (
                    S_IDLE, S_FAST_OK):
                start_seen += 1

            # SCL wire phase-length checks. Only the recovery pulses
            # (S_LOW / S_HIGH_SAMPLE / S_HIGH_HOLD) must meet PHASE_LEN; the
            # STOP setup/edge and idle gaps are excluded. During clock
            # stretching the wire level is held, so the counters freeze (not
            # reset) until the expected level returns, and only complete
            # phases are measured against PHASE_LEN.
            in_low_state = dut.state == S_LOW
            in_high_state = dut.state in (S_HIGH_SAMPLE, S_HIGH_HOLD)
            if in_low_state or in_high_state:
                scl_active = 1
                if in_low_state:
                    if scl_i == 1:
                        pass  # stretch: freeze low_run
                    else:
                        low_run += 1
                        if 0 < high_run < PHASE_LEN:
                            errors += 1
                            out.append(
                                f"CHECK-FAIL scenario {idx}: high phase short")
                        high_run = 0
                else:
                    if scl_i == 0:
                        pass  # stretch: freeze high_run
                    else:
                        high_run += 1
                        if 0 < low_run < PHASE_LEN:
                            errors += 1
                            out.append(
                                f"CHECK-FAIL scenario {idx}: low phase short")
                        low_run = 0
            else:
                low_run = high_run = 0

            if dut.result_valid and not got_result:
                got_result = True
                # active recovery clocks exclude the request beat (DUT still
                # IDLE there); must be <= TIMEOUT (128)
                active_clocks = t - req_time - 1
                out.append(
                    f"DONE n={idx} t={t} latency={active_clocks} "
                    f"ok={dut.result_ok} allow={dut.allow_read} "
                    f"stop={stop_seen} start={start_seen} rises={rises}")
                if active_clocks > TIMEOUT:
                    errors += 1
                    out.append("CHECK-FAIL latency > 128")
                if bool(dut.result_ok) != bool(expect_ok):
                    errors += 1
                    out.append("CHECK-FAIL unexpected ok")
                if dut.result_ok:
                    if scl_active and stop_seen < 1:
                        errors += 1
                        out.append("CHECK-FAIL success without STOP")
                    if not dut.allow_read:
                        errors += 1
                        out.append("CHECK-FAIL success but allow low")
                else:
                    if dut.allow_read or dut.scl_lo_n or dut.sda_lo_n:
                        errors += 1
                        out.append("CHECK-FAIL failure state wrong")
                if start_seen:
                    errors += 1
                    out.append("CHECK-FAIL START generated")
                # a give-up must have issued exactly MAX_PULSES pulses;
                # clock stretching can add extra wire edges, so the edge
                # bound only applies to the non-stretched failure case
                if (not dut.result_ok and stretch == 0
                        and rises != MAX_PULSES + 1):
                    errors += 1
                    out.append(
                        f"CHECK-FAIL failure with {rises} rises, "
                        f"expected {MAX_PULSES + 1}")

            prev_scl, prev_sda = scl_i, sda_i
            prev_m_scl_lo = dut.scl_lo_n
            dut = nxt
            slave_scl_lo, slave_sda_lo = n_slave_scl, n_slave_sda
            if got_result:
                break
        if not got_result:
            errors += 1
            out.append(f"CHECK-FAIL scenario {idx}: no result")

        # idle gap
        for _ in range(6):
            scl_i = 0 if dut.scl_lo_n else 1
            sda_i = 0 if dut.sda_lo_n else 1
            t += 1
            out.append(_trace(t, scl_i, sda_i, dut, 0, 0, 0))
            prev_scl, prev_sda = scl_i, sda_i
            prev_m_scl_lo = dut.scl_lo_n
            dut = dut.step(0, scl_i, sda_i)

    out.append(f"END cycles={t} scenarios={len(scenarios)} errors={errors}")
    return "\n".join(out) + "\n", errors


def _trace(t, scl, sda, dut, req, ssl, ssd):
    return (
        f"TRACE t={t} scl={scl} sda={sda} scl_lo={dut.scl_lo_n} "
        f"sda_lo={dut.sda_lo_n} req={req} valid={dut.result_valid} "
        f"ok={dut.result_ok} allow={dut.allow_read} "
        f"state={STATE_NAME[dut.state]} pulse={dut.pulse_cnt} "
        f"timer={dut.timer} level={dut.level_cnt} ssl={ssl} ssd={ssd}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scen", required=True, help="scenario quadruple file")
    args = ap.parse_args()
    scenarios = []
    with open(args.scen, "r", encoding="ascii") as fh:
        for line in fh:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            scenarios.append(tuple(int(x) for x in line.split()[:4]))
    text, errors = run(scenarios)
    sys.stdout.write(text)
    sys.exit(1 if errors else 0)


if __name__ == "__main__":
    main()
