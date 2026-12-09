#!/usr/bin/env python3
"""Cycle-accurate reference simulator for i2c_recovery.v.

The FSM, counters and timing rules mirror rtl/i2c_recovery.v one-to-one, and
the slave model mirrors sim/tb_i2c_recovery.v (posedge DUT sample, negedge
slave update). It exists so the HTTP service (and local regression) can run
without an installed Verilog simulator; when iverilog is available the server
uses the real RTL instead.

Takes a scenario file (one "sda_init scl_init release stretch" quadruple per
line; '#' comments and blank lines are ignored) and prints the same
TRACE/REQ/DONE/END text the Verilog TB emits.

STOP is counted from the sampled waveform with the protocol definition:
SDA 0->1 while SCL is high on both adjacent samples ("SCL held high while
SDA rises"). The DONE stop counter therefore always equals the number of
true STOP edges visible in that scenario's TRACE rows.
"""

import argparse
import sys

PHASE_LEN = 4
SAMPLE_LEN = 2
MAX_PULSES = 9
TIMEOUT = 128

(S_IDLE, S_FAST_OK, S_LOW, S_HIGH_HOLD, S_HIGH_SAMPLE,
 S_DONE_OK, S_DONE_FAIL) = range(7)
STATE_NAME = {
    S_IDLE: "0", S_FAST_OK: "1", S_LOW: "2", S_HIGH_HOLD: "3",
    S_HIGH_SAMPLE: "4", S_DONE_OK: "5", S_DONE_FAIL: "6",
}

# States in which the FSM is actively clocking recovery pulses (the SCL
# wire phase-length checker only watches these).
PULSE_STATES = (S_LOW, S_HIGH_HOLD, S_HIGH_SAMPLE)
HIGH_STATES = (S_HIGH_HOLD, S_HIGH_SAMPLE)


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

        # Hard timeout has priority over the active FSM, but not over the
        # terminal DONE states' own one-beat handshake.
        if (self.state != S_IDLE and self.state not in (S_DONE_OK, S_DONE_FAIL)
                and self.timer == TIMEOUT - 1):
            n.state = S_IDLE
            n.scl_lo_n = n.sda_lo_n = 0
            n.result_valid, n.result_ok = 1, 0
            n.allow_read = 0
            n.level_cnt = n.pulse_cnt = 0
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
            n.allow_read = 1

        elif self.state == S_LOW:
            n.scl_lo_n, n.sda_lo_n = 1, 1
            if scl_i == 1:
                n.level_cnt = 0
            elif self.level_cnt >= PHASE_LEN - 1:
                n.scl_lo_n = 0
                n.state, n.level_cnt = S_HIGH_HOLD, 0

        elif self.state == S_HIGH_HOLD:
            n.scl_lo_n, n.sda_lo_n = 0, 1
            if scl_i == 0:
                n.level_cnt = 0
            elif self.level_cnt >= PHASE_LEN - 1:
                n.sda_lo_n = 0
                n.state, n.level_cnt = S_HIGH_SAMPLE, 0

        elif self.state == S_HIGH_SAMPLE:
            n.scl_lo_n, n.sda_lo_n = 0, 0
            if scl_i == 0:
                n.level_cnt = 0
            elif sda_i == 1:
                # SDA rose while SCL stayed high: the generated STOP.
                n.state, n.level_cnt = S_DONE_OK, 0
            elif self.level_cnt >= SAMPLE_LEN - 1:
                n.level_cnt = 0
                if self.pulse_cnt >= MAX_PULSES - 1:
                    n.state = S_DONE_FAIL
                    n.scl_lo_n = n.sda_lo_n = 0
                    n.allow_read = 0
                else:
                    n.state = S_LOW
                    n.scl_lo_n = n.sda_lo_n = 1
                    n.pulse_cnt = self.pulse_cnt + 1

        elif self.state == S_DONE_OK:
            n.scl_lo_n = n.sda_lo_n = 0
            n.state, n.result_valid, n.result_ok = S_IDLE, 1, 1
            n.allow_read = 1

        elif self.state == S_DONE_FAIL:
            n.scl_lo_n = n.sda_lo_n = 0
            n.state, n.result_valid, n.result_ok = S_IDLE, 1, 0
            n.allow_read = 0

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
        valid_beats = 0
        low_run = high_run = 0
        scl_active = 0
        stretch_cnt = 0
        scl_hold_started = False
        prev_scl = prev_sda = 1
        prev_m_scl_lo = 0
        got_result = False
        expect_ok = expected_success(sda_init, scl_init, release, stretch)
        out.append(f"REQ n={idx} sda_init={sda_init} scl_init={scl_init} "
                   f"release={release} stretch={stretch} t={t}")

        for cycle in range(TIMEOUT + 10):
            req = 1 if cycle == 0 else 0

            # ---- posedge E_c: sample the wired levels from current regs ----
            scl_i = 0 if (dut.scl_lo_n or slave_scl_lo) else 1
            sda_i = 0 if (dut.sda_lo_n or slave_sda_lo) else 1

            nxt = dut.step(req, scl_i, sda_i)

            t += 1
            # TRACE row mirrors the Verilog TB: wire levels sampled at this
            # edge plus the DUT registers BEFORE this edge's NBA updates.
            out.append(_trace(t, scl_i, sda_i, dut, req,
                              slave_scl_lo, slave_sda_lo))
            if dut.result_valid:
                valid_beats += 1

            # ---- edge bookkeeping over the sampled trace (posedge block) ----
            if not prev_scl and scl_i:
                rises += 1
            # True STOP: SDA low->high while SCL is high on both samples.
            if (not prev_sda and sda_i and prev_scl and scl_i):
                stop_seen += 1
            # START forbidden: SDA high->low while SCL is high once the FSM
            # has left IDLE/FAST_OK.
            if (prev_sda and not sda_i and scl_i and
                    dut.state not in (S_IDLE, S_FAST_OK)):
                start_seen += 1

            # ---- SCL wire phase-length checks (pulse states only) ----
            in_low_state = dut.state == S_LOW
            in_high_state = dut.state in HIGH_STATES
            if in_low_state or in_high_state:
                scl_active = 1
                if in_low_state:
                    if scl_i == 1:
                        pass  # stretch / not yet low: freeze low_run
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
                # active recovery clocks exclude the request beat; must be
                # <= TIMEOUT (128). This index matches the TB's corrected
                # latency measured from the request-sampling edge.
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
                    # fast path (bus already free) has no pulse and no STOP
                    if scl_active and stop_seen < 1:
                        errors += 1
                        out.append("CHECK-FAIL success without STOP")
                    if stop_seen > 1:
                        errors += 1
                        out.append("CHECK-FAIL more than one STOP")
                    if not dut.allow_read:
                        errors += 1
                        out.append("CHECK-FAIL success but allow low")
                else:
                    if dut.allow_read:
                        errors += 1
                        out.append("CHECK-FAIL failure but allow high")
                    if dut.scl_lo_n or dut.sda_lo_n:
                        errors += 1
                        out.append("CHECK-FAIL failure but lines still driven")
                if start_seen:
                    errors += 1
                    out.append("CHECK-FAIL START generated")
                if valid_beats != 1:
                    errors += 1
                    out.append(
                        f"CHECK-FAIL result_valid pulses={valid_beats} "
                        f"expected 1")
                # A clean (unstretched, SCL high at request) give-up issues
                # exactly MAX_PULSES pulse high rises and no STOP.
                if (not dut.result_ok and scl_init == 1 and stretch == 0
                        and release == -1 and rises != MAX_PULSES):
                    errors += 1
                    out.append(
                        f"CHECK-FAIL give-up rises={rises} "
                        f"expected {MAX_PULSES}")

            # ---- negedge N_c: slave behaviour, mirroring the TB ----
            # Reads the DUT outputs as updated by E_c (`nxt`); the TB's
            # prev_m_scl_lo entering this negedge equals dut.scl_lo_n
            # (the enable left by the previous posedge). NBA semantics are
            # honoured: the trigger and the counting block both read the
            # OLD hold/counter/slave state.
            scl_negedge = 0 if (nxt.scl_lo_n or slave_scl_lo) else 1
            n_slave_scl = slave_scl_lo
            n_slave_sda = slave_sda_lo
            old_hold = scl_hold_started
            old_cnt = stretch_cnt

            # (a) SCL already low at request: first master drive starts the
            #     stretch window; stretch==0 releases immediately.
            if not scl_init and nxt.scl_lo_n and not scl_hold_started:
                scl_hold_started = True
                stretch_cnt = 0
                n_slave_scl = 1 if stretch != 0 else 0
            # (b) SCL high at request: the window starts on the first master
            #     release of SCL (before the first sampled rise).
            elif (scl_init and dut.scl_lo_n and not nxt.scl_lo_n
                  and rises == 0 and stretch != 0 and not scl_hold_started):
                scl_hold_started = True
                stretch_cnt = 0
                n_slave_scl = 1

            # Count / release the stretch window (-1 = permanent hold).
            if old_hold and slave_scl_lo:
                if stretch == -1:
                    n_slave_scl = 1
                elif old_cnt >= stretch:
                    n_slave_scl = 0
                else:
                    n_slave_scl = 1
                    stretch_cnt = old_cnt + 1

            # SDA release on the configured pulse's sample window.
            if (release > 0 and nxt.pulse_cnt == release - 1
                    and nxt.state == S_HIGH_SAMPLE
                    and scl_negedge == 1 and slave_sda_lo):
                n_slave_sda = 0

            prev_scl, prev_sda = scl_i, sda_i
            prev_m_scl_lo = nxt.scl_lo_n
            dut = nxt
            slave_scl_lo, slave_sda_lo = n_slave_scl, n_slave_sda
            if got_result:
                break
        if not got_result:
            errors += 1
            out.append(f"CHECK-FAIL scenario {idx}: no result")

        # idle gap: slave releases everything; DUT returns to IDLE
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


def read_scenarios(path):
    scenarios = []
    with open(path, "r", encoding="ascii") as fh:
        for line in fh:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            scenarios.append(tuple(int(x) for x in line.split()[:4]))
    return scenarios


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scen", required=True, help="scenario quadruple file")
    args = ap.parse_args()
    scenarios = read_scenarios(args.scen)
    text, errors = run(scenarios)
    sys.stdout.write(text)
    sys.exit(1 if errors else 0)


if __name__ == "__main__":
    main()
