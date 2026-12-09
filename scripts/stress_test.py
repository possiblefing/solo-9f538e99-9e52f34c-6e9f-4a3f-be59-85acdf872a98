#!/usr/bin/env python3
"""Randomized stress test for the reference simulator / RTL contract.

Generates only self-consistent scenarios (no contradictory initial-state /
release combinations), derives the physically expected result, and asserts the
DUT matches on every run with latency <= 128 and no START edge.
"""

import random
import sys

sys.path.insert(0, "sim")
import ref_sim  # noqa: E402


def main():
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 20261209
    count = int(sys.argv[2]) if len(sys.argv) > 2 else 80
    random.seed(seed)
    mismatches = over_128 = starts = fast = 0

    for _ in range(count):
        sda_init = random.choice((0, 1))
        scl_init = random.choice((0, 1))
        release = random.choice((-1, 1, 2, 3, 5, 8, 9))
        stretch = random.choice((-1, 0, 1, 4, 8, 16, 30))

        if sda_init == 1 and scl_init == 1:
            expect_fail = False       # fast path always succeeds
            fast += 1
        else:
            expect_fail = (stretch == -1) or (release == -1 and sda_init == 0)

        text, builtin_errors = ref_sim.run(
            [(sda_init, scl_init, release, stretch)])
        done = next(l for l in text.splitlines() if l.startswith("DONE"))
        ok = "ok=1" in done
        latency = int(done.split("latency=")[1].split()[0])
        start_edges = int(done.split("start=")[1].split()[0])

        if ok == expect_fail:
            mismatches += 1
            print("MISMATCH", (sda_init, scl_init, release, stretch), done)
        if latency > ref_sim.TIMEOUT:
            over_128 += 1
        if start_edges != 0:
            starts += 1
        if builtin_errors != 0:
            mismatches += 1
            print("BUILTIN-ERROR", (sda_init, scl_init, release, stretch))

    print(f"ran={count} fast_path={fast} mismatches={mismatches} "
          f"latency_over_128={over_128} start_edges={starts}")
    if mismatches or over_128 or starts:
        print("RANDOM STRESS FAIL")
        return 1
    print("RANDOM STRESS OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
