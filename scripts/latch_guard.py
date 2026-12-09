#!/usr/bin/env python3
"""Lightweight structural latch guard for i2c_recovery.v.

This is NOT a replacement for Yosys (scripts/synth.sh does the real
synthesis check inside the Docker image). It provides a fast, dependency-free
guard that catches the common ways an accidental latch is introduced:

  * a combinational `always @(*)` / `always @(...)` block without clock edge;
  * an explicit latch primitive (latch, dlatch, ...);
  * an `output reg` driven by multiple always blocks;
  * a reg assigned in a clocked always block but missing an assignment on some
    branch (the classic inferred-latch pattern), verified by checking that the
    clocked block opens with default assignments to every reg it drives.

Exit code 0 = no structural latch risk detected.
"""

import re
import sys

PATH = "rtl/i2c_recovery.v"


def strip_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    return text


def main():
    with open(PATH, encoding="ascii") as fh:
        src = strip_comments(fh.read())
    errors = []

    if re.search(r"\b(dlatch|latch|adlatch|alatch)\b", src, re.I):
        errors.append("explicit latch primitive found")

    # every always block must be clocked (posedge/negedge)
    for m in re.finditer(r"always\s*@\s*\(([^)]*)\)", src):
        sens = m.group(1)
        if "edge" not in sens:
            errors.append(f"non-clocked always block: always @({sens.strip()})")

    # collect regs and the always block(s) driving them
    driven = {}
    blocks = re.findall(r"always\b.*?endmodule", src, flags=re.S)
    # split into individual always blocks more precisely
    always_blocks = re.findall(r"always\b(?:(?!endmodule).)*?(?=\balways\b|endmodule)",
                               src, flags=re.S)
    for bi, blk in enumerate(always_blocks):
        for reg in re.findall(r"^\s*(?:output\s+)?reg\s+(?:\[[^\]]+\]\s*)?(\w+)",
                              src, flags=re.M):
            if re.search(r"\b" + re.escape(reg) + r"\s*<=", blk):
                driven.setdefault(reg, []).append(bi)
    multi = {r: b for r, b in driven.items() if len(set(b)) > 1}
    if multi:
        errors.append(f"regs driven from multiple always blocks: {multi}")

    # Each clocked block follows the pattern:
    #   if (!rst_n) begin ... end else begin <defaults> if/case ... end
    # Verify every driven reg gets a default assignment in that post-reset
    # section before the first inner if/case branch (the latch guard).
    for blk in always_blocks:
        regs_here = {r for r in driven
                     if re.search(r"\b" + re.escape(r) + r"\s*<=", blk)}
        # take text after the reset branch's 'end else begin'
        m = re.search(r"end\s*else\s*begin(.*)", blk, flags=re.S)
        section = m.group(1) if m else blk[blk.index(")") + 1:]
        head = re.split(r"\b(?:if|case)\b", section, maxsplit=1)[0]
        for r in sorted(regs_here):
            if not re.search(r"\b" + re.escape(r) + r"\s*<=", head):
                errors.append(
                    f"reg '{r}' has no default assignment before branching")

    if errors:
        print("LATCH-GUARD-FAIL")
        for e in errors:
            print(" -", e)
        return 1
    print("LATCH-GUARD-OK: single clocked always block, defaults present, "
          "no latch primitives")
    return 0


if __name__ == "__main__":
    sys.exit(main())
