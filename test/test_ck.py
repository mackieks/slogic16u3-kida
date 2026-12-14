#
# This file is part of SLogic16U3.
#
# Copyright (c) 2026 Mackie Kannard-Smith <mackieks@users.noreply.github.com>
# SPDX-License-Identifier: BSD-2-Clause

"""CK: rising edge counters and levels (inputs), square waves/static levels/output enables (outputs),
CSR fields, and the CH14/CH15 swap of the hardware target (Migen sim, no IOs)."""

import os
import random
import tempfile
import unittest

from migen import *

from gateware.ck import CK

RATIO = 8

# Helpers ------------------------------------------------------------------------------------------

def rising_edges(bits, prev=0):
    """Rising edges of a list of bits after the level prev."""
    n = 0
    for b in bits:
        n += int(b and not prev)
        prev = b
    return n

def wait(n):
    for _ in range(n):
        yield

# Tests --------------------------------------------------------------------------------------------

class TestCK(unittest.TestCase):
    def test_inputs_edges_levels(self):
        """Edge counters and levels against a model on random words (both pins)."""
        prng  = random.Random(1)
        dut   = CK(pads=None, direction="in", ratio=RATIO, cd="sys", cd_fast=None)
        words = [[prng.randrange(2**RATIO) for _ in range(200)] for _ in range(2)]
        # Long runs too: edges across word boundaries only.
        for i in range(2):
            words[i] += [0x00, 0xff, 0xff, 0x00, 0x80, 0x01, 0x00]
        result = {}
        def generator():
            for n in range(len(words[0])):
                for i in range(2):
                    yield dut.words[i].eq(words[i][n])
                yield
            yield from wait(40) # BusSynchronizer/MultiReg latency.
            result["edges"]  = [(yield dut.edges[0]), (yield dut.edges[1])]
            result["levels"] = (yield dut.levels)
        run_simulation(dut, generator())
        for i in range(2):
            bits = [(w >> j) & 1 for w in words[i] for j in range(RATIO)]
            self.assertEqual(result["edges"][i], rising_edges(bits) % 2**16, f"CLK{i}")
            self.assertEqual((result["levels"] >> i) & 1, bits[-1], f"CLK{i}")

    def test_outputs_square_waves(self):
        """CLK0 toggles every div+1 cycles, CLK1 at half of it; words/edges follow the enabled outputs."""
        dut  = CK(pads=None, direction="out", ratio=RATIO, cd="sys", cd_fast=None)
        div  = 3
        o    = []
        info = {}
        def generator():
            yield dut.div.eq(div)
            yield dut.oe.eq(0b11)
            yield from wait(8)
            for _ in range(64):
                o.append(((yield dut.o), (yield dut.o_oe), (yield dut.words[0]), (yield dut.words[1])))
                yield
            yield from wait(40)
            info["edges"] = [(yield dut.edges[0]), (yield dut.edges[1])]
        run_simulation(dut, generator())
        ck0 = [v[0] & 1 for v in o]
        ck1 = [(v[0] >> 1) & 1 for v in o]
        self.assertTrue(all(v[1] == 0b11 for v in o))
        # Run lengths: div+1 for CLK0, 2*(div+1) for CLK1 (first run may be partial).
        def runs(bits):
            r, n = [], 1
            for a, b in zip(bits, bits[1:]):
                if a == b:
                    n += 1
                else:
                    r.append(n)
                    n = 1
            return r[1:]
        self.assertEqual(set(runs(ck0)), {div + 1})
        self.assertEqual(set(runs(ck1)), {2*(div + 1)})
        # Words: the driven values (one cycle later), replicated.
        for n in range(1, len(o)):
            self.assertEqual(o[n][2], 0xff*ck0[n - 1])
            self.assertEqual(o[n][3], 0xff*ck1[n - 1])
        self.assertGreater(info["edges"][0], info["edges"][1])

    def test_outputs_static_and_disabled(self):
        """Outputs disabled at reset (words low), static levels when enabled."""
        dut  = CK(pads=None, direction="out", ratio=RATIO, cd="sys", cd_fast=None)
        info = {}
        def generator():
            yield from wait(8)
            info["reset"] = ((yield dut.o_oe), (yield dut.words[0]), (yield dut.words[1]))
            yield dut.static.eq(1)
            yield dut.level.eq(0b10)
            yield dut.oe.eq(0b11)
            yield from wait(8)
            info["static"] = ((yield dut.o), (yield dut.words[0]), (yield dut.words[1]))
            yield dut.oe.eq(0b01)
            yield from wait(8)
            info["ck1_off"] = ((yield dut.o_oe), (yield dut.words[1]))
        run_simulation(dut, generator())
        self.assertEqual(info["reset"], (0, 0, 0))
        self.assertEqual(info["static"], (0b10, 0x00, 0xff))
        self.assertEqual(info["ck1_off"], (0b01, 0x00))

    def test_csr_and_target(self):
        """Hardware targets elaborate with CK (both directions), CSR bank 5, fields and the swap."""
        from litex.soc.integration.builder import Builder
        from litex_boards.platforms import sipeed_slogic16u3
        from slogic_16u3 import SLogicSoC
        for direction in ["in", "out"]:
            platform = sipeed_slogic16u3.Platform(toolchain="gowin")
            soc      = SLogicSoC(platform, ck=direction)
            with tempfile.TemporaryDirectory() as d:
                builder = Builder(soc, output_dir=d, csr_csv=os.path.join(d, "csr.csv"))
                builder.build(run=False)
                csv = open(os.path.join(d, "csr.csv")).read()
            regs = {}
            for line in csv.splitlines():
                f = line.split(",")
                if f[0] in ["csr_register", "csr_base"]:
                    regs[f[1]] = int(f[2], 16)
            self.assertEqual(regs["ck"],         0x2800, direction)
            self.assertEqual(regs["ck_control"], 0x2800, direction)
            self.assertEqual(regs["ck_status"],  0x2804, direction)
            self.assertEqual(regs["ck_edges"],   0x2808, direction)
            self.assertEqual(soc.ck._control.storage.reset.value, 1 | (49 << 16))

if __name__ == "__main__":
    unittest.main()
