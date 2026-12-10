#
# This file is part of SLogic16U3.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Sync: leader reference clock and strobe (low at the capture start, high 2 cycles later, latched; wave
mode; low when the capture stops), follower strobe edge timestamp (cycle and sample in the word, first edge
after the capture start only), a leader driving a follower, and the hardware target CSR map (Migen sim)."""

import unittest

from migen import *

from litex.gen import *

from gateware.sync import Sync

RATIO = 8

# Helpers ------------------------------------------------------------------------------------------

def wait(n):
    for _ in range(n):
        yield

def pulse(sig):
    yield sig.eq(1)
    yield
    yield sig.eq(0)

# Tests --------------------------------------------------------------------------------------------

class TestSync(unittest.TestCase):
    def test_leader(self):
        """Reference: sample clock/4, 50% duty. Strobe: rising edge latched 2 cycles after the start, held
        (or toggled every div+1 cycles in wave mode), low once the capture stops."""
        dut = Sync("leader", cd="sys", cd_fast=None)
        out = []

        def gen():
            yield dut.enable.eq(1)
            yield dut.div.eq(3)
            yield from wait(8)
            # Capture 1 (held strobe).
            yield dut.capture_running.eq(1)
            yield from pulse(dut.capture_started)
            yield from wait(20)
            yield dut.capture_running.eq(0)
            yield from wait(6)
            # Capture 2 (wave).
            yield dut.wave.eq(1)
            yield from wait(4)
            yield dut.capture_running.eq(1)
            yield from pulse(dut.capture_started)
            yield from wait(30)

        def mon():
            for _ in range(80):
                out.append(((yield dut.o), (yield dut.oe), (yield dut.strobe_seen), (yield dut.strobe_cycle),
                    (yield dut.start_cycle)))
                yield

        run_simulation(dut, [gen(), mon()])
        ref    = [o & 1 for o, *_ in out[10:]]
        strobe = [(o >> 1) & 1 for o, *_ in out]
        # Reference: 2 high, 2 low.
        for i in range(len(ref) - 4):
            self.assertEqual(ref[i], 1 - ref[i + 2])
        self.assertEqual(sum(ref[:40]), 20)
        # Capture 1: rises once, held, then low after the stop.
        rises = [i for i in range(1, len(strobe)) if strobe[i] and not strobe[i - 1]]
        self.assertGreaterEqual(len(rises), 2)
        r1 = rises[0]
        self.assertTrue(all(strobe[r1:r1 + 15]))
        self.assertEqual(strobe[r1 + 20], 0)
        # Capture 2: wave of half period div+1 = 4 cycles after the edge.
        r2 = rises[1]
        self.assertEqual(strobe[r2:r2 + 16], [1, 1, 1, 1, 0, 0, 0, 0]*2)
        # Latched: strobe edge 2 cycles after the start (o is registered: on the pin one cycle later).
        o, oe, seen, strobe_cycle, start_cycle = out[-1]
        self.assertTrue(seen and oe)
        self.assertEqual(strobe_cycle - start_cycle, 2)

    def test_follower(self):
        """Strobe timestamp: the word and the first sample of the first rising edge after the capture
        start; later edges ignored; nothing latched before the start."""
        dut = Sync("follower", cd="sys", cd_fast=None)
        res = {}

        def gen():
            yield from wait(4)
            yield dut.word.eq(0b00001111) # Edge before the start: ignored.
            yield from wait(2)
            yield dut.word.eq(0)
            yield from wait(3)
            yield from pulse(dut.capture_started)
            yield from wait(9)            # The edge: 10 cycles after the start, sample 5.
            yield dut.word.eq(0b11100000)
            yield
            yield dut.word.eq(0xff)
            yield from wait(3)
            yield dut.word.eq(0b00010000) # Fall then rise: ignored.
            yield from wait(2)
            yield dut.word.eq(0)
            yield from wait(6)
            res["seen"]   = (yield dut.strobe_seen)
            res["bit"]    = (yield dut.strobe_bit)
            res["strobe"] = (yield dut.strobe_cycle)
            res["start"]  = (yield dut.start_cycle)

        run_simulation(dut, gen())
        self.assertEqual(res["seen"], 1)
        self.assertEqual(res["bit"], 5)
        self.assertEqual((res["strobe"] - res["start"])*RATIO + res["bit"], 10*RATIO + 5)

    def test_leader_to_follower(self):
        """A leader's strobe into a follower (the pin seen by all the follower's samples of a cycle, a few
        cycles later): the strobe positions P = (strobe - start)*8 + bit differ by the latency, whatever the
        delay between the two captures' starts."""
        class DUT(LiteXModule):
            def __init__(self):
                self.leader   = Sync("leader",   cd="sys", cd_fast=None)
                self.follower = Sync("follower", cd="sys", cd_fast=None)
                d = Signal(3)
                self.sync += d.eq(Cat(self.leader.o[1], d[:-1])) # 3 cycles of wires/IOs.
                self.comb += self.follower.word.eq(Replicate(d[-1], RATIO))
        positions = []
        for gap in [5, 17]:
            dut = DUT()
            res = {}
            def gen():
                yield dut.leader.enable.eq(1)
                yield from wait(4)
                yield dut.follower.capture_running.eq(1)
                yield from pulse(dut.follower.capture_started)
                yield from wait(gap)
                yield dut.leader.capture_running.eq(1)
                yield from pulse(dut.leader.capture_started)
                yield from wait(20)
                for name, s in [("l", dut.leader), ("f", dut.follower)]:
                    res[name] = ((yield s.strobe_cycle) - (yield s.start_cycle))*RATIO + (yield s.strobe_bit)
            run_simulation(dut, gen())
            positions.append((res["l"], res["f"], gap))
        for pl, pf, gap in positions:
            # The follower's capture started gap + 1 cycles earlier; its latch sees the strobe 5 cycles after
            # the leader's (o register, 3 delay stages, the follower's latch register).
            self.assertEqual(pf - pl, (gap + 1 + 5)*RATIO)

if __name__ == "__main__":
    unittest.main()
