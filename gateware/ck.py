#
# This file is part of SLogic16U3.
#
# Copyright (c) 2026 Mackie Kannard-Smith <mackieks@users.noreply.github.com>
# SPDX-License-Identifier: BSD-2-Clause

"""CK: the CLK0/CLK1 pins of the input header (Sipeed "CK": reserved sampling clock input/trigger
output, not implemented by the stock firmware).

Board (Sipeed schematic, BANK1): DATA_CLK0 on H13 (IOB32A, GCLKT_1/BPLL_T_IN1) and DATA_CLK1 on G13
(IOB32B, GCLKC_1/BPLL_C_IN1), the two pins of one differential pair. CLK0 is the only free ball that can
feed a PLL directly (an external sample clock reference).

The direction is a build option (an IO standard that receives through the input dividers can't drive
3.3V levels):

- "in" : both pins deserialized by IDES8 like the channels (same FCLK/PCLK, same latency as the
         sampler), the words can replace CH14/CH15 in the captures (`swap`).
- "out": both pins driven (tristate, disabled at reset) from the sample clock: square waves (CLK0:
         sample_clk/(2*(div+1)), CLK1: half of it) or static levels. The words are the driven values.

Status for the host in both directions: current levels and rising edge counters (16-bit, wrapping).
"""

from migen import *
from migen.genlib.cdc import MultiReg, BusSynchronizer

from litex.gen import *

from litex.soc.interconnect.csr import *

# Constants ----------------------------------------------------------------------------------------

CK_NPINS = 2 # CLK0, CLK1.

# CK -----------------------------------------------------------------------------------------------

class CK(LiteXModule):
    """pads: [CLK0, CLK1] pads (None: no IOs, words driven by the user in "in", simulation)."""
    def __init__(self, pads, direction="in", ratio=8, cd="sample", cd_fast="sample_fast"):
        assert direction in ["in", "out"]
        assert (pads is None) or (len(pads) == CK_NPINS)
        self.direction = direction
        self.ratio     = ratio

        self.words = [Signal(ratio, name=f"ck{i}_word") for i in range(CK_NPINS)] # o: Samples (cd), first on the LSB.

        # Control (sys).
        self.swap   = Signal(reset=1)  # i: CLK0/CLK1 in place of CH14/CH15 in the captures.
        self.oe     = Signal(CK_NPINS) # i: Output enables ("out").
        self.static = Signal()         # i: Static levels instead of square waves ("out").
        self.level  = Signal(CK_NPINS) # i: Static levels ("out").
        self.div    = Signal(16, reset=49) # i: Square waves half period - 1, in cd cycles ("out").

        # Status (sys).
        self.levels = Signal(CK_NPINS)                                       # o: Current levels.
        self.edges  = [Signal(16, name=f"ck{i}_edges") for i in range(CK_NPINS)] # o: Rising edges.

        # # #

        sync = getattr(self.sync, cd)

        # Inputs: IDES8 (as the sampler), registered.
        if (direction == "in") and (pads is not None):
            for i in range(CK_NPINS):
                q = Signal(ratio)
                self.specials += Instance("IDES8",
                    i_D      = pads[i],
                    i_FCLK   = ClockSignal(cd_fast),
                    i_PCLK   = ClockSignal(cd),
                    i_CALIB  = 0,
                    i_RESET  = ResetSignal(cd),
                    **{f"o_Q{j}": q[j] for j in range(ratio)}
                )
                sync += self.words[i].eq(q)

        # Outputs: square waves or static levels, registered, tristate (disabled at reset).
        if direction == "out":
            oe     = Signal(CK_NPINS)
            static = Signal()
            level  = Signal(CK_NPINS)
            div    = Signal(16)
            self.specials += [
                MultiReg(self.oe,     oe,     cd),
                MultiReg(self.static, static, cd),
                MultiReg(self.level,  level,  cd),
                MultiReg(self.div,    div,    cd),
            ]
            count = Signal(16)
            wave  = Signal(CK_NPINS)
            sync += [
                If(count == 0,
                    count.eq(div),
                    wave[0].eq(~wave[0]),
                    If(wave[0], wave[1].eq(~wave[1])), # CLK1 toggles on CLK0 falling: half frequency.
                ).Else(
                    count.eq(count - 1),
                )
            ]
            self.o    = o    = Signal(CK_NPINS) # Driven values (cd, registered).
            self.o_oe = o_oe = Signal(CK_NPINS) # Output enables (cd, registered).
            sync += [
                o.eq(Mux(static, level, wave)),
                o_oe.eq(oe),
            ]
            for i in range(CK_NPINS):
                sync += self.words[i].eq(Replicate(o[i] & o_oe[i], ratio))
                if pads is not None:
                    t = TSTriple()
                    self.specials += t.get_tristate(pads[i])
                    self.comb += [
                        t.o.eq(o[i]),
                        t.oe.eq(o_oe[i]),
                    ]

        # Rising edges (within the words and across consecutive words) and levels.
        for i in range(CK_NPINS):
            w     = self.words[i]
            prev  = Signal()
            rises = Signal(ratio)
            count = Signal(16)
            self.comb += rises.eq(w & ~Cat(prev, w[:-1]))
            sync += [
                prev.eq(w[-1]),
                count.eq(count + sum(rises[j] for j in range(ratio))),
            ]
            edges_sync = BusSynchronizer(16, cd, "sys")
            self.submodules += edges_sync
            self.comb += [
                edges_sync.i.eq(count),
                self.edges[i].eq(edges_sync.o),
            ]
            self.specials += MultiReg(w[-1], self.levels[i])

    def add_csr(self):
        self._control = CSRStorage(fields=[
            CSRField("swap",   size=1,  offset=0,  reset=1,
                description="Captures: CLK0/CLK1 in place of CH14/CH15."),
            CSRField("oe",     size=2,  offset=4,  description="Output enables (CLK0, CLK1), outputs build only."),
            CSRField("static", size=1,  offset=8,  description="Static levels instead of square waves."),
            CSRField("level",  size=2,  offset=12, description="Static levels (CLK0, CLK1)."),
            CSRField("div",    size=16, offset=16, reset=49,
                description="Square waves: CLK0 = sample_clk/(2*(div+1)), CLK1 = CLK0/2."),
        ])
        self._status = CSRStatus(fields=[
            CSRField("levels",    size=2, offset=0, description="Current levels (CLK0, CLK1)."),
            CSRField("direction", size=1, offset=4, description="Build direction (0: inputs, 1: outputs)."),
        ])
        self._edges = CSRStatus(fields=[
            CSRField("ck0", size=16, offset=0,  description="CLK0 rising edges (wrapping)."),
            CSRField("ck1", size=16, offset=16, description="CLK1 rising edges (wrapping)."),
        ])
        self.comb += [
            self.swap.eq(self._control.fields.swap),
            self.oe.eq(self._control.fields.oe),
            self.static.eq(self._control.fields.static),
            self.level.eq(self._control.fields.level),
            self.div.eq(self._control.fields.div),
            self._status.fields.levels.eq(self.levels),
            self._status.fields.direction.eq(int(self.direction == "out")),
            self._edges.fields.ck0.eq(self.edges[0]),
            self._edges.fields.ck1.eq(self.edges[1]),
        ]
