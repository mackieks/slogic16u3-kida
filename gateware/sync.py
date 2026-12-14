#
# This file is part of SLogic16U3.
#
# Copyright (c) 2026 Mackie Kannard-Smith <mackieks@users.noreply.github.com>
# SPDX-License-Identifier: BSD-2-Clause

"""Sync: two (or more) analyzers sampling in lockstep through the CLK0/CLK1 header pins (--sync, CSR bank ck_sync).

- leader: CLK0 drives a reference clock (sample clock/4: 25MHz), CLK1 a start strobe. The strobe rises a
  few cycles after the leader's capture starts and goes back low when its capture stops; in wave mode it
  then toggles every div+1 sample cycles (a known signal to check the alignment on channels).
- follower: its sample PLL takes CLK0 as reference (gateware/crg.py: the follower samples on the leader's
  clock, no drift), CLK1 is deserialized by IDES8 as the channels (same clocks, same latency).

Both latch, in the sample clock domain, the cycle of their capture start (`start_cycle`: the cycle of the
first captured word, sample 0) and the cycle of the strobe's rising edge (`strobe_cycle`, the leader:
when it drives CLK1 high; the follower: the IDES8 word where CLK1 rises, `strobe_bit` its first sample in
it). The strobe position in a capture, in base samples (base rate: 8 per cycle):

    P = (strobe_cycle - start_cycle)*8 + strobe_bit

Follower sample j and leader sample j + P_leader - P_follower + L see the same instant (base rate), L: the
leader's strobe output to its inputs latency (a constant of the gateware, calibrated once with CLK1 also
wired to a channel). The follower arms at its capture start (the first rising edge after it is latched):
start the follower's capture, then the leader's.
"""

from migen import *
from migen.genlib.cdc import MultiReg, PulseSynchronizer

from litex.gen import *

from litex.soc.interconnect.csr import *

# Constants ----------------------------------------------------------------------------------------

SYNC_ROLES      = ["leader", "follower"]
SYNC_REF_DIV    = 4  # Reference clock: sample clock/4 (25MHz from 100MHz).
SYNC_CYCLE_BITS = 48

# Sync ---------------------------------------------------------------------------------------------

class Sync(LiteXModule):
    """pads: [CLK0, CLK1] pads, None: no IOs (leader: outputs on self.o/self.oe; follower: self.word, CLK1
    IDES8 word, driven by the user: simulation). capture_started/capture_running: the analyzer's capture
    start pulse and running state (cd clock domain)."""
    def __init__(self, role, pads=None, ratio=8, cd="sample", cd_fast="sample_fast",
        capture_started=None, capture_running=None):
        assert role in SYNC_ROLES
        self.role  = role
        self.ratio = ratio

        # Control (sys).
        self.enable = Signal()          # Leader: drive CLK0 (reference) and CLK1 (strobe).
        self.wave   = Signal()          # Leader: CLK1 toggles after the strobe edge.
        self.div    = Signal(16, reset=49)
        self.locked = Signal()          # i: Sample PLL locked (asynchronous).

        # Status (sys).
        self.start_cycle  = Signal(SYNC_CYCLE_BITS)
        self.strobe_cycle = Signal(SYNC_CYCLE_BITS)
        self.strobe_bit   = Signal(3)
        self.strobe_seen  = Signal()

        # Capture (cd).
        self.capture_started = capture_started if capture_started is not None else Signal()
        self.capture_running = capture_running if capture_running is not None else Signal()

        # # #

        sync = getattr(self.sync, cd)

        # Sample cycles counter, start/strobe latches (cd) -----------------------------------------
        cycle        = Signal(SYNC_CYCLE_BITS)
        start_cycle  = Signal(SYNC_CYCLE_BITS)
        strobe_cycle = Signal(SYNC_CYCLE_BITS)
        strobe_bit   = Signal(3)
        strobe_seen  = Signal()
        sync += cycle.eq(cycle + 1)
        sync += If(self.capture_started,
            start_cycle.eq(cycle),
            strobe_seen.eq(0),
        )
        self.specials += [
            MultiReg(start_cycle,  self.start_cycle),
            MultiReg(strobe_cycle, self.strobe_cycle),
            MultiReg(strobe_bit,   self.strobe_bit),
            MultiReg(strobe_seen,  self.strobe_seen),
        ]

        # Leader: reference clock and strobe -------------------------------------------------------
        if role == "leader":
            enable = Signal()
            wave   = Signal()
            div    = Signal(16)
            self.specials += [
                MultiReg(self.enable, enable, cd),
                MultiReg(self.wave,   wave,   cd),
                MultiReg(self.div,    div,    cd),
            ]
            ref_count = Signal(max=SYNC_REF_DIV)
            ref       = Signal()
            sync += [
                ref_count.eq(ref_count + 1),
                ref.eq(ref_count >= SYNC_REF_DIV//2),
            ]
            # Strobe: low at the capture start (a rising edge even if it was high), high 2 cycles
            # later (latched), then held or toggled every div+1 cycles; low when the capture stops.
            strobe = Signal()
            delay  = Signal(2)
            count  = Signal(16)
            sync += [
                If(self.capture_started,
                    strobe.eq(0),
                    delay.eq(2),
                ).Elif(delay != 0,
                    delay.eq(delay - 1),
                    If(delay == 1,
                        strobe.eq(1),
                        strobe_cycle.eq(cycle),
                        strobe_bit.eq(0),
                        strobe_seen.eq(1),
                        count.eq(div),
                    )
                ).Elif(~self.capture_running,
                    strobe.eq(0),
                ).Elif(wave & strobe_seen,
                    If(count == 0,
                        count.eq(div),
                        strobe.eq(~strobe),
                    ).Else(
                        count.eq(count - 1),
                    )
                )
            ]
            self.o  = o  = Signal(2) # CLK0, CLK1 (cd, registered).
            self.oe = oe = Signal()
            sync += [
                o.eq(Cat(ref, strobe)),
                oe.eq(enable),
            ]
            if pads is not None:
                for i in range(2):
                    t = TSTriple()
                    self.specials += t.get_tristate(pads[i])
                    self.comb += [
                        t.o.eq(o[i]),
                        t.oe.eq(oe),
                    ]

        # Follower: CLK1 strobe detection -------------------------------------------------------------
        if role == "follower":
            self.word = word = Signal(ratio) # CLK1 IDES8 word (cd), first sample on bit 0.
            if pads is not None:
                q = Signal(ratio)
                self.specials += Instance("IDES8",
                    i_D      = pads[1],
                    i_FCLK   = ClockSignal(cd_fast),
                    i_PCLK   = ClockSignal(cd),
                    i_CALIB  = 0,
                    i_RESET  = ResetSignal(cd),
                    **{f"o_Q{j}": q[j] for j in range(ratio)}
                )
                sync += word.eq(q) # As the channels (GW5ASampler): one register after IDES8.
            armed = Signal()
            prev  = Signal()
            rises = Signal(ratio)
            first = Signal(3)
            self.comb += rises.eq(word & ~Cat(prev, word[:-1]))
            self.comb += [If(rises[j], first.eq(j)) for j in reversed(range(ratio))] # Lowest set bit.
            sync += [
                prev.eq(word[-1]),
                If(self.capture_started,
                    armed.eq(1),
                ).Elif(armed & (rises != 0),
                    armed.eq(0),
                    strobe_cycle.eq(cycle),
                    strobe_bit.eq(first),
                    strobe_seen.eq(1),
                )
            ]

    def add_csr(self):
        self._control = CSRStorage(fields=[
            CSRField("enable", size=1,  offset=0, description="Leader: drive CLK0 (reference) and CLK1 (strobe)."),
            CSRField("wave",   size=1,  offset=1, description="Leader: CLK1 toggles every div+1 sample cycles after the strobe edge."),
            CSRField("div",    size=16, offset=16, reset=49, description="Leader: CLK1 wave half period - 1 (sample cycles)."),
        ])
        self._status = CSRStatus(fields=[
            CSRField("leader",      size=1, offset=0, description="Build role (1: leader, 0: follower)."),
            CSRField("strobe_seen", size=1, offset=1, description="Strobe latched since the capture start."),
            CSRField("strobe_bit",  size=3, offset=4, description="Follower: first sample of the strobe edge in its word."),
            CSRField("locked",      size=1, offset=8, description="Sample PLL locked (follower: on the leader's reference)."),
        ])
        locked = Signal()
        self.specials += MultiReg(self.locked, locked)
        self._start_cycle  = CSRStatus(64, description="Sample cycle of the capture start (sample 0).")
        self._strobe_cycle = CSRStatus(64, description="Sample cycle of the strobe rising edge.")
        self.comb += [
            self.enable.eq(self._control.fields.enable),
            self.wave.eq(self._control.fields.wave),
            self.div.eq(self._control.fields.div),
            self._status.fields.leader.eq(int(self.role == "leader")),
            self._status.fields.strobe_seen.eq(self.strobe_seen),
            self._status.fields.strobe_bit.eq(self.strobe_bit),
            self._status.fields.locked.eq(locked),
            self._start_cycle.status.eq(self.start_cycle),
            self._strobe_cycle.status.eq(self.strobe_cycle),
        ]
