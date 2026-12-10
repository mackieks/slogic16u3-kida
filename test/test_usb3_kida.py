#
# This file is part of SLogic16U3.
#
# SPDX-License-Identifier: BSD-2-Clause

"""USB3 stack "kida" (Gowin USB 3.0 PHY IP + Kenta Ida's stack): the LiteX side, against models of the
stack's ports (Migen sim, sys and usb clock domains): EP0 SoC bus bridge (posted writes then reads in
order, the read data into xb_ram, xb_done), EP1 IN stream (64 -> 32-bit, last, epoch: stale data dropped,
in_flush), descriptor ROM, elaboration of the hardware target."""

import random
import unittest

from migen import *
from migen.sim import passive

from litex.gen import *

from litex.soc.interconnect import wishbone

from gateware.usb3_kida import USB3KIDAEP0Bridge, USB3KIDAStream, usb3_kida_descriptor_rom

CLOCKS = {"sys": 16, "usb": 8} # 62.5MHz / 125MHz.

# Helpers ------------------------------------------------------------------------------------------

def wait(n):
    for _ in range(n):
        yield

# Tests --------------------------------------------------------------------------------------------

class BridgeDUT(LiteXModule):
    def __init__(self):
        self.cd_usb = ClockDomain()
        self.bridge = USB3KIDAEP0Bridge()
        self.sram   = wishbone.SRAM(1024, bus=wishbone.Interface(data_width=32, address_width=32, addressing="word"))
        self.comb  += self.bridge.bus.connect(self.sram.bus)

class StreamDUT(LiteXModule):
    def __init__(self):
        self.cd_usb = ClockDomain()
        self.stream = USB3KIDAStream(data_width=64, cdc_depth=16)

class TestUSB3KIDA(unittest.TestCase):
    def test_ep0_bridge(self):
        """Writes (data copied out of xb_ram, posted) then reads of the same words (data into xb_ram,
        xb_done), back to back as the stack requests them: the reads see the writes."""
        prng  = random.Random(2)
        dut   = BridgeDUT()
        b     = dut.bridge
        xbram = [0]*128
        done  = []
        requests = [ # (we, byte address, words)
            (1, 0x100,  4), (1, 0x200, 128), (0, 0x100, 4), (0, 0x200, 128), (1, 0x104, 1), (0, 0x100, 4),
        ]
        expected = {}
        reads    = []

        def stack():
            # Model of Usb3Device's xb_* ports (usb).
            for we, addr, n in requests:
                if we:
                    words = [prng.randrange(2**32) for _ in range(n)]
                    for i, w in enumerate(words):
                        xbram[i] = w
                        expected[addr//4 + i] = w
                yield b.xb_we.eq(we)
                yield b.xb_addr.eq(addr)
                yield b.xb_len.eq(n)
                yield b.xb_req.eq(1)
                yield
                yield b.xb_req.eq(0)
                if we:
                    # Host's status stage + next SETUP: a few us; the copy must be done by then.
                    yield from wait(2*n + 40)
                else:
                    while not done:
                        yield
                    done.pop()
                    reads.append((xbram[:n], [expected[addr//4 + i] for i in range(n)]))
                    yield from wait(20)

        @passive
        def ram():
            # xb_ram: registered read port, write port (usb).
            while True:
                if (yield b.xb_rden):
                    yield b.xb_rdata.eq(xbram[(yield b.xb_raddr)])
                if (yield b.xb_wr):
                    xbram[(yield b.xb_waddr)] = (yield b.xb_wdata)
                if (yield b.xb_done):
                    done.append(1)
                yield

        run_simulation(dut, {"usb": [stack(), ram()]}, clocks=CLOCKS)
        self.assertEqual(len(reads), 3)
        for data, ref in reads: # Each read against the writes before it.
            self.assertEqual(data, ref)

    def test_ep1_stream(self):
        """64-bit captures to 32-bit words (byte 0 first, last on the final word); at a flush the words of
        the earlier capture still in the CDC are dropped and in_flush pulses once."""
        dut  = StreamDUT()
        s    = dut.stream
        out  = []
        nflush = [0]
        ready  = [0]

        def capture(words):
            for i, w in enumerate(words):
                yield s.sink.valid.eq(1)
                yield s.sink.data.eq(w)
                yield s.sink.last.eq(i == len(words) - 1)
                yield
                while not (yield s.sink.ready):
                    yield
            yield s.sink.valid.eq(0)
            yield s.sink.last.eq(0)

        def host():
            # Capture 0 while the stack doesn't take anything (stays in the CDC), then a restart.
            yield from capture([0x1111111100000000 + i for i in range(6)])
            yield from wait(10)
            yield s.flush.eq(1)
            yield
            yield s.flush.eq(0)
            yield from wait(10)
            ready[0] = 1
            yield from wait(20)
            yield from capture([0x0123456789abcdef, 0xfedcba9876543210, 0x5555aaaa3333cccc])
            yield from wait(60)

        @passive
        def stack():
            while True:
                yield s.txw_ready.eq(ready[0])
                if (yield s.in_flush):
                    nflush[0] += 1
                if ready[0] and (yield s.txw_valid) and (yield s.txw_ready):
                    out.append(((yield s.txw_data), (yield s.txw_last)))
                yield

        run_simulation(dut, {"sys": [host()], "usb": [stack()]}, clocks=CLOCKS)
        self.assertEqual(nflush[0], 1)
        self.assertEqual(out, [
            (0x89abcdef, 0), (0x01234567, 0),
            (0x76543210, 0), (0xfedcba98, 0),
            (0x3333cccc, 0), (0x5555aaaa, 1),
        ])

    def test_descriptor_rom(self):
        """Descriptor ROM: lengths/offsets in the package, VID/PID, strings, Bulk IN endpoint companion."""
        sv = usb3_kida_descriptor_rom(0x1d50, 0x605a, "Enjoy-Digital", "SLogic16U3 LiteX", "kida")
        self.assertIn("localparam logic [11-1:0] STR3_LEN  = 11'd10;", sv)   # "kida": 2 + 4*2.
        self.assertIn("localparam logic [11-1:0] CFG_LEN  = 11'd31;", sv)    # 9 + 9 + 7 + 6.
        self.assertIn("8'd2: o_data = 32'h605A1D50;", sv)                    # idVendor, idProduct.
        self.assertIn("MS_VENDOR_CODE = 8'h20;", sv)

if __name__ == "__main__":
    unittest.main()
