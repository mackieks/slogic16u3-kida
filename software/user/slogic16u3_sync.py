#!/usr/bin/env python3
#
# This file is part of SLogic16U3.
#
# Copyright (c) 2026 Mackie Kannard-Smith <mackieks@users.noreply.github.com>
# SPDX-License-Identifier: BSD-2-Clause

"""
slogic16u3_sync: synchronized captures of a leader and a follower SLogic16U3 (--sync leader/follower builds).

Wiring: leader CLK0 -> follower CLK0 (reference), leader CLK1 -> follower CLK1 (strobe), GND to GND. The
follower samples on the leader's reference (no drift); both timestamp their capture start and the strobe
edge, so the captures are aligned to the base sample (1.25ns at 800MHz):

    P = (strobe_cycle - start_cycle)*8 + strobe_bit   (strobe position in the capture, base samples)
    follower base sample b  <->  leader base sample b - (P_follower - P_leader) + latency

latency: the leader's strobe output to its own inputs, in base samples (a constant of the gateware: measure
it once with --compare on a channel wired to the leader's CLK1 on both units, then pass --latency).

    python slogic16u3_sync.py status
    python slogic16u3_sync.py capture -r 20M -n 1M --wave 49 --compare 9
    python slogic16u3_sync.py ref --off

libusb asynchronous transfers through ctypes (slogic16u3_usbbench.py): no pyusb; Linux, or Windows (WinUSB).
"""

import sys
import time
import array
import ctypes
import argparse

from ctypes import c_ubyte, c_void_p, byref, cast

from slogic16u3_usbbench import (load_libusb, libusb_version, check, Unit, open_units, Timeval, TRANSFER_CB,
    TRANSFER_TYPE_BULK, TRANSFER_COMPLETED, TRANSFER_CANCELLED, TRANSFER_STATUS, parse_size, USB_DATA_EP,
    ANALYZER_CONTROL, ANALYZER_DIVIDER, ANALYZER_LIMIT, ANALYZER_STATUS, ANALYZER_COUNT, MODES, PATTERNS,
    STATUS_BITS)

# Constants ----------------------------------------------------------------------------------------

IDENTIFIER_BASE    = 0x2000
SYNC_CONTROL       = 0x3000
SYNC_STATUS        = 0x3004
SYNC_START_CYCLE   = 0x3008
SYNC_STROBE_CYCLE  = 0x3010
RATIO              = 8

# Units --------------------------------------------------------------------------------------------

class SyncUnit(Unit):
    """A unit with the ck_sync registers and a finite capture keeping its data."""
    def ident(self):
        s = ""
        for i in range(64):
            c = self.read32(IDENTIFIER_BASE + 4*i) & 0xff
            if c == 0:
                break
            s += chr(c)
        return s

    def role(self):
        ident = self.ident()
        return "leader" if "(SYNC leader)" in ident else ("follower" if "(SYNC follower)" in ident else None)

    def read64(self, addr):
        return (self.read32(addr) << 32) | self.read32(addr + 4)

    def sync_status(self):
        s = self.read32(SYNC_STATUS)
        return {"leader": s & 1, "strobe_seen": (s >> 1) & 1, "strobe_bit": (s >> 4) & 7, "locked": (s >> 8) & 1,
                "start_cycle": self.read64(SYNC_START_CYCLE), "strobe_cycle": self.read64(SYNC_STROBE_CYCLE)}

    def sync_set(self, enable=None, wave=None, div=None):
        c = self.read32(SYNC_CONTROL)
        if enable is not None: c = (c & ~1) | int(enable)
        if wave   is not None: c = (c & ~2) | (int(wave) << 1)
        if div    is not None: c = (c & 0xffff) | (div << 16)
        self.write32(SYNC_CONTROL, c)

    # Finite capture, data kept (asynchronous: several units at once in the same event loop).
    def capture_setup(self, rate, nsamples, channels=16, pattern="inputs", nxfers=8, size=1 << 20):
        divider = self.base_rate//rate
        if divider < 1 or self.base_rate % rate:
            raise ValueError(f"samplerate must divide the base rate ({self.base_rate/1e6:g}MHz)")
        self.rate, self.divider, self.channels, self.nsamples = rate, divider, channels, nsamples
        self.nbytes   = (nsamples*channels + 7)//8
        self.data     = bytearray()
        self.ended    = False
        self.errors   = {}
        self.inflight = 0
        self.control  = (MODES[channels] << 4) | (PATTERNS[pattern] << 8)
        self.write32(ANALYZER_CONTROL, self.control)
        self.write32(ANALYZER_DIVIDER, divider)
        self.write64(ANALYZER_LIMIT, nsamples)
        self.lib.libusb_clear_halt(self.handle, USB_DATA_EP)
        self.callback = TRANSFER_CB(self._capture_callback)
        self.xfers = []
        for i in range(nxfers):
            t   = self.lib.libusb_alloc_transfer(0)
            buf = (c_ubyte*size)()
            tc  = t.contents
            tc.dev_handle, tc.endpoint, tc.type, tc.timeout = self.handle, USB_DATA_EP, TRANSFER_TYPE_BULK, 0
            tc.length, tc.callback, tc.user_data = size, cast(self.callback, c_void_p), i
            tc.buffer = cast(buf, c_void_p)
            self.xfers.append((t, buf))
        for t, _ in self.xfers:
            check(self.lib, self.lib.libusb_submit_transfer(t), "submit")
            self.inflight += 1

    def capture_start(self):
        self.write32(ANALYZER_CONTROL, self.control | 1)

    def _capture_callback(self, tp):
        t = tp.contents
        self.inflight -= 1
        if t.status != TRANSFER_COMPLETED:
            if t.status != TRANSFER_CANCELLED:
                self.errors[TRANSFER_STATUS[t.status]] = self.errors.get(TRANSFER_STATUS[t.status], 0) + 1
            return
        n = t.actual_length
        self.data += ctypes.string_at(t.buffer, n)
        if n < t.length or len(self.data) >= self.nbytes:
            self.ended = True
        elif self.lib.libusb_submit_transfer(tp) == 0:
            self.inflight += 1

    def capture_stop(self, drain):
        st = self.read32(ANALYZER_STATUS)
        self.status = {name: (st >> i) & 1 for i, name in enumerate(STATUS_BITS)}
        self.count  = (self.read32(ANALYZER_COUNT) << 32) | self.read32(ANALYZER_COUNT + 4)
        self.write32(ANALYZER_CONTROL, self.control)
        for t, _ in self.xfers:
            self.lib.libusb_cancel_transfer(t)
        drain(lambda: self.inflight == 0)
        for t, _ in self.xfers:
            self.lib.libusb_free_transfer(t)
        self.xfers = []

    def samples(self):
        assert self.channels == 16
        a = array.array("H")
        a.frombytes(bytes(self.data[:2*self.nsamples]))
        return a

# Analysis -----------------------------------------------------------------------------------------

def strobe_position(s):
    """Strobe position in the capture, base samples."""
    return (s["strobe_cycle"] - s["start_cycle"])*RATIO + s["strobe_bit"]

def rising_edges(samples, ch):
    m, prev, out = 1 << ch, samples[0] & (1 << ch), []
    for i in range(1, len(samples)):
        v = samples[i] & m
        if v and not prev:
            out.append(i)
        prev = v
    return out

# Main ---------------------------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description="SLogic16U3 synchronized captures (--sync leader/follower builds).")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status", help="Units, sync roles, follower lock, last timestamps.")
    p = sub.add_parser("ref", help="Leader outputs (reference, strobe) on/off.")
    p.add_argument("--leader", default=None)
    p.add_argument("--off", action="store_true")
    p = sub.add_parser("capture", help="Synchronized capture (follower started first, then the leader).")
    p.add_argument("--leader",   default=None, help="Leader serial (default: the leader found).")
    p.add_argument("--follower", default=None, help="Follower serial (default: the follower found).")
    p.add_argument("-r", "--rate",   default="20M")
    p.add_argument("-n", "--samples", default="1M")
    p.add_argument("-p", "--pattern", default="inputs", choices=list(PATTERNS))
    p.add_argument("--wave",    type=int, default=None, help="Leader CLK1 toggles every WAVE+1 sample cycles after the strobe (alignment check).")
    p.add_argument("--compare", type=int, default=None, help="Channel wired to the leader's CLK1 on both units: edge offsets after alignment.")
    p.add_argument("--latency", type=int, default=0, help="Leader strobe output to inputs latency (base samples).")
    p.add_argument("-t", "--timeout", type=float, default=10.0)
    args = ap.parse_args()

    lib = load_libusb()
    ctx = c_void_p()
    check(lib, lib.libusb_init(byref(ctx)), "init")
    def drain(done, timeout_s=2.0):
        tv, t0 = Timeval(0, 10000), time.perf_counter()
        while not done() and time.perf_counter() - t0 < timeout_s:
            lib.libusb_handle_events_timeout_completed(ctx, byref(tv), None)

    units = open_units(lib, ctx, [])
    for u in units:
        u.__class__ = SyncUnit
    try:
        roles = {u.serial: u.role() for u in units}
        if args.cmd == "status":
            for u in units:
                r = roles[u.serial]
                print(f"{u.serial:8s} {u.ident()}")
                if r:
                    st = u.sync_status()
                    print(f"         role {r}, locked {st['locked']}, strobe seen {st['strobe_seen']}, "
                          f"start {st['start_cycle']}, strobe {st['strobe_cycle']}+{st['strobe_bit']}/8 "
                          f"-> P = {strobe_position(st)}")
            return 0

        def pick(role, serial):
            c = [u for u in units if roles[u.serial] == role and (serial is None or u.serial == serial)]
            if len(c) != 1:
                sys.exit(f"{role}: {len(c)} unit(s) found ({', '.join(f'{s}:{r}' for s, r in roles.items())}).")
            return c[0]

        leader = pick("leader", args.leader)
        if args.cmd == "ref":
            leader.sync_set(enable=not args.off)
            print(f"{leader.serial}: outputs {'off' if args.off else 'on'}")
            return 0

        follower = pick("follower", args.follower)
        leader.sync_set(enable=1, wave=args.wave is not None, div=args.wave if args.wave is not None else 49)
        t0 = time.perf_counter()
        while not follower.sync_status()["locked"]:
            if time.perf_counter() - t0 > 2:
                sys.exit(f"{follower.serial}: sample PLL not locked on the leader's reference (CLK0 wired? GND?).")
            time.sleep(0.05)
        rate, n = parse_size(args.rate), parse_size(args.samples)
        for u in [follower, leader]:
            u.capture_setup(rate, n, pattern=args.pattern)
        follower.capture_start()
        leader.capture_start()
        tv, t0 = Timeval(0, 20000), time.perf_counter()
        while not (follower.ended and leader.ended) and time.perf_counter() - t0 < args.timeout:
            lib.libusb_handle_events_timeout_completed(ctx, byref(tv), None)
        for u in [follower, leader]:
            u.capture_stop(drain)
        ok = True
        for u in [leader, follower]:
            print(f"{u.serial:8s} {len(u.data)}/{u.nbytes} bytes, {u.count} samples, status {u.status}"
                  + (f", transfer errors {u.errors}" if u.errors else ""))
            ok &= len(u.data) >= u.nbytes and not u.status["overflow"] and not u.errors
        sl, sf = leader.sync_status(), follower.sync_status()
        if not (sl["strobe_seen"] and sf["strobe_seen"]):
            sys.exit(f"Strobe not seen (leader {sl['strobe_seen']}, follower {sf['strobe_seen']}): CLK1 wired?")
        pl, pf = strobe_position(sl), strobe_position(sf)
        d = leader.divider
        # Follower base sample b <-> leader base sample b - shift. With a calibrated latency, the strobe only
        # fixes the whole cycles between the units (the follower's strobe bit dithers by one when the edge
        # sits on a base sample boundary; the channels don't): the shift is rounded to the cycle.
        raw   = pf - pl - args.latency
        shift = RATIO*((raw + RATIO//2)//RATIO) if args.latency else raw
        print(f"strobe: leader P = {pl} (cycle {sl['strobe_cycle'] - sl['start_cycle']}), follower P = {pf} "
              f"(cycle {sf['strobe_cycle'] - sf['start_cycle']} + {sf['strobe_bit']}/8)")
        print(f"alignment: follower sample j <-> leader sample j - {shift/d:g} ({shift} base samples, "
              f"{shift*1e9/(d*rate):.2f}ns at {rate*d/1e6:g}MHz base"
              + (f", strobe residual {raw - shift:+d})" if args.latency else ")"))
        if args.compare is not None and ok:
            el = rising_edges(leader.samples(), args.compare)
            ef = rising_edges(follower.samples(), args.compare)
            print(f"CH{args.compare}: {len(el)} rising edges on the leader, {len(ef)} on the follower")
            if el and ef:
                hist, j = {}, 0
                for e in ef:
                    b = e*d - shift # In the leader's base samples.
                    while j + 1 < len(el) and abs(el[j + 1]*d - b) <= abs(el[j]*d - b):
                        j += 1
                    off = el[j]*d - b
                    hist[off] = hist.get(off, 0) + 1
                top = ", ".join(f"{o:+d}: {c}" for o, c in sorted(hist.items(), key=lambda x: -x[1])[:6])
                print(f"CH{args.compare} edge offsets after alignment (leader - follower, base samples: count): {top}")
        return 0 if ok else 1
    finally:
        for u in units:
            u.close()
        lib.libusb_exit(ctx)

if __name__ == "__main__":
    sys.exit(main())
