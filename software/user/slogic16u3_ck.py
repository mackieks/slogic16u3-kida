#!/usr/bin/env python3
#
# This file is part of SLogic16U3.
#
# Copyright (c) 2026 Mackie Kannard-Smith <mackieks@users.noreply.github.com>
# SPDX-License-Identifier: BSD-2-Clause

"""slogic16u3_ck: CLK0/CLK1 (CK) probe builds of the SLogic16U3 LiteX gateware, from Python (Windows or
Linux, pyusb), for the bench checks of the CK pins.

    python slogic16u3_ck.py list                                   # LiteX gateware units (serial, ident)
    python slogic16u3_ck.py [-s SERIAL] info                       # identity, base rate, CK status
    python slogic16u3_ck.py [-s SERIAL] ck [--watch]               # CLK0/CLK1 levels and rising edges
    python slogic16u3_ck.py [-s SERIAL] ck-set --swap 1            # CLK0/CLK1 in place of CH14/CH15
    python slogic16u3_ck.py [-s SERIAL] ck-set --oe 3 --div 49     # outputs build: 1MHz on CLK0, 500kHz on CLK1
    python slogic16u3_ck.py [-s SERIAL] ck-set --oe 3 --static --level 3   # outputs build: both high
    python slogic16u3_ck.py [-s SERIAL] capture -r 20M -n 1M -o ck.vcd     # 16 channels, summary per channel

Requires pyusb (pip install pyusb; Windows: also libusb-package) and WinUSB on the gateware's 1d50:605a
(Windows: Zadig, once). The register map is software/user/libslogic16u3/slogic_regs.h.
"""

import sys
import time
import struct
import argparse

import usb.core
import usb.util

# Constants ----------------------------------------------------------------------------------------

USB_VID       = 0x1d50
USB_PID       = 0x605a
USB_DATA_EP   = 0x81
USB_WB_READ   = 0xc3
USB_WB_WRITE  = 0x43
USB_TIMEOUT   = 1000

IDENTIFIER_BASE    = 0x2000
ANALYZER_MAGIC     = 0x0800
ANALYZER_VERSION   = 0x0804
ANALYZER_CONFIG    = 0x0808
ANALYZER_BASE_RATE = 0x080c
ANALYZER_CONTROL   = 0x0810
ANALYZER_DIVIDER   = 0x0814
ANALYZER_LIMIT     = 0x0818
ANALYZER_STATUS    = 0x0820
ANALYZER_COUNT     = 0x0824
CK_CONTROL         = 0x2800
CK_STATUS          = 0x2804
CK_EDGES           = 0x2808

MAGIC        = 0x534c4f47
MODES        = {4: 0, 8: 1, 16: 2}
PATTERNS     = {"inputs": 0, "counter": 1, "generator": 2}
STATUS_BITS  = ["running", "done", "overflow", "error"]

# Device -------------------------------------------------------------------------------------------

def backend():
    try:
        import libusb_package
        return libusb_package.get_libusb1_backend()
    except ImportError:
        return None

def find_units():
    return list(usb.core.find(find_all=True, idVendor=USB_VID, idProduct=USB_PID, backend=backend()))

class Unit:
    def __init__(self, serial=None):
        units = find_units()
        if serial is not None:
            units = [u for u in units if usb.util.get_string(u, u.iSerialNumber) == serial]
        if not units:
            sys.exit("No SLogic16U3 LiteX gateware unit found" + (f" with serial {serial}." if serial else ".")
                + " (Windows: WinUSB bound to 1d50:605a with Zadig? USB3 port and cable?)")
        if len(units) > 1:
            sys.exit("Several units: pick one with -s SERIAL (see list).")
        self.dev = units[0]
        try:
            self.dev.set_configuration()
        except usb.core.USBError:
            pass
        usb.util.claim_interface(self.dev, 0)
        self.serial = usb.util.get_string(self.dev, self.dev.iSerialNumber)
        if self.read32(ANALYZER_MAGIC) != MAGIC:
            sys.exit("Not the SLogic16U3 LiteX gateware (analyzer magic).")

    def read(self, addr, n):
        data = self.dev.ctrl_transfer(USB_WB_READ, 0, addr & 0xffff, addr >> 16, 4*n, USB_TIMEOUT)
        return list(struct.unpack(f"<{n}I", bytes(data)))

    def read32(self, addr):
        return self.read(addr, 1)[0]

    def write32(self, addr, value):
        self.dev.ctrl_transfer(USB_WB_WRITE, 0, addr & 0xffff, addr >> 16, struct.pack("<I", value), USB_TIMEOUT)

    def read64(self, addr):
        hi, lo = self.read(addr, 2)
        return (hi << 32) | lo

    def write64(self, addr, value):
        data = struct.pack("<II", value >> 32, value & 0xffffffff)
        self.dev.ctrl_transfer(USB_WB_WRITE, 0, addr & 0xffff, addr >> 16, data, USB_TIMEOUT)

    def ident(self):
        chars = self.read(IDENTIFIER_BASE, 64)
        s = ""
        for c in chars:
            if not c & 0xff:
                break
            s += chr(c & 0xff)
        return s

    def has_ck(self):
        return "(CK " in self.ident()

    def ck(self):
        control = self.read32(CK_CONTROL)
        status  = self.read32(CK_STATUS)
        edges   = self.read32(CK_EDGES)
        return {
            "swap"      : control & 1,
            "oe"        : (control >> 4) & 3,
            "static"    : (control >> 8) & 1,
            "level"     : (control >> 12) & 3,
            "div"       : control >> 16,
            "levels"    : status & 3,
            "direction" : "out" if status & (1 << 4) else "in",
            "edges"     : (edges & 0xffff, edges >> 16),
        }

    def ck_set(self, swap=None, oe=None, static=None, level=None, div=None):
        c = self.read32(CK_CONTROL)
        def field(c, value, offset, size):
            if value is None:
                return c
            mask = (2**size - 1) << offset
            return (c & ~mask) | ((value << offset) & mask)
        c = field(c, swap,   0,  1)
        c = field(c, oe,     4,  2)
        c = field(c, static, 8,  1)
        c = field(c, level,  12, 2)
        c = field(c, div,    16, 16)
        self.write32(CK_CONTROL, c)

    def capture(self, rate, nsamples, channels=16, pattern="inputs", timeout_s=10):
        base_rate = self.read32(ANALYZER_BASE_RATE)
        divider   = base_rate//rate
        if divider < 1 or base_rate % rate:
            sys.exit(f"Samplerate must divide the base rate ({base_rate/1e6:g}MHz).")
        ratio = (self.read32(ANALYZER_CONFIG) >> 8) & 0xff
        if ((ratio + divider - 1)//divider)*channels > 32:
            sys.exit("Samplerate too high for this channel mode.")
        control = (MODES[channels] << 4) | (PATTERNS[pattern] << 8)
        nbytes  = (nsamples*channels + 7)//8
        nread   = 8*((nbytes + 7)//8) # Whole 64-bit words (the stream ends there, short packet or not).
        self.write32(ANALYZER_CONTROL, control)
        self.write32(ANALYZER_DIVIDER, divider)
        self.write64(ANALYZER_LIMIT,   nsamples)
        self.write32(ANALYZER_CONTROL, control | 1)
        try:
            data = bytes(self.dev.read(USB_DATA_EP, nread, int(1000*timeout_s)))
        finally:
            status = self.read32(ANALYZER_STATUS)
            count  = self.read64(ANALYZER_COUNT)
            self.write32(ANALYZER_CONTROL, control)
        st = {name: (status >> i) & 1 for i, name in enumerate(STATUS_BITS)}
        st["count"] = count
        if st["overflow"] or st["error"] or len(data) < nbytes:
            sys.exit(f"Capture failed: {len(data)}/{nbytes} bytes, status {st}.")
        return unpack(data[:nbytes], channels, nsamples), divider*1e9/base_rate, st

# Data ---------------------------------------------------------------------------------------------

def unpack(data, channels, nsamples):
    if channels == 16:
        return list(struct.unpack(f"<{nsamples}H", data[:2*nsamples]))
    if channels == 8:
        return list(data[:nsamples])
    return [(data[i//2] >> (4*(i & 1))) & 0xf for i in range(nsamples)]

def channel_names(channels, swap):
    names = [f"CH{i}" for i in range(channels)]
    if channels == 16 and swap:
        names[14], names[15] = "CLK0", "CLK1"
    return names

def summary(samples, period_ns, names):
    """Per channel: high fraction, rising edges, frequency from the rising edges, first rising edge."""
    n = len(samples)
    lines = []
    for i, name in enumerate(names):
        bits  = [(s >> i) & 1 for s in samples]
        rises = [k for k in range(1, n) if bits[k] and not bits[k - 1]]
        freq  = ""
        if len(rises) >= 2:
            freq = f"{1e3/((rises[-1] - rises[0])/(len(rises) - 1)*period_ns):10.4f} MHz"
        first = f"{rises[0]}" if rises else "-"
        lines.append(f"  {name:5s} high {100*sum(bits)/n:6.2f}%  rising {len(rises):8d}  {freq:>14s}  first {first}")
    return "\n".join(lines)

def compare(samples, a, b, names):
    """Offsets (samples) from each rising edge of channel a to the nearest rising edge of channel b."""
    ra = [k for k in range(1, len(samples)) if (samples[k] >> a) & 1 and not (samples[k - 1] >> a) & 1]
    rb = [k for k in range(1, len(samples)) if (samples[k] >> b) & 1 and not (samples[k - 1] >> b) & 1]
    if not ra or not rb:
        return f"  {names[a]} -> {names[b]}: no edges to compare."
    offsets, j = [], 0
    for k in ra:
        while j + 1 < len(rb) and abs(rb[j + 1] - k) <= abs(rb[j] - k):
            j += 1
        offsets.append(rb[j] - k)
    hist = {}
    for o in offsets:
        hist[o] = hist.get(o, 0) + 1
    top = ", ".join(f"{o:+d}: {c}" for o, c in sorted(hist.items(), key=lambda x: -x[1])[:5])
    return f"  {names[a]} -> {names[b]}: {len(offsets)} edges, offsets (samples: count) {top}"

def write_vcd(path, samples, period_ns, names):
    ids = [chr(33 + i) for i in range(len(names))]
    with open(path, "w") as f:
        f.write("$timescale 1ps $end\n$scope module slogic $end\n")
        for i, name in zip(ids, names):
            f.write(f"$var wire 1 {i} {name} $end\n")
        f.write("$upscope $end\n$enddefinitions $end\n")
        prev = None
        for k, s in enumerate(samples):
            if s != prev:
                f.write(f"#{round(k*period_ns*1000)}\n")
                for i, ident in enumerate(ids):
                    bit = (s >> i) & 1
                    if prev is None or ((prev >> i) & 1) != bit:
                        f.write(f"{bit}{ident}\n")
                prev = s
        f.write(f"#{round(len(samples)*period_ns*1000)}\n")

def parse_rate(s):
    s = s.strip().upper()
    mult = {"K": 1e3, "M": 1e6, "G": 1e9}
    return int(float(s[:-1])*mult[s[-1]]) if s[-1] in mult else int(float(s))

# Main ---------------------------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-s", "--serial", default=None, help="Unit USB serial (list).")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="LiteX gateware units")
    sub.add_parser("info", help="identity, base rate, CK status")
    p = sub.add_parser("ck", help="CLK0/CLK1 levels and rising edges")
    p.add_argument("--watch", action="store_true", help="Print every 0.5s (Ctrl-C to stop).")
    p = sub.add_parser("ck-set", help="CK control fields")
    p.add_argument("--swap",   type=int, choices=[0, 1])
    p.add_argument("--oe",     type=int, choices=[0, 1, 2, 3], help="Output enables: bit 0 CLK0, bit 1 CLK1.")
    p.add_argument("--static", action="store_true", help="Static levels (--level) instead of square waves.")
    p.add_argument("--wave",   action="store_true", help="Square waves (clears --static).")
    p.add_argument("--level",  type=int, choices=[0, 1, 2, 3], help="Static levels: bit 0 CLK0, bit 1 CLK1.")
    p.add_argument("--div",    type=int, help="CLK0 = sample_clk/(2*(div+1)), CLK1 = CLK0/2.")
    p = sub.add_parser("capture", help="capture, summary per channel, optional VCD")
    p.add_argument("-r", "--rate",     default="20M", help="Samplerate (ex: 20M).")
    p.add_argument("-n", "--samples",  default="1M",  help="Samples (ex: 1M).")
    p.add_argument("-c", "--channels", default=16, type=int, choices=[4, 8, 16])
    p.add_argument("-p", "--pattern",  default="inputs", choices=list(PATTERNS))
    p.add_argument("-o", "--output",   default=None, help="VCD file.")
    p.add_argument("--compare", default=None, help="Edge offsets between two channels, ex: 0,14.")
    args = ap.parse_args()

    if args.cmd == "list":
        for d in find_units():
            try:
                print(f"{usb.util.get_string(d, d.iSerialNumber):10s} bus {d.bus} address {d.address} speed {d.speed}")
            except usb.core.USBError as e:
                print(f"bus {d.bus} address {d.address}: no access ({e}): WinUSB bound (Zadig)?")
        return

    u = Unit(args.serial)

    if args.cmd == "info":
        base = u.read32(ANALYZER_BASE_RATE)
        cfg  = u.read32(ANALYZER_CONFIG)
        print(f"Ident     : {u.ident()}")
        print(f"Serial    : {u.serial} (USB speed {u.dev.speed}: 4 = SuperSpeed)")
        print(f"Analyzer  : version 0x{u.read32(ANALYZER_VERSION):08x}, {cfg & 0xff} channels, "
              f"base rate {base/1e6:g}MHz")
        if u.has_ck():
            print(f"CK        : {u.ck()}")
        else:
            print("CK        : not in this build (--ck in/out).")
        return

    if not u.has_ck() and args.cmd in ["ck", "ck-set"]:
        sys.exit("This build has no CK core (build with --ck in or --ck out).")

    if args.cmd == "ck":
        while True:
            ck = u.ck()
            print(f"{ck['direction']:3s}  CLK0 {ck['levels'] & 1}  CLK1 {ck['levels'] >> 1}  "
                  f"rising edges CLK0 {ck['edges'][0]:5d}  CLK1 {ck['edges'][1]:5d}  "
                  f"(oe {ck['oe']}, static {ck['static']}, level {ck['level']}, div {ck['div']}, swap {ck['swap']})")
            if not args.watch:
                break
            time.sleep(0.5)
        return

    if args.cmd == "ck-set":
        static = 1 if args.static else (0 if args.wave else None)
        u.ck_set(swap=args.swap, oe=args.oe, static=static, level=args.level, div=args.div)
        print(u.ck())
        return

    if args.cmd == "capture":
        rate     = parse_rate(args.rate)
        nsamples = parse_rate(args.samples)
        swap     = u.ck()["swap"] if u.has_ck() else 0
        names    = channel_names(args.channels, swap)
        samples, period_ns, st = u.capture(rate, nsamples, args.channels, args.pattern)
        print(f"{len(samples)} samples at {rate/1e6:g}MS/s ({period_ns:g}ns), status {st}")
        if args.pattern == "counter":
            # Test pattern: sample i = i*divider (16-bit counter at the base rate), masked to the channels.
            divider = round(period_ns*u.read32(ANALYZER_BASE_RATE)/1e9)
            mask    = 2**args.channels - 1
            bad     = sum(1 for k, v in enumerate(samples) if v != (k*divider) & mask)
            print(f"Counter check: {'OK' if not bad else f'{bad} wrong samples'} ({len(samples)} checked)")
            if bad:
                sys.exit(1)
        print(summary(samples, period_ns, names))
        if args.compare:
            a, b = (int(x) for x in args.compare.split(","))
            print(compare(samples, a, b, names))
        if args.output:
            write_vcd(args.output, samples, period_ns, names)
            print(f"VCD: {args.output}")

if __name__ == "__main__":
    main()
