#!/usr/bin/env python3
#
# This file is part of SLogic16U3.
#
# Copyright (c) 2026 Mackie Kannard-Smith <mackieks@users.noreply.github.com>
# SPDX-License-Identifier: BSD-2-Clause

"""
slogic16u3_usbbench: sustained Bulk IN throughput of one or more SLogic16U3 units (LiteX gateware).

libusb-1.0 asynchronous transfers through ctypes (no compiler, no libusb headers), so the same path as
libslogic16u3, with WinUSB's RAW_IO policy switchable (libusb >= 1.0.30). Each unit runs a continuous
capture of the counter pattern; every transfer's first sample is checked against the pattern (a lost
or reordered transfer shows), and the gateware's overflow flag is the authority on lost samples.

    python slogic16u3_usbbench.py list
    python slogic16u3_usbbench.py run -r 200M -t 10                     # All units at once.
    python slogic16u3_usbbench.py run -s ckout -r 100M,160M,200M -t 5   # One unit, three rates.
    python slogic16u3_usbbench.py run -r 200M --raw-io 0                # Without RAW_IO.

Windows: WinUSB bound to 1d50:605a (Zadig); libusb from `pip install libusb-package`.
"""

import os
import sys
import time
import struct
import ctypes
import argparse
import ctypes.util

from ctypes import (c_int, c_uint, c_uint8, c_uint16, c_long, c_ssize_t, c_void_p, c_char_p, c_ubyte,
    POINTER, Structure, byref, cast)

# Constants ----------------------------------------------------------------------------------------

USB_VID     = 0x1d50
USB_PID     = 0x605a
USB_DATA_EP = 0x81
USB_WB_READ  = 0xc3
USB_WB_WRITE = 0x43
USB_TIMEOUT  = 1000

ANALYZER_MAGIC     = 0x0800
ANALYZER_CONFIG    = 0x0808
ANALYZER_BASE_RATE = 0x080c
ANALYZER_CONTROL   = 0x0810
ANALYZER_DIVIDER   = 0x0814
ANALYZER_LIMIT     = 0x0818
ANALYZER_STATUS    = 0x0820
ANALYZER_COUNT     = 0x0824
MAGIC              = 0x534c4f47

MODES       = {4: 0, 8: 1, 16: 2}
PATTERNS    = {"inputs": 0, "counter": 1, "generator": 2}
STATUS_BITS = ["running", "done", "overflow", "error"]

TRANSFER_COMPLETED = 0
TRANSFER_CANCELLED = 3
TRANSFER_STATUS    = ["completed", "error", "timed out", "cancelled", "stall", "no device", "overflow"]
TRANSFER_TYPE_BULK = 2
SPEEDS             = {0: "unknown", 1: "low", 2: "full", 3: "high", 4: "super", 5: "super+"}

# libusb -------------------------------------------------------------------------------------------

class Transfer(Structure):
    _fields_ = [
        ("dev_handle",      c_void_p),
        ("flags",           c_uint8),
        ("endpoint",        c_ubyte),
        ("type",            c_ubyte),
        ("timeout",         c_uint),
        ("status",          c_int),
        ("length",          c_int),
        ("actual_length",   c_int),
        ("callback",        c_void_p),
        ("user_data",       c_void_p),
        ("buffer",          c_void_p),
        ("num_iso_packets", c_int),
    ]

class DeviceDescriptor(Structure):
    _fields_ = [
        ("bLength",            c_uint8),
        ("bDescriptorType",    c_uint8),
        ("bcdUSB",             c_uint16),
        ("bDeviceClass",       c_uint8),
        ("bDeviceSubClass",    c_uint8),
        ("bDeviceProtocol",    c_uint8),
        ("bMaxPacketSize0",    c_uint8),
        ("idVendor",           c_uint16),
        ("idProduct",          c_uint16),
        ("bcdDevice",          c_uint16),
        ("iManufacturer",      c_uint8),
        ("iProduct",           c_uint8),
        ("iSerialNumber",      c_uint8),
        ("bNumConfigurations", c_uint8),
    ]

class Timeval(Structure):
    _fields_ = [("tv_sec", c_long), ("tv_usec", c_long)]

class Version(Structure):
    _fields_ = [("major", c_uint16), ("minor", c_uint16), ("micro", c_uint16), ("nano", c_uint16),
                ("rc", c_char_p), ("describe", c_char_p)]

if os.name == "nt":
    DLL, FUNCTYPE = ctypes.WinDLL, ctypes.WINFUNCTYPE # LIBUSB_CALL: WINAPI.
else:
    DLL, FUNCTYPE = ctypes.CDLL, ctypes.CFUNCTYPE

TRANSFER_CB = FUNCTYPE(None, POINTER(Transfer))

def load_libusb():
    # A libusb-1.0.dll next to this script first (portable kit), then libusb-package, then the system.
    path  = None
    local = os.path.join(os.path.dirname(os.path.abspath(__file__)), "libusb-1.0.dll")
    if os.name == "nt" and os.path.exists(local):
        path = local
    try:
        import libusb_package
        path = path or libusb_package.find_library("libusb-1.0")
    except ImportError:
        pass
    path = path or ctypes.util.find_library("usb-1.0") or ctypes.util.find_library("libusb-1.0")
    if not path:
        sys.exit("libusb-1.0 not found (pip install libusb-package).")
    lib = DLL(path)
    protos = {
        "libusb_init"                            : (c_int,     [POINTER(c_void_p)]),
        "libusb_exit"                            : (None,      [c_void_p]),
        "libusb_get_version"                     : (POINTER(Version), []),
        "libusb_error_name"                      : (c_char_p,  [c_int]),
        "libusb_get_device_list"                 : (c_ssize_t, [c_void_p, POINTER(POINTER(c_void_p))]),
        "libusb_free_device_list"                : (None,      [POINTER(c_void_p), c_int]),
        "libusb_get_device_descriptor"           : (c_int,     [c_void_p, POINTER(DeviceDescriptor)]),
        "libusb_get_bus_number"                  : (c_uint8,   [c_void_p]),
        "libusb_get_port_number"                 : (c_uint8,   [c_void_p]),
        "libusb_get_device_speed"                : (c_int,     [c_void_p]),
        "libusb_open"                            : (c_int,     [c_void_p, POINTER(c_void_p)]),
        "libusb_close"                           : (None,      [c_void_p]),
        "libusb_get_string_descriptor_ascii"     : (c_int,     [c_void_p, c_uint8, c_char_p, c_int]),
        "libusb_claim_interface"                 : (c_int,     [c_void_p, c_int]),
        "libusb_release_interface"               : (c_int,     [c_void_p, c_int]),
        "libusb_clear_halt"                      : (c_int,     [c_void_p, c_ubyte]),
        "libusb_control_transfer"                : (c_int,     [c_void_p, c_uint8, c_uint8, c_uint16, c_uint16,
                                                                c_void_p, c_uint16, c_uint]),
        "libusb_alloc_transfer"                  : (POINTER(Transfer), [c_int]),
        "libusb_free_transfer"                   : (None,      [POINTER(Transfer)]),
        "libusb_submit_transfer"                 : (c_int,     [POINTER(Transfer)]),
        "libusb_cancel_transfer"                 : (c_int,     [POINTER(Transfer)]),
        "libusb_handle_events_timeout_completed" : (c_int,     [c_void_p, POINTER(Timeval), POINTER(c_int)]),
        # libusb >= 1.0.30, WinUSB only.
        "libusb_endpoint_supports_raw_io"        : (c_int,     [c_void_p, c_uint8]),
        "libusb_endpoint_set_raw_io"             : (c_int,     [c_void_p, c_uint8, c_int]),
        "libusb_get_max_raw_io_transfer_size"    : (c_int,     [c_void_p, c_uint8]),
    }
    for name, (restype, argtypes) in protos.items():
        if hasattr(lib, name):
            f = getattr(lib, name)
            f.restype, f.argtypes = restype, argtypes
    return lib

def libusb_version(lib):
    v = lib.libusb_get_version().contents
    return f"{v.major}.{v.minor}.{v.micro}.{v.nano}"

def check(lib, rc, what):
    if rc < 0:
        raise IOError(f"{what}: {lib.libusb_error_name(rc).decode()}")
    return rc

# Unit ---------------------------------------------------------------------------------------------

class Unit:
    def __init__(self, lib, ctx, dev):
        self.lib, self.ctx, self.dev = lib, ctx, dev
        self.bus   = lib.libusb_get_bus_number(dev)
        self.port  = lib.libusb_get_port_number(dev)
        self.speed = lib.libusb_get_device_speed(dev)
        self.handle = c_void_p()
        check(lib, lib.libusb_open(dev, byref(self.handle)), "open (WinUSB bound with Zadig?)")
        desc = DeviceDescriptor()
        lib.libusb_get_device_descriptor(dev, byref(desc))
        buf = ctypes.create_string_buffer(64)
        n = lib.libusb_get_string_descriptor_ascii(self.handle, desc.iSerialNumber, buf, 64)
        self.serial = buf.raw[:n].decode() if n > 0 else "?"
        check(lib, lib.libusb_claim_interface(self.handle, 0), "claim interface")
        self.claimed = True
        if self.read32(ANALYZER_MAGIC) != MAGIC:
            raise IOError("not the SLogic16U3 LiteX gateware (analyzer magic)")
        self.base_rate = self.read32(ANALYZER_BASE_RATE)
        self.ratio     = (self.read32(ANALYZER_CONFIG) >> 8) & 0xff
        self.xfers     = []

    # Registers.
    def read32(self, addr):
        buf = (c_ubyte*4)()
        rc  = self.lib.libusb_control_transfer(self.handle, USB_WB_READ, 0, addr & 0xffff, addr >> 16,
            buf, 4, USB_TIMEOUT)
        if rc != 4:
            raise IOError(f"register read 0x{addr:04x}: {rc}")
        return struct.unpack("<I", bytes(buf))[0]

    def write(self, addr, data):
        buf = (c_ubyte*len(data)).from_buffer_copy(data)
        rc  = self.lib.libusb_control_transfer(self.handle, USB_WB_WRITE, 0, addr & 0xffff, addr >> 16,
            buf, len(data), USB_TIMEOUT)
        if rc != len(data):
            raise IOError(f"register write 0x{addr:04x}: {rc}")

    def write32(self, addr, value):
        self.write(addr, struct.pack("<I", value))

    def write64(self, addr, value):
        self.write(addr, struct.pack("<II", value >> 32, value & 0xffffffff)) # MSB word first.

    def status(self):
        s = self.read32(ANALYZER_STATUS)
        return {name: (s >> i) & 1 for i, name in enumerate(STATUS_BITS)}

    # RAW_IO.
    def raw_io_info(self):
        if not hasattr(self.lib, "libusb_endpoint_supports_raw_io"):
            return None, None
        supported = self.lib.libusb_endpoint_supports_raw_io(self.handle, USB_DATA_EP)
        max_size  = self.lib.libusb_get_max_raw_io_transfer_size(self.handle, USB_DATA_EP) if supported == 1 else None
        return supported, max_size

    def set_raw_io(self, enable):
        if not hasattr(self.lib, "libusb_endpoint_set_raw_io"):
            return "not in this libusb (< 1.0.30)"
        rc = self.lib.libusb_endpoint_set_raw_io(self.handle, USB_DATA_EP, int(enable))
        return "on" if (rc == 0 and enable) else ("off" if rc == 0 else self.lib.libusb_error_name(rc).decode())

    # Stream.
    def start(self, rate, channels, pattern, nxfers, size):
        divider = self.base_rate//rate
        if divider < 1 or self.base_rate % rate:
            raise ValueError(f"samplerate must divide the base rate ({self.base_rate/1e6:g}MHz)")
        if ((self.ratio + divider - 1)//divider)*channels > 32:
            raise ValueError("samplerate too high for this channel mode")
        self.rate, self.channels, self.divider, self.pattern = rate, channels, divider, pattern
        self.mask       = (1 << channels) - 1
        self.bytes      = 0
        self.completed  = 0
        self.bad        = 0
        self.first_bad  = None
        self.errors     = {}
        self.ended      = False
        self.running    = True
        self.inflight   = 0
        self.control    = (MODES[channels] << 4) | (PATTERNS[pattern] << 8)
        self.write32(ANALYZER_CONTROL, self.control)
        self.write32(ANALYZER_DIVIDER, divider)
        self.write64(ANALYZER_LIMIT,   0) # Continuous.
        self.lib.libusb_clear_halt(self.handle, USB_DATA_EP)
        self.callback = TRANSFER_CB(self._callback)
        self.xfers    = []
        for i in range(nxfers):
            t   = self.lib.libusb_alloc_transfer(0)
            buf = (c_ubyte*size)()
            tc  = t.contents
            tc.dev_handle = self.handle
            tc.endpoint   = USB_DATA_EP
            tc.type       = TRANSFER_TYPE_BULK
            tc.timeout    = 0
            tc.length     = size
            tc.callback   = cast(self.callback, c_void_p)
            tc.user_data  = i
            tc.buffer     = cast(buf, c_void_p)
            self.xfers.append((t, buf))
        self.order = []
        for t, _ in self.xfers:
            check(self.lib, self.lib.libusb_submit_transfer(t), "submit")
            self.inflight += 1
        self.t0 = time.perf_counter()
        self.write32(ANALYZER_CONTROL, self.control | 1)

    def _expected(self, k):
        return ((k*self.divider) & 0xffff) & self.mask

    def _first_sample(self, buf):
        if self.channels == 16:
            return buf[0] | (buf[1] << 8)
        if self.channels == 8:
            return buf[0]
        return buf[0] & 0xf

    def _callback(self, tp):
        t = tp.contents
        self.inflight -= 1
        if t.status != TRANSFER_COMPLETED:
            if t.status != TRANSFER_CANCELLED:
                name = TRANSFER_STATUS[t.status] if t.status < len(TRANSFER_STATUS) else str(t.status)
                self.errors[name] = self.errors.get(name, 0) + 1
            return
        n = t.actual_length
        if n and self.pattern == "counter":
            buf = self.xfers[t.user_data or 0][1]
            k   = self.bytes*8//self.channels # Samples before this transfer.
            if self._first_sample(buf) != self._expected(k):
                self.bad += 1
                if self.first_bad is None:
                    self.first_bad = self.bytes
        self.bytes     += n
        self.completed += 1
        if n < t.length:
            self.ended = True # Short transfer: the gateware ended the stream.
            return
        if self.running:
            if self.lib.libusb_submit_transfer(tp) == 0:
                self.inflight += 1
            else:
                self.errors["resubmit"] = self.errors.get("resubmit", 0) + 1

    def stop(self, drain):
        # Measurement first: stopping ends the stream with a short transfer, which isn't a loss.
        self.elapsed     = time.perf_counter() - self.t0
        self.ended_early = self.ended
        self.measured    = self.bytes
        self.final       = self.status()
        count_hi, count_lo = self.read32(ANALYZER_COUNT), self.read32(ANALYZER_COUNT + 4)
        self.count   = (count_hi << 32) | count_lo
        self.running = False
        self.write32(ANALYZER_CONTROL, self.control)
        for t, _ in self.xfers:
            self.lib.libusb_cancel_transfer(t)
        drain(lambda: self.inflight == 0)
        for t, _ in self.xfers:
            self.lib.libusb_free_transfer(t)
        self.xfers = []

    def close(self):
        if self.claimed:
            self.lib.libusb_release_interface(self.handle, 0)
        self.lib.libusb_close(self.handle)

# Helpers ------------------------------------------------------------------------------------------

def parse_size(s):
    s = s.strip().upper()
    for suffix, mult in [("G", 10**9), ("M", 10**6), ("K", 10**3)]:
        if s.endswith(suffix):
            return int(float(s[:-1])*mult)
    return int(s)

def parse_bytes(s):
    s = s.strip().upper()
    for suffix, mult in [("M", 1 << 20), ("K", 1 << 10)]:
        if s.endswith(suffix):
            return int(float(s[:-1])*mult)
    return int(s)

def open_units(lib, ctx, serials):
    devs = POINTER(c_void_p)()
    n    = check(lib, lib.libusb_get_device_list(ctx, byref(devs)), "device list")
    units, seen = [], []
    try:
        for i in range(n):
            desc = DeviceDescriptor()
            lib.libusb_get_device_descriptor(devs[i], byref(desc))
            if (desc.idVendor, desc.idProduct) != (USB_VID, USB_PID):
                continue
            try:
                u = Unit(lib, ctx, devs[i])
            except IOError as e:
                print(f"bus {lib.libusb_get_bus_number(devs[i])}: {e}")
                continue
            seen.append(u.serial)
            if serials and u.serial not in serials:
                u.close()
                continue
            units.append(u)
    finally:
        lib.libusb_free_device_list(devs, 0) # Units keep their handles (devices referenced by them).
    if serials:
        missing = [s for s in serials if s not in [u.serial for u in units]]
        if missing:
            sys.exit(f"Not found: {', '.join(missing)} (found: {', '.join(seen) or 'none'}).")
    if not units:
        sys.exit("No SLogic16U3 LiteX gateware unit found (WinUSB bound with Zadig? USB3 port?).")
    units.sort(key=lambda u: serials.index(u.serial) if serials else 0)
    return units

# Main ---------------------------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description="SLogic16U3 Bulk IN throughput (libusb async, RAW_IO switchable).")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="Units, their bus/port/speed and RAW_IO support.")
    p = sub.add_parser("run", help="Continuous captures, all units at once.")
    p.add_argument("-s", "--serial",   default=None,    help="Units (comma-separated serials, default: all).")
    p.add_argument("-r", "--rate",     default="200M",  help="Samplerates, comma-separated (ex: 100M,160M,200M).")
    p.add_argument("-c", "--channels", default=16, type=int, choices=[4, 8, 16])
    p.add_argument("-t", "--time",     default=10.0, type=float, help="Seconds per rate.")
    p.add_argument("--raw-io",         default=1, type=int, choices=[0, 1], help="WinUSB RAW_IO (default on).")
    p.add_argument("--xfers",          default=16, type=int, help="Transfers in flight per unit.")
    p.add_argument("--size",           default="256K",  help="Bytes per transfer (multiple of 1024).")
    p.add_argument("--pattern",        default="counter", choices=list(PATTERNS))
    args = ap.parse_args()

    lib = load_libusb()
    ctx = c_void_p()
    check(lib, lib.libusb_init(byref(ctx)), "init")
    print(f"libusb {libusb_version(lib)}, Python {sys.version.split()[0]}, {sys.platform}")

    def drain(done, timeout_s=2.0):
        tv, t0 = Timeval(0, 10000), time.perf_counter()
        while not done() and time.perf_counter() - t0 < timeout_s:
            lib.libusb_handle_events_timeout_completed(ctx, byref(tv), None)

    units = open_units(lib, ctx, args.serial.split(",") if args.cmd == "run" and args.serial else [])
    try:
        for u in units:
            supported, max_size = u.raw_io_info()
            raw = {None: "n/a (libusb < 1.0.30)", 0: "not supported", 1: f"supported, max transfer {max_size}"}.get(
                supported, f"error {supported}")
            print(f"{u.serial:8s} bus {u.bus} port {u.port}  speed {SPEEDS.get(u.speed, u.speed)}  "
                  f"base rate {u.base_rate/1e6:g}MHz  RAW_IO {raw}")
        if args.cmd == "list":
            return 0

        size = parse_bytes(args.size)
        if size % 1024:
            sys.exit("--size must be a multiple of 1024 (the endpoint's packet size).")
        for u in units:
            if args.raw_io:
                supported, max_size = u.raw_io_info()
                if supported == 1 and max_size and size > max_size:
                    size = max_size - max_size % 1024
                    print(f"{u.serial}: transfer size lowered to {size} (RAW_IO maximum)")
        for u in units:
            print(f"{u.serial}: RAW_IO {u.set_raw_io(args.raw_io)}")
        print(f"{args.xfers} transfers of {size} bytes in flight per unit, {args.channels} channels, "
              f"pattern {args.pattern}")

        failed = False
        for rate in [parse_size(r) for r in args.rate.split(",")]:
            need = rate*args.channels/8/1e6
            print(f"\n{rate/1e6:g}MS/s x {args.channels}ch = {need:g}MB/s per unit, {len(units)} unit(s), "
                  f"{args.time:g}s")
            for u in units:
                u.start(rate, args.channels, args.pattern, args.xfers, size)
            t0, last, last_bytes = time.perf_counter(), time.perf_counter(), [0]*len(units)
            tv = Timeval(0, 50000)
            while time.perf_counter() - t0 < args.time and not all(u.ended for u in units):
                lib.libusb_handle_events_timeout_completed(ctx, byref(tv), None)
                now = time.perf_counter()
                if now - last >= 1.0:
                    parts = []
                    for i, u in enumerate(units):
                        st = u.status()
                        flags = "".join(f" {k.upper()}" for k in ["overflow", "error"] if st[k])
                        parts.append(f"{u.serial} {(u.bytes - last_bytes[i])/(now - last)/1e6:6.1f}MB/s{flags}")
                        last_bytes[i] = u.bytes
                    print(f"  t={now - t0:5.1f}s  " + "  ".join(parts))
                    last = now
            for u in units:
                u.stop(drain)
            for u in units:
                mbs  = u.measured/u.elapsed/1e6
                lost = u.final["overflow"] or u.final["error"] or u.ended_early or u.bad or u.errors
                failed |= bool(lost)
                print(f"  {u.serial:8s} {mbs:6.1f}MB/s of {need:g} over {u.elapsed:.1f}s, "
                      f"{u.measured/1e6:.0f}MB, {u.completed} transfers, status {u.final}"
                      + (f", stream ended early" if u.ended_early else "")
                      + (f", {u.bad} transfers off the pattern (first at byte {u.first_bad})" if u.bad else "")
                      + (f", transfer errors {u.errors}" if u.errors else "")
                      + ("  -> LOST DATA" if lost else "  -> OK"))
        return 1 if failed else 0
    finally:
        for u in units:
            u.close()
        lib.libusb_exit(ctx)

if __name__ == "__main__":
    sys.exit(main())
