#!/usr/bin/env python3
#
# This file is part of SLogic16U3.
#
# Copyright (c) 2026 Mackie Kannard-Smith <mackieks@users.noreply.github.com>
# SPDX-License-Identifier: BSD-2-Clause

"""
usb3d_prbs: Bulk IN link capacity of radiolok's slogic16u3-trace image (usb3d, 1209:0001) as a reference.

Vendor request 0x02 = 1 makes the image send PRBS15 on EP1 IN, advancing only when the endpoint takes a word:
the rate the host gets is the link's capacity, and every byte is checked (no loss expected). Same libusb
asynchronous path as slogic16u3_usbbench.py (ctypes; WinUSB RAW_IO switchable on Windows), whose helpers it uses.

    python usb3d_prbs.py -t 10                 # 16 transfers of 1 MB.
    python usb3d_prbs.py -t 10 --size 256K --xfers 16 --raw-io 0
"""

import sys
import time
import ctypes
import argparse

from ctypes import c_int, c_uint, c_uint8, c_void_p, c_ubyte, POINTER, byref, cast

from slogic16u3_usbbench import (load_libusb, libusb_version, check, Transfer, TRANSFER_CB, Timeval,
    DeviceDescriptor, TRANSFER_TYPE_BULK, TRANSFER_COMPLETED, TRANSFER_CANCELLED, TRANSFER_STATUS, SPEEDS,
    parse_bytes)

VID, PID = 0x1209, 0x0001
EP_IN    = 0x81

# PRBS15 (x^15 + x^14 + 1), 8 bits per byte, bit 0 first, as tools/debug/u3prbs.py.
def prbs15_table():
    s, out = 0x7FFF, bytearray(32767)
    for i in range(32767):
        v = 0
        for k in range(8):
            b = ((s >> 14) ^ (s >> 13)) & 1
            s = ((s << 1) | b) & 0x7FFF
            v |= b << k
        out[i] = v
    return bytes(out)

def main():
    ap = argparse.ArgumentParser(description="usb3d (slogic16u3-trace) PRBS15 Bulk IN link capacity.")
    ap.add_argument("-t", "--time",  default=10.0, type=float, help="Seconds.")
    ap.add_argument("--xfers",       default=16,   type=int,   help="Transfers in flight.")
    ap.add_argument("--size",        default="1M",             help="Bytes per transfer (multiple of 1024).")
    ap.add_argument("--raw-io",      default=1,    type=int, choices=[0, 1], help="WinUSB RAW_IO (Windows).")
    ap.add_argument("--nocheck",     action="store_true",      help="Count only.")
    args = ap.parse_args()
    size = parse_bytes(args.size)

    lib = load_libusb()
    for name, restype, argtypes in [
        ("libusb_bulk_transfer", c_int, [c_void_p, c_ubyte, c_void_p, c_int, POINTER(c_int), c_uint])]:
        f = getattr(lib, name)
        f.restype, f.argtypes = restype, argtypes
    ctx = c_void_p()
    check(lib, lib.libusb_init(byref(ctx)), "init")
    print(f"libusb {libusb_version(lib)}, Python {sys.version.split()[0]}, {sys.platform}")

    # Device.
    devs = POINTER(c_void_p)()
    n    = check(lib, lib.libusb_get_device_list(ctx, byref(devs)), "device list")
    dev  = None
    for i in range(n):
        d = DeviceDescriptor()
        lib.libusb_get_device_descriptor(devs[i], byref(d))
        if (d.idVendor, d.idProduct) == (VID, PID):
            dev = devs[i]
            break
    if dev is None:
        sys.exit(f"No {VID:04x}:{PID:04x} (usb3d) device.")
    h = c_void_p()
    check(lib, lib.libusb_open(dev, byref(h)), "open")
    print(f"usb3d bus {lib.libusb_get_bus_number(dev)} port {lib.libusb_get_port_number(dev)} "
          f"speed {SPEEDS.get(lib.libusb_get_device_speed(dev))}")
    lib.libusb_free_device_list(devs, 1)
    check(lib, lib.libusb_claim_interface(h, 0), "claim interface")
    if hasattr(lib, "libusb_endpoint_set_raw_io"):
        rc = lib.libusb_endpoint_set_raw_io(h, EP_IN, args.raw_io)
        print(f"RAW_IO {'on' if args.raw_io else 'off'}" if rc == 0 else f"RAW_IO: {lib.libusb_error_name(rc).decode()}")
        if args.raw_io and rc == 0:
            m = lib.libusb_get_max_raw_io_transfer_size(h, EP_IN)
            if m > 0 and size > m:
                size = m - m % 1024
                print(f"transfer size lowered to {size} (RAW_IO maximum)")

    def vendor(value):
        rc = lib.libusb_control_transfer(h, 0x40, 0x02, value, 0, None, 0, 1000)
        if rc < 0:
            sys.exit(f"vendor request 0x02 = {value}: {lib.libusb_error_name(rc).decode()}")

    # Normal stream, drained, then PRBS (restarts the sequence).
    vendor(0)
    buf, got = (c_ubyte*65536)(), c_int()
    while lib.libusb_bulk_transfer(h, EP_IN, buf, 65536, byref(got), 50) == 0:
        pass
    vendor(1)

    tab  = prbs15_table()
    tab2 = tab*(size//len(tab) + 3)
    st   = {"total": 0, "errs": 0, "phase": None, "run": True, "fail": None, "inflight": 0, "n": 0}

    def check_data(d):
        if st["phase"] is None:
            for skip in range(8):
                p = (tab + tab[:64]).find(d[skip:skip + 32])
                if p >= 0:
                    break
            if p < 0:
                sys.exit(f"PRBS phase not found: {d[:16].hex()}")
            st["phase"], d = p, d[skip:]
        ref = tab2[st["phase"]:st["phase"] + len(d)]
        if d != ref:
            st["errs"] += sum(1 for x, y in zip(d, ref) if x != y)
            p = (tab + tab[:64]).find(d[-32:])
            st["phase"] = (p + 32) % len(tab) if p >= 0 else 0
        else:
            st["phase"] = (st["phase"] + len(d)) % len(tab)

    xfers = []
    def callback(tp):
        t = tp.contents
        st["inflight"] -= 1
        if t.status != TRANSFER_COMPLETED:
            if t.status != TRANSFER_CANCELLED:
                st["fail"] = st["fail"] or TRANSFER_STATUS[t.status]
            st["run"] = False
            return
        n = t.actual_length
        st["total"] += n
        st["n"]     += 1
        if not args.nocheck and n:
            check_data(ctypes.string_at(t.buffer, n))
        if st["run"] and lib.libusb_submit_transfer(tp) == 0:
            st["inflight"] += 1
    cb = TRANSFER_CB(callback)
    for i in range(args.xfers):
        t    = lib.libusb_alloc_transfer(0)
        b    = (c_ubyte*size)()
        tc   = t.contents
        tc.dev_handle, tc.endpoint, tc.type, tc.timeout = h, EP_IN, TRANSFER_TYPE_BULK, 2000
        tc.length, tc.callback, tc.buffer = size, cast(cb, c_void_p), cast(b, c_void_p)
        xfers.append((t, b))
    print(f"{args.xfers} transfers of {size} bytes in flight, {'no check' if args.nocheck else 'every byte checked'}")

    t0 = last = time.perf_counter()
    last_total = 0
    for t, _ in xfers:
        check(lib, lib.libusb_submit_transfer(t), "submit")
        st["inflight"] += 1
    tv = Timeval(0, 50000)
    while time.perf_counter() - t0 < args.time and st["run"]:
        lib.libusb_handle_events_timeout_completed(ctx, byref(tv), None)
        now = time.perf_counter()
        if now - last >= 1.0:
            print(f"  t={now - t0:5.1f}s  {(st['total'] - last_total)/(now - last)/1e6:6.1f}MB/s  bad bytes {st['errs']}")
            last, last_total = now, st["total"]
    dt = time.perf_counter() - t0
    total = st["total"]
    st["run"] = False
    for t, _ in xfers:
        lib.libusb_cancel_transfer(t)
    tvs = Timeval(0, 10000)
    t1 = time.perf_counter()
    while st["inflight"] > 0 and time.perf_counter() - t1 < 3:
        lib.libusb_handle_events_timeout_completed(ctx, byref(tvs), None)
    vendor(0)
    print(f"{total/1e6:.1f} MB in {dt:.2f} s = {total/dt/1e6:.1f} MB/s, {st['n']} transfers, bad bytes {st['errs']}"
          + ("" if args.nocheck else ", all checked") + (f", transfer failed: {st['fail']}" if st["fail"] else ""))
    for t, _ in xfers:
        lib.libusb_free_transfer(t)
    lib.libusb_release_interface(h, 0)
    lib.libusb_close(h)
    lib.libusb_exit(ctx)
    return 1 if (st["errs"] or st["fail"]) else 0

if __name__ == "__main__":
    sys.exit(main())
