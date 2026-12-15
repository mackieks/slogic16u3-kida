#!/usr/bin/env python3

#
# This file is part of SLogic16U3.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# Copyright (c) 2026 Mackie Kannard-Smith <mackieks@users.noreply.github.com>
# SPDX-License-Identifier: BSD-2-Clause

"""Release package: gateware images (Flash .bin for the DFU loader/remote update, SRAM .fs for JTAG), Linux tools
(slogic16u3_util, slogic16u3_record, slogic16u3_sync_record; --no-tools: built from the sources by the user), udev
rules, install guide (doc/INSTALL.md), licenses, build information and checksums.

    ./scripts/build_best.py                                   # Bitstream in build/ (timings met).
    ./scripts/release.py 0.1.0 [--build-dir build] [--allow-dirty]
    # -> release/slogic16u3-kida-0.1.0/ and release/slogic16u3-kida-0.1.0.tar.gz

    # Several images (kida fork: one unit, and the two roles of a synchronized pair):
    ./scripts/release.py 0.1.0 --no-tools --image single=build/release_single \\
        --image leader=build/release_leader --image follower=build/release_follower
    # -> gateware/slogic16u3-kida-0.1.0-{single,leader,follower}.{bin,fs}

Refused: a build without its timings met, a bitstream that is not a GW5AT-15 image, uncommitted changes
(unless --allow-dirty).
"""

import os
import sys
import shutil
import hashlib
import tarfile
import argparse
import datetime
import importlib
import subprocess

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))

from build_best import fmax_summary, worst_ratio

GW5AT15_IDCODE = 0x0001681b
TOOLS          = ["slogic16u3_util", "slogic16u3_record", "slogic16u3_sync_record"]
DEPENDENCIES   = ["litex", "migen", "litex_boards", "liteiclink", "usb3_pipe"]

def git(path, *args):
    r = subprocess.run(["git", "-C", path, *args], capture_output=True, text=True)
    return r.stdout.strip() if r.returncode == 0 else None

def image_check(data):
    """GW5AT-15 bitstream (as libslogic16u3 slogic_image_check): sync word a5c3, IDCODE command 0x06."""
    i = data.find(b"\xa5\xc3", 0, 1024)
    if i < 0 or data[i + 2] != 0x06:
        return "no Gowin sync word/IDCODE in the header"
    idcode = int.from_bytes(data[i + 6:i + 10], "big")
    if idcode != GW5AT15_IDCODE:
        return f"IDCODE 0x{idcode:08x}, not the GW5AT-15"
    if len(data) > 0x800000:
        return "larger than the application region (8MB)"
    return None

def image_build(build_dir):
    """Checked image of a build directory: (bin, fs, csr.csv, timings, Gowin version)."""
    gw  = os.path.join(build_dir, "gateware")
    binf, fsf = os.path.join(gw, "sipeed_slogic16u3.bin"), os.path.join(gw, "sipeed_slogic16u3.fs")
    for f in [binf, fsf]:
        if not os.path.exists(f):
            sys.exit(f"{f} missing: build the gateware first (scripts/build_best.py).")
    timings = fmax_summary(build_dir)
    if not timings or worst_ratio(timings) < 1.0:
        sys.exit(f"Timings not met in {build_dir}: {timings}")
    err = image_check(open(binf, "rb").read())
    if err:
        sys.exit(f"{binf}: {err}")
    gowin = open(os.path.join(gw, "impl", "pnr", "project.rpt.txt"), errors="ignore").read()
    gowin = next((l.split(":", 1)[1].strip() for l in gowin.splitlines() if "<Tool Version>" in l), "?")
    return binf, fsf, os.path.join(build_dir, "csr.csv"), timings, gowin

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("version",                                                 help="Release version (ex: 0.1.0).")
    parser.add_argument("--build-dir",   default=os.path.join(ROOT, "build"),     help="Gateware build directory (one image).")
    parser.add_argument("--image",       action="append", default=[],             help="NAME=BUILD_DIR: one image per build (repeatable, replaces --build-dir).")
    parser.add_argument("--no-tools",    action="store_true",                      help="No Linux tools in the package (built from the sources).")
    parser.add_argument("--output-dir",  default=os.path.join(ROOT, "release"),   help="Output directory.")
    parser.add_argument("--allow-dirty", action="store_true",                      help="Allow uncommitted changes.")
    args = parser.parse_args()

    name = f"slogic16u3-kida-{args.version}"
    out  = os.path.join(args.output_dir, name)

    # Checks.
    if git(ROOT, "status", "--porcelain") and not args.allow_dirty:
        sys.exit("Uncommitted changes (--allow-dirty to package anyway).")
    images = {}
    for spec in args.image or [f"={args.build_dir}"]:
        n, sep, d = spec.partition("=")
        if not sep or not d or n in images:
            sys.exit(f"--image {spec}: NAME=BUILD_DIR, one per name.")
        images[n] = image_build(d)

    # Tools.
    if not args.no_tools:
        subprocess.run(["make", "-s", "-C", os.path.join(ROOT, "software", "user")], check=True)

    # Package.
    if os.path.exists(out):
        shutil.rmtree(out)
    files = {}
    for n, (binf, fsf, csr, _, _) in images.items():
        suffix = f"-{n}" if n else ""
        files[f"gateware/{name}{suffix}.bin"] = binf
        files[f"gateware/{name}{suffix}.fs"]  = fsf
        files[f"gateware/csr{suffix}.csv"]    = csr
    if not args.no_tools:
        for t in TOOLS:
            files[f"tools/linux-x86_64/{t}"] = os.path.join(ROOT, "software", "user", "build", t)
    files.update({
        "udev/99-slogic16u3.rules"           : os.path.join(ROOT, "software", "udev", "99-slogic16u3.rules"),
        "INSTALL.md"                         : os.path.join(ROOT, "doc", "INSTALL.md"),
        "LICENSE"                            : os.path.join(ROOT, "LICENSE"),
        "licenses/LICENSE-BSL-1.0"           : os.path.join(ROOT, "gateware", "usb3_kida", "LICENSE-BSL-1.0"),
        "licenses/LICENSE-BSD-3-slogic16u3-trace" : os.path.join(ROOT, "gateware", "usb3_kida",
                                                                 "LICENSE-BSD-3-slogic16u3-trace"),
    })
    for dst, src in files.items():
        if not os.path.exists(src):
            sys.exit(f"{src} missing.")
        os.makedirs(os.path.dirname(os.path.join(out, dst)), exist_ok=True)
        shutil.copy2(src, os.path.join(out, dst))

    # Build information.
    deps = [("slogic_16u3", ROOT)]
    for m in DEPENDENCIES:
        try:
            p = os.path.dirname(importlib.import_module(m).__file__)
        except Exception:
            continue
        top = git(p, "rev-parse", "--show-toplevel")
        if top:
            deps.append((os.path.basename(top), top))
    with open(os.path.join(out, "BUILDINFO.txt"), "w", newline="\n") as f:
        f.write(f"SLogic16U3 LiteX gateware{'' if args.no_tools else '/tools'} (kida fork) {args.version}\n")
        f.write(f"Date      : {datetime.datetime.now(datetime.timezone.utc):%Y-%m-%d %H:%M UTC}\n")
        for n, (_, _, _, timings, gowin) in images.items():
            f.write(f"Image     : {n or '(default)'}: Gowin {gowin}, GW5AT-LV15MG132C1/I0 (version B), timings "
                    + ", ".join(f"{k} {v[1]:.1f}/{v[0]:.1f}MHz" for k, v in timings.items()) + "\n")
        f.write("Sources   :\n")
        for n, p in deps:
            rev, branch = git(p, "rev-parse", "--short=10", "HEAD"), git(p, "rev-parse", "--abbrev-ref", "HEAD")
            f.write(f"  {n:13s} {rev} ({branch})"
                    f"{' dirty' if git(p, 'status', '--porcelain', '--untracked-files=no') else ''}\n")

    # Checksums, archive.
    sums = []
    for d, _, fs in sorted(os.walk(out)):
        for fn in sorted(fs):
            p = os.path.join(d, fn)
            rel = os.path.relpath(p, out).replace(os.sep, "/")
            sums.append(f"{hashlib.sha256(open(p, 'rb').read()).hexdigest()}  {rel}")
    with open(os.path.join(out, "SHA256SUMS"), "w", newline="\n") as f:
        f.write("\n".join(sums) + "\n")
    tgz = out + ".tar.gz"
    with tarfile.open(tgz, "w:gz") as t:
        t.add(out, arcname=name)
    print(open(os.path.join(out, "BUILDINFO.txt")).read())
    print("\n".join(sums))
    print(f"\n{tgz}: {os.path.getsize(tgz)} bytes, sha256 {hashlib.sha256(open(tgz, 'rb').read()).hexdigest()}")

if __name__ == "__main__":
    main()
