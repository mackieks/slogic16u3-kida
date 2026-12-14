#
# This file is part of SLogic16U3.
#
# Copyright (c) 2026 Mackie Kannard-Smith <mackieks@users.noreply.github.com>
# SPDX-License-Identifier: BSD-2-Clause

"""slogic16u3_sync_record on two simulated units (sim:sync=leader/follower: one sample clock, the follower's
strobe 50 base samples after the leader's, inputs that are a function of the absolute time): files and
sidecar, the alignment checked sample by sample, the counter check, an overflow marking the capture invalid,
metadata, refusals. Skipped when the host software is not built."""

import os
import json
import time
import array
import signal
import tempfile
import subprocess
import unittest

ROOT     = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RECORDER = os.path.join(ROOT, "software", "user", "build", "slogic16u3_sync_record")

LEADER   = "sim:sync=leader,fast"
FOLLOWER = "sim:sync=follower,fast"

@unittest.skipUnless(os.path.exists(RECORDER), "recorder not built (make -C software/user)")
class TestSyncRecord(unittest.TestCase):
    def setUp(self):
        self.tmp    = tempfile.TemporaryDirectory()
        self.prefix = os.path.join(self.tmp.name, "cap")

    def tearDown(self):
        self.tmp.cleanup()

    def record(self, *args, leader=LEADER, follower=FOLLOWER, prefix=None):
        cmd = [RECORDER, "--leader", leader, "--follower", follower, "-o", prefix or self.prefix, *args]
        p = subprocess.run(cmd, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=60)
        return p.returncode, p.stderr

    def sidecar(self):
        with open(self.prefix + ".json") as f:
            return json.load(f)

    def samples(self, role):
        a = array.array("H")
        with open(f"{self.prefix}-{role}.raw", "rb") as f:
            a.frombytes(f.read())
        return a

    def test_aligned(self):
        self.check_aligned(FOLLOWER, 0)

    def test_aligned_dither(self):
        # Follower's strobe a base sample late (an edge on a sample boundary): same alignment, residual +1.
        self.check_aligned("sim:sync=follower,fast,dither", 1)

    def check_aligned(self, follower, residual):
        rc, err = self.record("-r", "200M", "-n", "4M", follower=follower)
        self.assertEqual(rc, 0, err)
        s = self.sidecar()
        self.assertTrue(s["valid"], s["invalid_reasons"])
        self.assertEqual(s["warnings"], [])
        self.assertEqual(s["sync"]["strobe_residual_base_samples"], residual)
        self.assertEqual(s["sync"]["raw_offset_base_samples"], s["sync"]["offset_base_samples"] + residual)
        self.assertEqual((s["samplerate"], s["channels"], s["divider"]), (200000000, 16, 4))
        for role in ["leader", "follower"]:
            u = s["units"][role]
            self.assertEqual(u["bytes"], 2*4000000)
            self.assertEqual(u["samples"], 4000000)
            self.assertEqual(os.path.getsize(f"{self.prefix}-{role}.raw"), u["bytes"])
            self.assertTrue(u["strobe_seen"])
            self.assertFalse(u["overflow"] or u["ram_overflow"])
        self.assertEqual(s["units"]["leader"]["strobe_base_samples"], 16) # 2 cycles after its start.
        # The follower started first: the same instants sit offset samples later in its file.
        off = s["sync"]["offset_base_samples"]
        self.assertEqual(off % 4, 0)
        self.assertEqual(s["sync"]["offset_samples"], off/4)
        m, sl, k = self.samples("leader"), self.samples("follower"), off//4
        self.assertGreater(k, 0)
        n = min(len(m), len(sl) - k)
        self.assertGreater(n, 100000)
        self.assertEqual(m[:n], sl[k:k + n])
        self.assertNotEqual(m[:1000], sl[:1000])

    def test_latency_warning(self):
        # A latency 4 base samples off (rewired): the data is intact, the sidecar warns.
        rc, err = self.record("-n", "1M", "--latency", "46")
        self.assertEqual(rc, 0, err)
        s = self.sidecar()
        self.assertTrue(s["valid"])
        self.assertEqual(abs(s["sync"]["strobe_residual_base_samples"]), 4)
        self.assertEqual(len(s["warnings"]), 1)

    def test_stopped_by_user(self):
        # Continuous capture at the sim's real pace, stopped with SIGINT (Ctrl-C): valid, files contiguous.
        cmd = [RECORDER, "--leader", "sim:sync=leader", "--follower", "sim:sync=follower", "-r", "20M",
            "--pattern", "counter", "--verify", "-o", self.prefix]
        p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        time.sleep(1.5)
        p.send_signal(signal.SIGINT)
        err = p.communicate(timeout=30)[1]
        self.assertEqual(p.returncode, 0, err)
        s = self.sidecar()
        self.assertTrue(s["valid"], s["invalid_reasons"])
        self.assertEqual(s["stopped_by"], "user")
        self.assertIsNone(s["requested_samples"])
        for role in ["leader", "follower"]:
            u = s["units"][role]
            self.assertGreater(u["samples"], 2000000) # > 0.1 s at 20 MS/s (after ~1 s of setup).
            self.assertEqual(u["verify"]["errors"], 0)
            self.assertEqual(os.path.getsize(f"{self.prefix}-{role}.raw"), u["bytes"])

    def test_counter_verified(self):
        rc, err = self.record("-r", "100M", "-n", "1M", "--pattern", "counter", "--verify")
        self.assertEqual(rc, 0, err)
        s = self.sidecar()
        self.assertTrue(s["valid"], s["invalid_reasons"])
        for role in ["leader", "follower"]:
            self.assertEqual(s["units"][role]["verify"]["errors"], 0)
            self.assertEqual(s["units"][role]["verify"]["samples"], 1000000)

    def test_eight_channels(self):
        rc, err = self.record("-r", "400M", "-c", "8", "-n", "1M", "--pattern", "counter", "--verify")
        self.assertEqual(rc, 0, err)
        s = self.sidecar()
        self.assertTrue(s["valid"], s["invalid_reasons"])
        self.assertEqual(s["units"]["follower"]["bytes"], 1000000)

    def test_overflow_invalid(self):
        # The follower's host link limited to 1 MB/s: its FIFO overflows, the capture is invalid.
        rc, err = self.record("-r", "200M", "-n", "4M", follower="sim:sync=follower,rate=1e6")
        self.assertEqual(rc, 2, err)
        s = self.sidecar()
        self.assertFalse(s["valid"])
        self.assertTrue(s["units"]["follower"]["overflow"])
        self.assertTrue(any(r.startswith("follower: capture overflow") for r in s["invalid_reasons"]))

    def test_meta(self):
        meta = {"setup": {"target": "test board", "probes": 32}, "channels": {"leader": ["CLK", "D0"]}}
        path = os.path.join(self.tmp.name, "setup.json")
        with open(path, "w") as f:
            json.dump(meta, f)
        rc, err = self.record("-n", "1M", "--meta", path, "--set", "capture=power-up",
            "--set", 'notes=a "quoted" note')
        self.assertEqual(rc, 0, err)
        s = self.sidecar()
        self.assertEqual(s["meta"], meta)
        self.assertEqual(s["info"], {"capture": "power-up", "notes": 'a "quoted" note'})

    def test_refusals(self):
        bad = os.path.join(self.tmp.name, "bad.json")
        with open(bad, "w") as f:
            f.write('{"a": [1, 2,]}')
        self.assertEqual(self.record("-n", "1M", "--meta", bad)[0], 1)
        self.assertEqual(self.record("-n", "1M", leader="sim:fast")[0], 1)     # Not a sync build.
        self.assertEqual(self.record("-n", "1M", leader=FOLLOWER)[0], 1)       # Wrong role.
        self.assertEqual(self.record("-n", "1M", "--verify")[0], 1)            # Needs the counter.
        self.assertEqual(self.record("-n", "64M", "--defer-write", "--buffer", "16M")[0], 1)
        self.assertEqual(self.record("-n", "1M")[0], 0)
        self.assertEqual(self.record("-n", "1M")[0], 1)                         # Files exist.
        self.assertEqual(self.record("-n", "1M", "-f")[0], 0)

if __name__ == "__main__":
    unittest.main()
