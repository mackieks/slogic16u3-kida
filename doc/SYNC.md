# Sync: two units sampling in lockstep

Two SLogic16U3 units, a leader and a follower, capture 32 channels as one instrument through the CLK0/CLK1 header
pins (see [CK.md](CK.md) for the pins): the follower samples on the leader's clock (no drift), and both timestamp
the start of their capture and a strobe from the leader, so the two captures line up to the base sample
(1.25 ns at 800 MHz) without using a channel.

- **leader** (`--sync leader`): CLK0 drives a reference clock (sample clock/4: 25 MHz), CLK1 a strobe that rises
  2 sample clock cycles after its capture starts (optionally a square wave after that, for alignment checks).
- **follower** (`--sync follower`): its sample PLL takes CLK0 as reference (25 MHz x 48 = 1200 MHz VCO); CLK1 is
  deserialized like the channels.
- Both latch, in the sample clock domain, the cycle of their capture start and of the strobe's rising edge. The
  strobe position in a capture, in base samples: `P = (strobe_cycle - start_cycle)*8 + strobe_bit`.
- `gateware/sync.py`, CSR bank `ck_sync` (6, 0x3000): `control` (`enable` [0]: leader outputs on, `wave` [1],
  `div` [31:16]), `status` (`leader` [0], `strobe_seen` [1], `strobe_bit` [6:4], `locked` [8]), `start_cycle`
  and `strobe_cycle` (64-bit). `--sync` and `--ck` are exclusive; the sync builds use the kida USB 3 stack.

## Wiring

| Leader | Follower | |
|--------|-------|---|
| CLK0   | CLK0  | 25 MHz reference |
| CLK1   | CLK1  | strobe |
| GND    | GND   | |

For alignment checks, also wire the leader's CLK1 to one channel on both units (CH9 below). The leader drives
CLK0/CLK1 only once enabled (`ref`, or any capture); the follower's pins are inputs. Replugging the leader turns
its outputs off: the follower unlocks until they are back on.

## Build and install

```sh
./scripts/build_best.py --output-dir build/sync_leader   -- --usb3-stack kida --sync leader   --usb-serial leader
./scripts/build_best.py --output-dir build/sync_follower -- --usb3-stack kida --sync follower --usb-serial follower
```

The release images are these two builds (serials `leader` and `follower`) plus a single-unit kida build.

Install over Sipeed's DFU loader (MODE button: LED blinking red), one unit in the loader at a time, a full
backup of each unit first (keep it outside the repository, labelled: the backup check compares the DFU loader
region, which is the same on every unit):

```sh
slogic16u3_util dfu dump unitB-factory.bin
slogic16u3_util dfu update slogic16u3-kida-<version>-follower.bin --backup unitB-factory.bin
```

The loader does not enumerate on every port/cable (USB 2 errors -71: try another port or a USB 2.0 hub), and
on one unit it now and then returns 0xff for a read's first byte: the DFU commands read such chunks again.

## Tools (software/user)

`slogic16u3_sync.py` (Python, ctypes libusb): setup and checks.

```sh
python3 slogic16u3_sync.py status                       # Units, roles, follower lock, last timestamps.
python3 slogic16u3_sync.py ref                          # Leader outputs on (--off: off).
python3 slogic16u3_sync.py capture -r 200M -n 10M --wave 49 --compare 9 --latency 50
```

`capture` enables the leader's outputs, waits for the follower's lock, starts the follower then the leader, and
prints both strobe positions and the alignment; `--wave 49` toggles CLK1 at 1 MHz after the strobe and
`--compare 9` checks every edge of CH9 on both units after alignment (leader minus follower, base samples).

`slogic16u3_sync_record` (C, Linux): the recorder.

```sh
slogic16u3_sync_record -o captures/run1                  # 200 MS/s x 16 channels each, until Enter/Ctrl-C.
slogic16u3_sync_record -o captures/run1 -t 5 --meta setup.json --set capture=power-up
slogic16u3_sync_record -o captures/test -t 5 --pattern counter --verify   # Every sample checked.
```

- Finds the leader and follower by role (or `--leader`/`--follower`: serial or device URI), enables the leader's outputs, waits
  for the follower's lock, starts the follower then the leader, and streams both until `-t`/`-n` (exact sample
  counts) or Enter/Ctrl-C.
- Per unit, one thread reads the USB stream into a RAM ring (`--buffer`, 2 GB) and one writes the ring to the
  file; `--defer-write` keeps the whole capture in RAM and writes it afterwards.
- Files: `<prefix>-leader.raw` and `<prefix>-follower.raw`, exactly as streamed (16 channels: uint16
  little-endian per sample, bit n = CHn), and `<prefix>.json`.
- **A capture is invalid** (exit code 2, `"valid": false` with the reasons) on a capture overflow in either
  unit, a full RAM ring, a stream or write error, a short capture (`-t`/`-n`), a missing strobe, or the follower's
  PLL losing its lock (polled every 50 ms). Never stitched over.

Sidecar (`format: slogic16u3-sync-capture`, version 1):

| Field | |
|-------|---|
| `valid`, `invalid_reasons`, `warnings` | warnings: the data is intact but something needs a look (a strobe residual beyond +-1) |
| `samplerate`, `channels`, `sample_format`, `pattern`, `base_rate`, `divider` | |
| `requested_samples`, `stopped_by` (`limit`, `user`, `error`, `disk-space`), `duration_s`, `created_utc` | |
| `sync.offset_base_samples`, `sync.offset_samples` | `P_follower - P_leader - latency` rounded to the cycle (8 base samples): **leader sample i <-> follower sample i + offset_samples** |
| `sync.raw_offset_base_samples`, `sync.strobe_residual_base_samples` | before the rounding, and what it took off (0 or +-1: see Latency) |
| `sync.latency_base_samples` | `--latency` (default 50) |
| `units.leader`, `units.follower` | `serial`, `ident` (build date), `file`, `bytes`, `samples` (in the file), `unit_samples` (captured by the unit: more than `samples` after Enter/Ctrl-C, the transfers in flight at the stop), `overflow`, `ram_overflow`, `stream_error`, `write_error`, `start_cycle`, `strobe_cycle`, `strobe_bit`, `strobe_base_samples` (P), `strobe_sample`, `locked_before`/`after`, `lock_lost`, `ring_max_fill`, `verify` |
| `meta` | the `--meta` JSON object (setup, channel map...) |
| `info` | the `--set KEY=VALUE` strings (capture kind, notes...) |

Linux: raise `usbcore.usbfs_memory_mb` (16 MB by default, shared by all units), e.g. to 512.

## Latency

`latency` is the leader's strobe output against its own channels, in base samples: a constant of the gateware
and the wiring, measured with CLK1 also on a channel of both units:
`slogic16u3_sync.py capture -r 200M -n 10M --wave 49 --compare 9` gives the offset before the latency (at
200 MS/s and above: at lower rates a sample spans several base samples and the offset moves within one).

Measured 2026-12-10: **50 base samples (62.5 ns)**; with `--latency 50` every CH9 edge lines
up at 0. Wires of a different length move it by about one base sample per 25 cm: measure again after rewiring.

**The strobe's bit dithers; the alignment is rounded to the cycle.** On this setup the strobe reaches the
follower's CLK1 right at a base sample boundary: once the units had warmed up, the follower saw it at bit 3 in some
runs and bit 2 in others, while CH9 (another input, not on a boundary) stayed put: the raw offset moved by one
(+50/+51) with the bit, the channels didn't. Since both units count cycles of the same clock, the strobe only
has to fix the whole cycles between their counters, and the latency the sub-cycle part: both tools round
`P_follower - P_leader - latency` to the cycle (8 base samples) and report what that took off (the residual: 0
or +-1 here). Up to +-3 base samples of strobe jitter is absorbed; a larger residual means the latency no
longer fits the wiring (the recorder warns). Calibrate with the most common raw CH9 offset.

## Results (2026-12-10, laptop: AMD xHCI, Ubuntu 26.04, both units on one controller)

- Both units: `check` 198/198 (the follower on the leader's reference) and 400.0 MB/s at 16ch@200, 8ch@400 and
  4ch@800 MHz; usbbench, both units at once, 400 MB/s each for 30 s (24 GB), no overflow.
- Synced captures at 200 MS/s: three runs, ~50,000 CH9 edges each, all at +50 base samples, zero spread
  (strobe bit 2); later runs, units warm: bit 3 in most, CH9 at +51 (raw) with it.
- `slogic16u3_sync_record`, both units, 200 MS/s x 16 channels, to the laptop's NVMe (WD SN560, ~3 GB/s for
  two files at once):
  - 5 s and 30 s with the counter pattern: valid, 1e9 and 6e9 samples per unit (4 and 24 GB), every sample
    read back from disk and checked, zero errors; RAM rings at most 1% full.
  - Six 1 s captures of the inputs: CH9 (the leader's strobe on both units) rises exactly `offset_samples`
    later in the follower's file, every time (strobe bit 3, residual +1: the unrounded offset would have been a
    quarter sample off).
  - Continuous, stopped with SIGINT after 5 s: valid, `stopped_by: user`, files gap-free (counter checked).
