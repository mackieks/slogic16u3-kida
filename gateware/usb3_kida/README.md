# usb3_kida: Gowin USB 3.0 PHY IP + Kenta Ida's SuperSpeed stack

The `--usb3-stack kida` USB3 implementation of the gateware (see `../usb3_kida.py`): Gowin's USB 3.0 PHY IP
(PIPE, 32-bit at 125MHz) under Kenta Ida's open SuperSpeed device stack, whose Link Layer sends at the line
rate (no store-and-forward). The PHY ref_clk (125MHz) comes from the sys PLL (the GW5AT-15 has two PLLs:
no third one as in slogic16u3-trace). slogic16u3-trace measured it at ~417MB/s Bulk IN on an AMD xHCI, where
USB3-PIPE's 62.5MHz 64-bit Link Layer reaches ~386MB/s: enough for 16 channels at 200MS/s (400MB/s).

| Path | Origin | License |
|------|--------|---------|
| `veryl/` | Kenta Ida's USB 3.0 stack, [ciniml/fpga_samples](https://github.com/ciniml/fpga_samples) `rtl/usb3` at `41354eb`, through [radiolok/slogic16u3-trace](https://github.com/radiolok/slogic16u3-trace) `rtl/usb/usb3` at `fabc3df` (its `rln:` timing changes for 125MHz on the GW5AT-15) | BSL-1.0 (`LICENSE-BSL-1.0`) |
| `sv/` | SystemVerilog generated from `veryl/` (`veryl build` in `veryl/`, Veryl 0.22.0): the gateware build doesn't need Veryl | BSL-1.0 |
| `board/serdes.csr` | Gowin USB 3.0 PHY IP SerDes quad setup (Q0 lane 0, QPLL0, 125MHz REFCLK0), through slogic16u3-trace | Gowin IP output |
| `ip/` | Gowin IP generator inputs, from slogic16u3-trace | BSD-3-Clause (`LICENSE-BSD-3-slogic16u3-trace`) |
| `usb3_kida_top.v` | PHY + stack wiring for the LiteX SoC, adapted from slogic16u3-trace's `rtl/usb3d.v` | BSD-3-Clause |

The encrypted Gowin IP (USB 3.0 PHY, UPAR arbiter) is not redistributed: `gowin_usb3_phy_ip()` generates it
from the installed Gowin EDA (GowinModGen for the `SerDes_Top` wrapper, the PHY and arbiter bodies
synthesized into netlists) once per Gowin version, in `build/gowin_usb3_ip/`.

## SLogic changes to the stack (`slogic:` in `veryl/usb3_device.veryl`)

- **EP0 SoC bus bridge** (`o_xb_*`/`i_xb_*`): the LiteX CommUSB vendor requests (0xC3 read / 0x43 write,
  bRequest 0, `{wIndex, wValue}` byte address, wLength 4..512), so the host software of the USB3-PIPE build
  (libslogic16u3, sigrok, scopehal, litex_server) works unchanged. Their data stage goes through a 128-word
  buffer (`xb_ram`, framer words 0x1C00-0x1C7F). A read is requested at its SETUP; the host's request for its
  data packet waits until the bridge has filled the buffer (`i_xb_done`), as USB3-PIPE's EP0 does. A write is
  requested once its data packet is in the buffer (a bad one is retried); writes are posted and executed in
  order before any later read.
- **EP1 IN**: `i_txw_last` closes the packet with the stream's last word (short packet, or a ZLP after a full
  one: the end of a capture); `STREAM_FLUSH_US = 0` never closes one on idle (low samplerates: no short packet
  mid-capture). `i_in_flush` (capture start) and CLEAR_FEATURE(ENDPOINT_HALT) on EP1 IN drop the data not
  sent yet.
- Descriptors: generated per build by `usb3_kida_descriptor_rom()` (VID/PID, strings, serial; EP1 Bulk IN only,
  bMaxBurst 15; BOS with the MS OS 2.0 platform capability: Windows binds WinUSB without Zadig), replacing
  `sv/usb3_descriptor_rom.sv`.

To regenerate `sv/` after changing `veryl/`: `veryl build` in `veryl/` (Veryl 0.22.0, the version
slogic16u3-trace pins).

## Build and hardware status

    ./scripts/build_best.py --output-dir build/kida -- --usb3-stack kida

The stack's 125MHz timing closes in some placements only (as slogic16u3-trace's: best of the place options).
Validated on hardware (SLogic16U3, AMD xHCI, Linux): enumeration at 5Gbps, `slogic16u3_util info`,
`flash probe`/`flash read` through the EP0 bridge, `slogic16u3_util check` 198/198, `slogic16u3_util bench`
400.0MB/s at 16ch@200MHz, 8ch@400MHz and 4ch@800MHz, 400MB/s for 30s with no overflow.
