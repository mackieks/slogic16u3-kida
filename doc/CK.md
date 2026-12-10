# CK: the CLK0/CLK1 header pins

Sipeed's wiki lists two "CK" pins on the input header: reserved sampling clock input/trigger output, not
implemented by the stock firmware. On the board they are CLK0 (the row after the CH0-7 group's GND row, next to
a 3V3 pin) and CLK1 (the last row, next to the pin 1 3V3). Sipeed's schematic (BANK1): DATA_CLK0 on **H13**
(IOB32A, GCLKT_1/BPLL_T_IN1) and DATA_CLK1 on **G13** (IOB32B, GCLKC_1/BPLL_C_IN1).

- CLK0 is a true clock pin with a dedicated PLL input: an external sample clock reference.
- CLK1 is the complement of the pair (no single-ended clock input): a strobe/data pin.

Other BANK1 nets from the same schematic: M8 BANK1_VREF_IN (input reference), J12 BANK1_PMW_OUT (PWM filtered
into VREF: the stock threshold), F13/E13 SYS_SCL/SYS_SDA, D13 SYS_BOOT (RECONFIG through 0R), C13/H14
MIPI_GPIO1/MIPI_GPIO0.

## Probe builds

`gateware/ck.py`, enabled with `--ck in` or `--ck out` (the direction is a build option, chosen when the pins
were thought to sit behind the channels' input dividers). CSR bank `ck` (5, 0x2800):

| Register | Fields |
|----------|--------|
| `ck_control` (0x2800) | `swap` [0] (reset 1): CLK0/CLK1 in place of CH14/CH15 in the captures; `oe` [5:4]; `static` [8]; `level` [13:12]; `div` [31:16] (reset 49) |
| `ck_status` (0x2804)  | `levels` [1:0]; `direction` [4] (1: outputs build) |
| `ck_edges` (0x2808)   | rising edges, CLK0 [15:0], CLK1 [31:16] (wrapping) |

- `--ck in`: both pins deserialized by IDES8 like the channels (same clocks, same latency).
- `--ck out`: both pins driven (LVCMOS33, 8mA), disabled at reset (`oe` = 0). Square waves from the sample
  clock (CLK0 = 100MHz/(2*(div+1)): 1MHz with div 49, CLK1 = CLK0/2) or static `level`s.

Build (Gowin 1.9.12.04: 1.9.12.02 maps the design to 36 BSRAMs, one more than the GW5AT-15 has):

```sh
./scripts/build_best.py --output-dir build/ck_in  -- --ck in  --usb-serial ckin
./scripts/build_best.py --output-dir build/ck_out -- --ck out --usb-serial ckout
```

## Bench checks (Windows or Linux, Python)

Host: `software/user/slogic16u3_ck.py` (pyusb; Windows: `pip install pyusb libusb-package`, and WinUSB on
1d50:605a with Zadig once). Install over the Sipeed DFU loader with slogic16u3-trace's `tools/slogic_dfu.py`
(Windows ready, never writes at or above 0x800000): MODE button (LED blinks red), `dump` a backup of each
unit first (keep it outside any repository), then `write <bin> --backup <dump>`, replug on a USB3 port.

1. Link and datapath: `slogic16u3_ck.py list`, `info`, then `capture -p counter -r 20M -n 1M` (every
   sample checked against the counter pattern) and `capture -p generator -r 20M -n 1M` (activity on all
   channels).
2. Inputs (`ckin` unit): `ck --watch`, then 3V3 through 1kOhm to CLK0, then to CLK1: the level and the edge
   counter of that pin follow, the other pin does not. Expected: Sipeed's mapping.
3. Outputs, one unit (`ckout` unit): jumpers CLK0 -> CH0 and CLK1 -> CH1 on its own header,
   `ck-set --oe 3 --div 49`, `capture -r 20M -n 1M`: CH0 at 1MHz, CH1 at 500kHz. Static levels for a meter:
   `ck-set --oe 3 --static --level 3` (both high), measured at the header.
4. Outputs to inputs, two units: `ckout` CLK0 -> `ckin` CLK0 and CH0, `ckout` CLK1 -> `ckin` CLK1, GND to GND.
   On `ckout`: `ck-set --oe 3 --div 49`. On `ckin`: `capture -r 100M -n 1M --compare 0,14`: CLK0 (slot 14)
   and CH0 at 1MHz with a constant offset, CLK1 (slot 15) at 500kHz. (A single synchronous read: higher
   rates may overflow the 16KB capture FIFO on Windows; the tool says so.)
5. Back to stock: MODE button, `slogic_dfu.py restore <dump>`.

Never drive a CK pin into another output: the outputs build drives only after `ck-set --oe`.

## Results

Outputs, one unit (2026-12-08): CLK0 looped to CH9 and CLK1 to CH13 on the same header, 1M samples at
20MS/s.

- Outputs off: CH9, CH13, CLK0 and CLK1 all flat.
- `--oe 1`: CLK0 and CH9 at 1.0000MHz, 50000 rising edges each, CH9 0 samples after CLK0 on every edge. CH13
  stays flat.
- `--oe 2`: CLK1 and CH13 at 0.5000MHz, 25000 rising edges each, CH13 1 sample after CLK1 on every edge. CH9
  stays flat.
- Static high reads 3.3V at the header on both pins, loaded by the CH9/CH13 inputs. A divider like the
  channels' would read about 2.2V there, so CLK0/CLK1 reach H13/G13 without one.

So Sipeed's mapping holds, both pins drive 3.3V, and a leader's CK outputs can drive a follower's CK inputs
directly. **The CK pins are 3.3V only**: unlike the channels, they have no divider to take 5V logic. Without a
divider, the inputs probe's LVCMOS15UD33 puts a ~0.75V threshold at the header. That's enough for a test, but
a sync build should receive with LVCMOS33.
