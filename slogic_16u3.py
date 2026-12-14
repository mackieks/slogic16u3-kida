#!/usr/bin/env python3

#
# This file is part of SLogic16U3.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2026 Mackie Kannard-Smith <mackieks@users.noreply.github.com>
# SPDX-License-Identifier: BSD-2-Clause

"""SLogic16U3: open LiteX gateware for the Sipeed SLogic16U3 USB3 logic analyzer.

    CH0-CH15 -> Sampler (IDES8) -> Analyzer (Capture, FIFO) -> USB3 Bulk IN (EP1) -> Host
                                    CSRs <- USB3 EP0 (Wishbone bridge) <- Host
    SPI Flash <- Flash core (remote update)

USB3: GTR12 Q0 lane 0 (125MHz REFCLK0) with USB3-PIPE, PIPE on the GTR12 TX clock (125MHz), LTSSM/Link
Layer/Core/SoC in sys (62.5MHz, 64-bit Link Layer words).
"""

import os
import re
import argparse

from migen import *
from migen.genlib.cdc import MultiReg

from litex.gen import *

from litex.build.generic_platform import Pins, IOStandard, Subsignal, Misc

from litex.soc.integration.soc      import SoCRegion
from litex.soc.integration.soc_core import SoCMini
from litex.soc.integration.builder  import Builder

from litex_boards.platforms import sipeed_slogic16u3

from gateware.crg      import CRG
from gateware.sampler  import GW5ASampler
from gateware.analyzer import Analyzer
from gateware.flash    import Flash
from gateware.ck       import CK
from gateware.sync     import Sync, SYNC_REF_DIV
from gateware.usb3     import USB3Device, USB3_VID, USB3_PID, USB3_MAX_BURST
from gateware.usb3_kida import USB3KIDADevice, USB3KIDAPHYStatus, add_usb3_kida_timing

# IOs ----------------------------------------------------------------------------------------------

_mspi_io = [
    # Configuration SPI Flash (MSPI pins, functions mapped at runtime by the Flash core).
    ("mspi", 0, Pins("K13 K14 L14 L13 M14 M13"), IOStandard("LVCMOS33")),
]

_ck_io = {
    # CLK0/CLK1 header pins (Sipeed schematic: DATA_CLK0 H13, DATA_CLK1 G13), direction set at build.
    "in" : [("ck", 0,
        Subsignal("clk0", Pins("H13")),
        Subsignal("clk1", Pins("G13")),
        IOStandard("LVCMOS15UD33"), # As the channels (no divider on CLK0/CLK1: ~0.75V threshold at the header).
    )],
    "out" : [("ck", 0,
        Subsignal("clk0", Pins("H13")),
        Subsignal("clk1", Pins("G13")),
        IOStandard("LVCMOS33"), Misc("DRIVE=8"),
    )],
}

_sync_io = {
    # CLK0/CLK1 header pins (no divider: 3.3V levels) for the sync roles: the leader drives the reference
    # (CLK0) and the strobe (CLK1), the follower receives them (CLK0, H13: GCLKT_1/BPLL_T_IN1, its sample PLL
    # reference).
    "leader" : [("sync", 0,
        Subsignal("clk0", Pins("H13")),
        Subsignal("clk1", Pins("G13")),
        IOStandard("LVCMOS33"), Misc("DRIVE=8"),
    )],
    "follower" : [("sync", 0,
        Subsignal("clk0", Pins("H13")),
        Subsignal("clk1", Pins("G13")),
        IOStandard("LVCMOS33"),
    )],
}

# Constants ----------------------------------------------------------------------------------------

FLASH_BUFFER_BASE = 0x20000000

# SLogic16U3 Base SoC ------------------------------------------------------------------------------

class SLogicBaseSoC(SoCMini):
    """SoC shared by the hardware target and the simulations: USB3 Device (EP0 Wishbone bridge, Bulk IN),
    Analyzer, Flash, fixed CSR map."""
    # Fixed CSR map (host software).
    csr_map = {
        "ctrl"           : 0,
        "analyzer"       : 1,
        "flash"          : 2,
        "usb3_phy"       : 3,
        "identifier_mem" : 4,
        "ck"             : 5,
        "ck_sync"        : 6,
    }

    def add_slogic(self, usb3_phy, samples, sample_cd="sample", base_rate=800e6, mspi_pads=None,
        usb_vid=USB3_VID, usb_pid=USB3_PID, usb_serial="0001", fifo_depth=1024,
        usb3_max_burst=USB3_MAX_BURST, with_analyzer=True, with_flash=True, usb3=None):
        # USB3 Device (EP0 Wishbone bridge, Bulk IN): USB3-PIPE on usb3_phy, or the given one (same
        # interface: bus, sink, flush) ------------------------------------------------------------
        if usb3 is None:
            usb3 = USB3Device(usb3_phy, self.sys_clk_freq,
                data_width = 64,
                vid        = usb_vid,
                pid        = usb_pid,
                serial     = usb_serial,
                max_burst  = usb3_max_burst)
        self.usb3 = usb3
        self.bus.add_master(name="usb3", master=usb3.bus)

        # Analyzer ---------------------------------------------------------------------------------
        if not with_analyzer:
            self.comb += usb3.sink.valid.eq(0)
        else:
            self.add_analyzer(usb3, samples, sample_cd, base_rate, fifo_depth)

        # Flash (remote update) --------------------------------------------------------------------
        if with_flash:
            self.flash = flash = Flash(mspi_pads)
            flash.add_csr()
            self.bus.add_slave(name="flash_buffer", slave=flash.bus,
                region=SoCRegion(origin=FLASH_BUFFER_BASE, size=flash.buffer_size, cached=False))

    def add_analyzer(self, usb3, samples, sample_cd, base_rate, fifo_depth):
        self.analyzer = analyzer = Analyzer(nchannels=16, ratio=8, data_width=64,
            base_rate  = base_rate,
            fifo_depth = fifo_depth,
            cd         = sample_cd)
        analyzer.add_csr()
        self.comb += [
            analyzer.samples.eq(samples),
            analyzer.source.connect(usb3.sink),
            usb3.flush.eq(analyzer.start),
        ]

# SLogic16U3 SoC -----------------------------------------------------------------------------------

class SLogicSoC(SLogicBaseSoC):
    def __init__(self, platform, sys_clk_freq=62.5e6, sample_clk_freq=100e6, sample_clk_source="serdes",
        usb_vid=USB3_VID, usb_pid=USB3_PID, usb_serial="0001", fifo_depth=2048, usb3_pll="QPLL0",
        usb3_max_burst=USB3_MAX_BURST, with_analyzer=True, with_flash=True, with_jtagbone=False,
        with_usb3_debug=False, with_usb3_counters=False, ck="none", usb3_stack="usb3pipe", sync="none"):
        assert ck in ["none", "in", "out"]
        assert sync in ["none", "leader", "follower"]
        assert (ck == "none") or (sync == "none") # Same pins.
        assert (sync == "none") or with_analyzer
        assert usb3_stack in ["usb3pipe", "kida"]
        assert (usb3_stack == "usb3pipe") or not (with_usb3_debug or with_usb3_counters)
        usb3_clk_freq = 125e6

        # SoCMini ----------------------------------------------------------------------------------
        ident = "SLogic16U3 LiteX" + ("" if ck == "none" else f" (CK {ck})")
        ident += "" if usb3_stack == "usb3pipe" else " (USB3 kida)"
        ident += "" if sync == "none" else f" (SYNC {sync})"
        SoCMini.__init__(self, platform, sys_clk_freq, ident=ident, ident_version=True)

        self.comb += [
            platform.request("clk125_oe").eq(1),  # 125MHz oscillator (GTR12 REFCLK0).
            platform.request("usb_pullup").eq(0), # SuperSpeed only.
        ]
        # Sync (CLK0/CLK1): the follower's sample clock comes from the leader's reference on CLK0.
        sync_pads  = None
        sample_ref = None # (clock, frequency) of the sample PLL, default: the USB3 PHY TX/PIPE clock.
        if sync != "none":
            platform.add_extension(_sync_io[sync])
            sync_pads = platform.request("sync")
            if sync == "follower":
                sample_ref = (sync_pads.clk0, sample_clk_freq/SYNC_REF_DIV)
                platform.add_period_constraint(sync_pads.clk0, 1e9*SYNC_REF_DIV/sample_clk_freq)

        usb3_kida = None
        if usb3_stack == "kida":
            # USB3: Gowin's USB 3.0 PHY IP + Kenta Ida's stack (PIPE clock: usb, PHY ref_clk: usb_ref)
            self.crg = CRG(platform, sys_clk_freq, with_usb_ref=True)
            usb3_kida = USB3KIDADevice(platform, self.crg,
                data_width = 64,
                vid        = usb_vid,
                pid        = usb_pid,
                serial     = usb_serial)
            if with_analyzer:
                self.crg.add_sample_clk(sample_clk_freq,
                    source          = sample_clk_source,
                    serdes_clk      = usb3_kida.cd_usb.clk if sample_ref is None else sample_ref[0],
                    serdes_clk_freq = usb3_clk_freq     if sample_ref is None else sample_ref[1])
            add_usb3_kida_timing(platform, usb3_kida, self.crg, self.crg.cd_sys.clk)
            self.usb3_phy = usb3_phy = USB3KIDAPHYStatus(usb3_kida)
            usb3_u0  = usb3_kida.u0
        else:
            self.add_usb3_pipe(platform, sys_clk_freq, sample_clk_freq, sample_clk_source, usb3_clk_freq,
                usb3_pll, with_analyzer, sample_ref)
            usb3_phy = self.usb3_phy
            usb3_u0  = usb3_phy.u0

        # USB3 Bring-up Debug (GTR12 status/UPAR, snapshots, LTSSM history: JTAGBone) --------------
        if with_usb3_debug:
            from gateware.usb3_debug import USB3Debug
            gtr12 = self.usb3_serdes.gtr12
            gtr12.add_status_csr()
            gtr12.upar.add_csr()
            self.usb3_debug = usb3_debug = USB3Debug(gtr12, self.usb3_serdes, usb3_phy, cd="tx",
                sys_clk_freq = sys_clk_freq)

        # JTAGBone (CSRs over the JTAG port, ex: USB3 bring-up) ------------------------------------
        if with_jtagbone:
            self.add_jtagbone()

        self.add_slogic_analyzer(platform, usb3_phy, usb3_kida, usb3_u0, usb_vid, usb_pid, usb_serial,
            fifo_depth, usb3_max_burst, sample_clk_freq, with_analyzer, with_flash, with_usb3_debug,
            with_usb3_counters, ck)

        # Sync (leader/follower: reference, strobe, capture start/strobe timestamps).
        if sync != "none":
            capture = self.analyzer.capture
            self.ck_sync = sync_core = Sync(sync, [sync_pads.clk0, sync_pads.clk1] if sync == "leader" else
                [None, sync_pads.clk1], ratio=8,
                capture_started = capture.started,
                capture_running = capture.running)
            sync_core.add_csr()
            self.comb += sync_core.locked.eq(self.crg.sample_pll.locked)

    def add_usb3_pipe(self, platform, sys_clk_freq, sample_clk_freq, sample_clk_source, usb3_clk_freq,
        usb3_pll, with_analyzer, sample_ref=None):
        # USB3 SerDes (GTR12 Q0 lane 0, 125MHz REFCLK0) --------------------------------------------
        from usb3_pipe import GW5USB3SerDes, USB3PHY
        # CRG (the sample clock comes from the GTR12 TX clock: created after the SerDes).
        self.cd_gtr12 = ClockDomain()
        self.crg = CRG(platform, sys_clk_freq)
        self.comb += [
            self.cd_gtr12.clk.eq(self.crg.cd_sys.clk),
            self.cd_gtr12.rst.eq(self.crg.cd_sys.rst),
        ]
        # GTR12 configuration (USB3-PIPE gw5: QPLL0 with Gowin's USB 3.0 PHY IP CDR/PLL settings).
        from usb3_pipe.gw5 import gw5_usb3_csr_config
        csr_config = gw5_usb3_csr_config(0, "5G", "125M", position="Q0", pll=usb3_pll)
        usb3_serdes = GW5USB3SerDes(platform,
            sys_clk        = self.crg.cd_sys.clk,
            sys_clk_freq   = usb3_clk_freq,
            lane           = 0,
            rx_idle_source = "~astat5",
            with_upar      = True,
            upar_clk       = self.crg.cd_sys.clk, # Quad AHB/UPAR clock running from the start.
            xcvr_cd        = "gtr12",
            tx_cdc         = False,               # SerDes logic on the GTR12 TX clock.
            refclk         = "125M",
            pll            = usb3_pll,            # QPLL0 (as Gowin's USB 3.0 PHY IP) or QPLL1.
            csr_config     = csr_config,
        )
        self.usb3_serdes = usb3_serdes = ClockDomainsRenamer({"sys": "tx"})(usb3_serdes)
        if with_analyzer:
            self.crg.add_sample_clk(sample_clk_freq,
                source          = sample_clk_source,
                serdes_clk      = usb3_serdes.gtr12.cd_tx.clk if sample_ref is None else sample_ref[0],
                serdes_clk_freq = usb3_clk_freq               if sample_ref is None else sample_ref[1])

        # USB3 PHY (PIPE on the GTR12 TX clock, LTSSM/Link Layer in sys) ---------------------------
        self.usb3_phy = usb3_phy = USB3PHY(
            serdes        = usb3_serdes,
            sys_clk_freq  = sys_clk_freq,
            role          = "device",
            link_words    = 2,
            pipe_cd       = "tx",
            pipe_clk_freq = usb3_clk_freq,
            pipe_rx_depth = 64,  # No Bulk OUT: control/link traffic only from the host.
            with_u1u2     = False)
        self.add_usb3_phy_status(usb3_phy)

    def add_slogic_analyzer(self, platform, usb3_phy, usb3, usb3_u0, usb_vid, usb_pid, usb_serial, fifo_depth,
        usb3_max_burst, sample_clk_freq, with_analyzer, with_flash, with_usb3_debug, with_usb3_counters, ck):
        # Sampler / SLogic (USB3 Device, Analyzer, Flash) ------------------------------------------
        samples = Signal(8*16)
        if with_analyzer:
            la_pads = platform.request("la")
            self.sampler = sampler = GW5ASampler(la_pads.ch, nchannels=16, ratio=8)
            samples = sampler.samples

            # CK (CLK0/CLK1 header pins): CH14/CH15 slots of the captures when swapped.
            if ck != "none":
                platform.add_extension(_ck_io[ck])
                ck_pads = platform.request("ck")
                self.ck = ck_core = CK([ck_pads.clk0, ck_pads.clk1], direction=ck, ratio=8)
                ck_core.add_csr()
                swap = Signal()
                self.specials += MultiReg(ck_core.swap, swap, "sample")
                samples = Signal(8*16)
                for j in range(8):
                    for i in range(16):
                        s = sampler.samples[16*j + i]
                        if i >= 14:
                            s = Mux(swap, ck_core.words[i - 14][j], s)
                        self.comb += samples[16*j + i].eq(s)
        platform.add_extension(_mspi_io)
        self.add_slogic(usb3_phy, samples,
            sample_cd  = "sample",
            base_rate  = 8*sample_clk_freq,
            mspi_pads  = platform.request("mspi"),
            usb_vid    = usb_vid,
            usb_pid    = usb_pid,
            usb_serial = usb_serial,
            fifo_depth     = fifo_depth,
            usb3_max_burst = usb3_max_burst,
            with_analyzer  = with_analyzer,
            with_flash     = with_flash,
            usb3           = usb3)

        # USB3 Device Core bring-up debug: Link Layer statistics, Data Packets rings.
        if with_usb3_debug:
            self.usb3.core.add_csr()
            self.usb3_debug.add_dpp_rings(self.usb3.core)

        # USB3 Bulk IN throughput counters (capture running: JTAGBone, without the bring-up debug).
        if with_usb3_counters and with_analyzer:
            from gateware.usb3_debug import USB3Debug
            if not with_usb3_debug:
                self.usb3_debug = USB3Debug(with_ltssm_history=False)
            self.usb3_debug.add_bulk_in_counters(self.usb3.core, self.usb3.bulk_in,
                enable = self.analyzer.running)

        # Led (on: U0, blinking: capture running) --------------------------------------------------
        blink = Signal(24)
        self.sync += blink.eq(blink + 1)
        running = self.analyzer.running if with_analyzer else 0
        self.comb += platform.request("user_led").eq(usb3_u0 & ~(running & blink[23]))

    def add_usb3_phy_status(self, phy):
        """Minimal PHY status: LTSSM state, U0, SerDes ready."""
        from litex.soc.interconnect.csr import CSRStatus, CSRField
        phy.status = CSRStatus(fields=[
            CSRField("ltssm_state", size=len(phy.ltssm_state), offset=0),
            CSRField("u0",          size=1, offset=8),
            CSRField("ready",       size=1, offset=9),
        ])
        self.comb += [
            phy.status.fields.ltssm_state.eq(phy.ltssm_state),
            phy.status.fields.u0.eq(phy.u0),
            phy.status.fields.ready.eq(phy.ready),
        ]

# Gowin Workaround ---------------------------------------------------------------------------------

def gowin_distributed_memories(platform, max_depth=64):
    """Memories mapped to distributed RAMs (syn_ramstyle attribute added to the generated Verilog
    before the Gowin project is created), the 35 BSRAMs (half used per inferred SDPB/SDPX9B) being kept
    for the deep buffers (USB3 packets slots, capture FIFO):
    - Initialized memories (identifier, USB3 descriptors: small; Gowin 1.9.10 also rejects initialized
      BSRAMs on the GW5AT-15A: PA2128).
    - Shallow memories (depth <= max_depth: FIFOs, CDCs).
    Memories with an asynchronous read port are mapped to distributed RAMs by LiteX (Gowin toolchain)."""
    toolchain     = platform.toolchain
    build_project = toolchain.build_project
    attr          = ' /* synthesis syn_ramstyle = "distributed_ram" */'
    def _build_project():
        v_file = f"{toolchain._build_name}.v"
        v      = open(v_file).read()
        v      = re.sub(r"(reg \[\d+:0\] (\w+)\[0:\d+\]);(\s*initial begin\s*\$readmemh\(\"[^\"]+\", \2\);)",
            r"\1" + attr + r";\3", v)
        def shallow(m):
            if ("syn_ramstyle" in m.group(0)) or (int(m.group(2)) + 1 > max_depth):
                return m.group(0)
            return m.group(1) + attr + ";"
        v      = re.sub(r"(reg \[\d+:0\] \w+\[0:(\d+)\])[^;\n]*;", shallow, v)
        open(v_file, "w").write(v)
        build_project()
    toolchain.build_project = _build_project

# Build --------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="SLogic16U3: open LiteX gateware for the Sipeed SLogic16U3.")
    parser.add_argument("--build",             action="store_true",     help="Build bitstream.")
    parser.add_argument("--load",              action="store_true",     help="Load bitstream (SRAM, JTAG).")
    parser.add_argument("--output-dir",        default="build",         help="Build directory.")
    parser.add_argument("--sys-clk-freq",      default=62.5e6, type=float, help="System clock frequency.")
    parser.add_argument("--sample-clk-freq",   default=100e6,  type=float, help="Sample clock frequency (base samplerate: 8x).")
    parser.add_argument("--sample-clk-source", default="serdes",       help="Sample clock source.", choices=["serdes", "osc"])
    parser.add_argument("--usb-vid",           default=USB3_VID, type=lambda x: int(x, 0), help="USB Vendor ID.")
    parser.add_argument("--usb-pid",           default=USB3_PID, type=lambda x: int(x, 0), help="USB Product ID.")
    parser.add_argument("--usb-serial",        default="0001",          help="USB Serial Number.")
    parser.add_argument("--fifo-depth",        default=2048, type=int,   help="Capture FIFO depth (64-bit words).")
    parser.add_argument("--no-analyzer",       action="store_true",     help="Build without the Analyzer (USB3 bring-up).")
    parser.add_argument("--no-flash",          action="store_true",     help="Build without the Flash core.")
    parser.add_argument("--no-memory-hook",    action="store_true",     help="Memories mapping left to Gowin (no gowin_distributed_memories).")
    parser.add_argument("--with-jtagbone",     action="store_true",     help="Enable JTAGBone (CSRs over JTAG).")
    parser.add_argument("--with-usb3-debug",   action="store_true",     help="Enable USB3 bring-up debug CSRs.")
    parser.add_argument("--with-usb3-counters", action="store_true",    help="Enable USB3 Bulk IN throughput counters CSRs.")
    parser.add_argument("--usb3-max-burst",    default=USB3_MAX_BURST, type=int, help="USB3 Bulk IN Max Burst (packets slots).", choices=[2, 4, 8, 16])
    parser.add_argument("--usb3-pll",          default="QPLL0",         help="GTR12 lane PLL.", choices=["QPLL0", "QPLL1"])
    parser.add_argument("--ck",                default="none",          help="CLK0/CLK1 header pins (CK).", choices=["none", "in", "out"])
    parser.add_argument("--sync",              default="none",          help="Sync role on CLK0/CLK1 (leader: reference and strobe out, follower: sampling on the leader's reference).", choices=["none", "leader", "follower"])
    parser.add_argument("--usb3-stack",        default="usb3pipe",      help="USB3 implementation: USB3-PIPE (open PHY and stack) or Gowin's USB 3.0 PHY IP with Kenta Ida's stack (kida).", choices=["usb3pipe", "kida"])
    parser.add_argument("--device-version",    default="B",             help="GW5AT-15 device version (A: Gowin 1.9.10).", choices=["A", "B"])
    parser.add_argument("--place-option",      default=2, type=int,     help="Gowin place algorithm.", choices=[0, 1, 2, 3, 4])
    parser.add_argument("--route-option",      default=1, type=int,     help="Gowin route algorithm.", choices=[0, 1, 2])
    parser.add_argument("--replicate-resources", default=0, type=int,   help="Gowin resources replication (timings vs logic).", choices=[0, 1])
    args = parser.parse_args()

    platform = sipeed_slogic16u3.Platform(device_version=args.device_version, toolchain="gowin")
    platform.toolchain.options["place_option"]        = args.place_option
    platform.toolchain.options["route_option"]        = args.route_option
    platform.toolchain.options["replicate_resources"] = args.replicate_resources
    if not args.no_memory_hook:
        gowin_distributed_memories(platform)

    soc = SLogicSoC(platform,
        sys_clk_freq       = args.sys_clk_freq,
        sample_clk_freq    = args.sample_clk_freq,
        sample_clk_source  = args.sample_clk_source,
        usb_vid            = args.usb_vid,
        usb_pid            = args.usb_pid,
        usb_serial         = args.usb_serial,
        usb3_pll           = args.usb3_pll,
        fifo_depth         = args.fifo_depth,
        usb3_max_burst     = args.usb3_max_burst,
        with_jtagbone      = args.with_jtagbone,
        with_usb3_debug    = args.with_usb3_debug,
        with_usb3_counters = args.with_usb3_counters,
        with_analyzer      = not args.no_analyzer,
        with_flash         = not args.no_flash,
        ck                 = args.ck,
        sync               = args.sync,
        usb3_stack         = args.usb3_stack,
    )
    if args.build and (args.usb3_stack == "kida"):
        soc.usb3.add_sources(args.output_dir) # Gowin USB 3.0 PHY IP, stack, descriptors.
    builder = Builder(soc, output_dir=args.output_dir, csr_csv=os.path.join(args.output_dir, "csr.csv"),
        csr_json=os.path.join(args.output_dir, "csr.json"))
    builder.build(run=args.build)

    # Binary bitstream for the Flash (DFU loader/remote update): Gowin impl/pnr/project.bin.
    if args.build:
        import shutil
        gateware_dir = os.path.join(args.output_dir, "gateware")
        shutil.copyfile(os.path.join(gateware_dir, "impl", "pnr", "project.bin"),
            os.path.join(gateware_dir, f"{platform.name}.bin"))

    if args.load:
        prog = platform.create_programmer(kit="openfpgaloader")
        prog.load_bitstream(builder.get_bitstream_filename(mode="sram"))

if __name__ == "__main__":
    main()
