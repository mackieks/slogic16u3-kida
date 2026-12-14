#
# This file is part of SLogic16U3.
#
# Copyright (c) 2026 Mackie Kannard-Smith <mackieks@users.noreply.github.com>
# SPDX-License-Identifier: BSD-2-Clause

"""USB3 Device on Gowin's USB 3.0 PHY IP with Kenta Ida's SuperSpeed stack (--usb3-stack kida).

Same interface as gateware/usb3.py USB3Device (EP0 Wishbone bridge for the LiteX CommUSB requests, EP1
Bulk IN of the capture data: the host software doesn't change), another USB3 implementation:
- PHY: Gowin's USB 3.0 PHY IP (GTR12 Q0 lane 0, QPLL0, 125MHz REFCLK0; PIPE: 32-bit at 125MHz), generated
  from the installed Gowin EDA at build time (encrypted IP, not redistributed): the GowinModGen SerDes
  wrapper (SerDes_Top) and the PHY/UPAR arbiter bodies synthesized into netlists, as slogic16u3-trace's
  rtl/build.sh does.
- LTSSM, Link, Protocol and Device layers: Kenta Ida's USB 3.0 stack (Veryl, BSL-1.0, from
  ciniml/fpga_samples through radiolok/slogic16u3-trace with its 125MHz timing changes) on the PIPE clock,
  with the SLogic changes (EP0 SoC bus bridge, EP1 IN end of stream/flush): usb3_kida/veryl, generated
  SystemVerilog in usb3_kida/sv (`veryl build` there, Veryl 0.22.0), board wiring in usb3_kida_top.v.

Clock domains: usb (PIPE clock, 125MHz), usb_ref (125MHz from the sys PLL: the PHY IP ref_clk), sys (EP0
Wishbone master, capture stream).

The stack sends the data at the line rate with no store-and-forward (~417MB/s Bulk IN measured on an AMD
xHCI with slogic16u3-trace, where USB3-PIPE's 62.5MHz 64-bit Link Layer reaches ~386MB/s).
"""

import os
import re
import time
import shutil
import subprocess

from migen import *
from migen.genlib.cdc import MultiReg

from litex.gen import *

from litex.soc.interconnect import stream
from litex.soc.interconnect import wishbone

from gateware.usb3 import USB3_VID, USB3_PID

# Constants ----------------------------------------------------------------------------------------

KIDA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "usb3_kida")
ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# Order matters: packages first, the descriptor ROM (generated per build) before the device.
KIDA_SV = ["usb3_pkg", "usb3_crc_pkg", "usb3_scrambler", "usb3_rx_fifo", "usb3_rx_parser", "usb3_tx_framer",
    "usb3_ltssm", "usb3_link", "usb3_top", "usb3_descriptor_rom", "usb3_device"]

KIDA_INSTANCE = "usb3_kida" # Instance name (hierarchical nets of the timing constraints).

USB3_KIDA_MAX_BURST  = 15   # Usb3Device IN_BUFS - 1.
USB3_KIDA_EP0_WORDS  = 128  # xb_ram: largest LiteX CommUSB request (512 bytes).
USB3_KIDA_MS_VENDOR  = 0x20 # MS OS 2.0 descriptors vendor code (Usb3Device MS_VENDOR_CODE).

# Descriptor ROM -----------------------------------------------------------------------------------

def _le16(x):
    return [x & 0xff, x >> 8]

def _string_desc(s):
    b = s.encode("utf-16-le")
    return [2 + len(b), 0x03] + list(b)

def usb3_kida_descriptor_rom(vid, pid, manufacturer, product, serial):
    """SystemVerilog of usb3_desc_pkg/Usb3DescriptorRom (the interface of the Veryl
    usb3_descriptor_rom, generated as slogic16u3-trace's gen_descriptor_rom.py does) with the SLogic
    descriptors: one vendor interface with EP1 Bulk IN (1024 bytes, bMaxBurst 15), the strings of this
    build, the BOS (USB 2.0 Extension, SuperSpeed USB Device Capability, Microsoft OS 2.0 platform
    capability: WinUSB bound by Windows without Zadig)."""
    rom_base = 0x1000
    dev = ([0x12, 0x01] + _le16(0x0310) + [0x00, 0x00, 0x00, 0x09] + _le16(vid) + _le16(pid)
           + _le16(0x0100) + [0x01, 0x02, 0x03, 0x01])
    ep_comp_in = [0x06, 0x30, USB3_KIDA_MAX_BURST, 0x00, 0x00, 0x00]
    cfg_body = ([0x09, 0x04, 0x00, 0x00, 0x01, 0xFF, 0x00, 0x00, 0x00] +
                [0x07, 0x05, 0x81, 0x02] + _le16(1024) + [0x00] + ep_comp_in)
    cfg  = [0x09, 0x02] + _le16(9 + len(cfg_body)) + [0x01, 0x01, 0x00, 0xC0, 0x00] + cfg_body
    str0 = [0x04, 0x03, 0x09, 0x04]
    str1 = _string_desc(manufacturer)
    str2 = _string_desc(product)
    str3 = _string_desc(serial)
    msos = ([0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x06] + _le16(10 + 20) +
            [0x14, 0x00, 0x03, 0x00] + list(b"WINUSB\0\0") + [0]*8)
    uuid = [0xDF, 0x60, 0xDD, 0xD8, 0x89, 0x45, 0xC7, 0x4C, 0x9C, 0xD2, 0x65, 0x9D, 0x9E, 0x64, 0x8A, 0x9F]
    cap_usb2 = [0x07, 0x10, 0x02, 0x02, 0x00, 0x00, 0x00]
    cap_ss   = [0x0A, 0x10, 0x03, 0x00] + _le16(0x000E) + [0x03, 0x0A] + _le16(0x07FF)
    cap_msos = ([0x1C, 0x10, 0x05, 0x00] + uuid + [0x00, 0x00, 0x03, 0x06] + _le16(len(msos)) +
                [USB3_KIDA_MS_VENDOR, 0x00])
    bos = ([0x05, 0x0F] + _le16(5 + len(cap_usb2) + len(cap_ss) + len(cap_msos)) + [0x03] +
           cap_usb2 + cap_ss + cap_msos)
    table = [("DEV", dev), ("CFG", cfg), ("STR0", str0), ("STR1", str1), ("STR2", str2), ("STR3", str3),
             ("BOS", bos), ("MSOS", msos)]

    words, offs = [], {}
    for name, d in table:
        offs[name] = (len(words), len(d))
        d = d + [0]*((-len(d)) % 4)
        words += [d[i:i + 4] for i in range(0, len(d), 4)]
    assert len(words) <= 256

    sv = ["// Generated by gateware/usb3_kida.py (SLogic16U3): usb3_desc_pkg/Usb3DescriptorRom with the",
          "// descriptors of this build (interface of Kenta Ida's usb3_descriptor_rom, BSL-1.0).",
          "package usb3_desc_pkg;",
          f"    localparam logic [13-1:0] ROM_BASE = 13'h{rom_base:04X};"]
    for name, (a, n) in offs.items():
        sv.append(f"    localparam logic [13-1:0] {name}_ADDR = 13'h{rom_base + a:04X};")
        sv.append(f"    localparam logic [11-1:0] {name}_LEN  = 11'd{n};")
    sv += [f"    localparam logic [8-1:0]  MS_VENDOR_CODE = 8'h{USB3_KIDA_MS_VENDOR:02X};",
           "endpackage",
           "",
           "module Usb3DescriptorRom #(",
           "    parameter logic [16-1:0] VENDOR_ID  = 16'h1209,",
           "    parameter logic [16-1:0] PRODUCT_ID = 16'h0001",
           ") (",
           "    input  var logic [8-1:0]  i_addr,",
           "    output var logic [32-1:0] o_data",
           ");",
           "    always_comb begin",
           "        case (i_addr)"]
    for i, w in enumerate(words):
        sv.append(f"            8'd{i}: o_data = 32'h{w[3]:02X}{w[2]:02X}{w[1]:02X}{w[0]:02X};")
    sv += ["            default: o_data = 32'h0;",
           "        endcase",
           "    end",
           "endmodule",
           ""]
    return "\n".join(sv)

# Gowin IP -----------------------------------------------------------------------------------------

def gowin_ide_path():
    gw_sh = shutil.which("gw_sh") or shutil.which("gw_sh.exe")
    if gw_sh is None:
        raise OSError("Gowin EDA (gw_sh) not found in PATH.")
    return os.path.dirname(os.path.dirname(os.path.realpath(gw_sh)))

def gowin_usb3_phy_ip(ip_dir=None):
    """Gowin's USB 3.0 PHY IP of the installed Gowin EDA, generated once (as slogic16u3-trace's
    rtl/build.sh does) in ip_dir (default: build/gowin_usb3_ip/<Gowin EDA directory name>, shared by the
    builds, parallel ones included): returns the SerDes_Top wrapper and the PHY/UPAR arbiter netlists."""
    ide = gowin_ide_path()
    if ip_dir is None:
        ip_dir = os.path.join(ROOT_DIR, "build", "gowin_usb3_ip", os.path.basename(os.path.dirname(ide)))
    os.makedirs(ip_dir, exist_ok=True)
    lock = os.path.join(ip_dir, ".lock")
    while True:
        try:
            os.close(os.open(lock, os.O_CREAT | os.O_EXCL))
            break
        except (FileExistsError, PermissionError): # PermissionError: being removed (Windows).
            time.sleep(1) # Another build generating it.
    try:
        return _gowin_usb3_phy_ip(ide, ip_dir)
    finally:
        for _ in range(10):
            try:
                os.remove(lock)
                break
            except PermissionError: # Another build trying to open it (Windows).
                time.sleep(0.1)

def _gowin_usb3_phy_ip(ide, ip_dir):
    exe  = ".exe" if os.name == "nt" else ""
    ipc  = os.path.join(ide, "ipcore", "SERDES_IP")
    src  = os.path.join(KIDA_DIR, "ip")
    fwd  = lambda p: os.path.abspath(p).replace("\\", "/")
    def run(cmd, cwd, log):
        with open(os.path.join(cwd, log), "w") as f:
            if subprocess.call(cmd, cwd=cwd, stdout=f, stderr=subprocess.STDOUT) != 0:
                raise OSError(f"Gowin IP generation failed: {cmd} (see {os.path.join(cwd, log)}).")

    serdes = os.path.join(ip_dir, "ip", "serdes.v")
    upar   = os.path.join(ip_dir, "upar_arbiter.vg")
    phy    = os.path.join(ip_dir, "usb3_0_phy.vg")
    for d in ["ip", "upar", "phy"]:
        os.makedirs(os.path.join(ip_dir, d), exist_ok=True)

    # SerDes_Top wrapper (GowinModGen).
    if not os.path.exists(serdes):
        mod = open(os.path.join(src, "serdes.mod")).read()
        mod = re.sub(r"(?m)^-path .*$", f"-path {fwd(os.path.join(ip_dir, 'ip'))}/", mod)
        open(os.path.join(ip_dir, "ip", "serdes.mod"), "w").write(mod)
        run([os.path.join(ide, "bin", "GowinModGen" + exe), "-do", fwd(os.path.join(ip_dir, "ip", "serdes.mod"))],
            cwd=ip_dir, log="modgen.log")

    # UPAR arbiter body.
    if not os.path.exists(upar):
        d = os.path.join(ip_dir, "upar")
        for f in os.listdir(os.path.join(ipc, "data", "Upar_Arbiter")):
            shutil.copy(os.path.join(ipc, "data", "Upar_Arbiter", f), d)
        shutil.copy(os.path.join(src, "syn_ip.tcl"), d)
        shutil.copy(os.path.join(src, "upar_define.vh"),    os.path.join(d, "define.vh"))
        shutil.copy(os.path.join(src, "upar_parameter.vh"), os.path.join(d, "parameter.vh"))
        run([os.path.join(ide, "bin", "gw_sh" + exe), "syn_ip.tcl", "upar_arbiter", "~upar_arbiter_wrap.SerDes_Top",
             "upar_arbiter_wrap.v", "upar_arbiter.v"], cwd=d, log="syn.log")
        shutil.copy(os.path.join(d, "impl", "gwsynthesis", "upar_arbiter.vg"), upar)

    # USB 3.0 PHY body.
    if not os.path.exists(phy):
        d = os.path.join(ip_dir, "phy")
        for f in os.listdir(os.path.join(ipc, "IPlib", "USB30PHY", "data")):
            shutil.copy(os.path.join(ipc, "IPlib", "USB30PHY", "data", f), d)
        for f in ["usb3_0_phy_name.v", "usb3_0_phy_top_define.vh", "syn_ip.tcl"]:
            shutil.copy(os.path.join(src, f), d)
        run([os.path.join(ide, "bin", "gw_sh" + exe), "syn_ip.tcl", "usb3_0_phy", "USB3_0_PHY_Top",
             "usb3_0_phy_top.v", "usb3_0_phy.v"], cwd=d, log="syn.log")
        shutil.copy(os.path.join(d, "impl", "gwsynthesis", "usb3_0_phy.vg"), phy)

    return [serdes, upar, phy]

# EP1 Bulk IN Stream --------------------------------------------------------------------------------

class USB3KIDAStream(LiteXModule):
    """Capture data (sys, data_width-bit words, `last`: end of the capture) to the stack's EP1 IN word
    stream (usb, 32-bit, byte 0 first). Each word carries the capture epoch (toggled by flush, at each
    capture start): the words of an earlier capture still in the CDC are dropped, and in_flush (usb,
    pulse) tells the stack to drop its unsent data when the epoch changes."""
    def __init__(self, data_width=64, cdc_depth=16):
        self.sink      = sink = stream.Endpoint([("data", data_width)]) # sys
        self.flush     = Signal()   # sys, pulse.
        self.txw_valid = Signal()   # usb...
        self.txw_data  = Signal(32)
        self.txw_last  = Signal()
        self.txw_ready = Signal()
        self.in_flush  = Signal()

        # # #

        epoch = Signal()
        self.sync += If(self.flush, epoch.eq(~epoch))
        self.cdc = cdc = stream.ClockDomainCrossing([("data", data_width), ("epoch", 1)],
            cd_from="sys", cd_to="usb", depth=cdc_depth)
        self.comb += [
            sink.connect(cdc.sink, omit={"epoch"}),
            cdc.sink.epoch.eq(epoch),
        ]
        epoch_usb   = Signal()
        epoch_usb_d = Signal()
        self.specials += MultiReg(epoch, epoch_usb, "usb")
        self.sync.usb += epoch_usb_d.eq(epoch_usb)
        self.comb += self.in_flush.eq(epoch_usb != epoch_usb_d)
        self.converter = converter = ClockDomainsRenamer("usb")(stream.Converter(data_width, 32))
        drop = Signal()
        self.comb += [
            drop.eq(cdc.source.epoch != epoch_usb),
            converter.sink.valid.eq(cdc.source.valid & ~drop),
            converter.sink.data.eq(cdc.source.data),
            converter.sink.last.eq(cdc.source.last),
            cdc.source.ready.eq(converter.sink.ready | drop),
            self.txw_valid.eq(converter.source.valid),
            self.txw_data.eq(converter.source.data),
            self.txw_last.eq(converter.source.last),
            converter.source.ready.eq(self.txw_ready),
        ]

# EP0 SoC Bus Bridge -------------------------------------------------------------------------------

class USB3KIDAEP0Bridge(LiteXModule):
    """Wishbone master for the stack's EP0 SoC bus bridge (Usb3Device o_xb_*/i_xb_*, usb clock domain).

    usb: a read is requested at its SETUP, a write once its data is in the stack's buffer (xb_ram): the
    write data is copied out to the write data CDC (2 cycles a word), then the request goes to sys (a read
    arriving during a write's copy waits). sys: requests executed in order (the writes before any later
    read: posted writes, as USB3-PIPE's USB3EP0Wishbone), read data back to usb, written to xb_ram, then
    xb_done (the stack sends the data packet the host asked for)."""
    def __init__(self, max_words=USB3_KIDA_EP0_WORDS):
        self.bus = bus = wishbone.Interface(data_width=32, address_width=32, addressing="word") # sys

        # Stack ports (usb).
        self.xb_req   = xb_req   = Signal()
        self.xb_we    = xb_we    = Signal()
        self.xb_addr  = xb_addr  = Signal(32)
        self.xb_len   = xb_len   = Signal(8)
        self.xb_rden  = xb_rden  = Signal()
        self.xb_raddr = xb_raddr = Signal(7)
        self.xb_rdata = xb_rdata = Signal(32)
        self.xb_wr    = xb_wr    = Signal()
        self.xb_waddr = xb_waddr = Signal(7)
        self.xb_wdata = xb_wdata = Signal(32)
        self.xb_done  = xb_done  = Signal()

        # # #

        self.req_cdc = req_cdc = stream.ClockDomainCrossing([("we", 1), ("addr", 32), ("len", 8)],
            cd_from="usb", cd_to="sys", depth=4)
        self.wdata_cdc = wdata_cdc = stream.ClockDomainCrossing([("data", 32)],
            cd_from="usb", cd_to="sys", depth=2*max_words)
        self.rdata_cdc = rdata_cdc = stream.ClockDomainCrossing([("data", 32)],
            cd_from="sys", cd_to="usb", depth=16)

        # usb: requests.
        r_we    = Signal()
        r_addr  = Signal(32)
        r_len   = Signal(8)
        p_valid = Signal()
        p_we    = Signal()
        p_addr  = Signal(32)
        p_len   = Signal(8)
        count   = Signal(8)
        self.usb_fsm = usb_fsm = ClockDomainsRenamer("usb")(FSM(reset_state="IDLE"))
        self.sync.usb += If(xb_req & ~usb_fsm.ongoing("IDLE"),
            p_valid.eq(1),
            p_we.eq(xb_we),
            p_addr.eq(xb_addr),
            p_len.eq(xb_len),
        )
        usb_fsm.act("IDLE",
            If(xb_req | p_valid,
                NextValue(r_we,    Mux(p_valid, p_we,   xb_we)),
                NextValue(r_addr,  Mux(p_valid, p_addr, xb_addr)),
                NextValue(r_len,   Mux(p_valid, p_len,  xb_len)),
                NextValue(p_valid, 0),
                NextValue(count,   0),
                If(Mux(p_valid, p_we, xb_we),
                    NextState("COPY-READ")
                ).Else(
                    NextState("REQUEST")
                )
            )
        )
        usb_fsm.act("COPY-READ",
            xb_rden.eq(1),
            xb_raddr.eq(count),
            NextState("COPY-WRITE")
        )
        usb_fsm.act("COPY-WRITE",
            wdata_cdc.sink.valid.eq(1),
            wdata_cdc.sink.data.eq(xb_rdata),
            If(wdata_cdc.sink.ready,
                NextValue(count, count + 1),
                If(count == (r_len - 1),
                    NextState("REQUEST")
                ).Else(
                    NextState("COPY-READ")
                )
            )
        )
        usb_fsm.act("REQUEST",
            req_cdc.sink.valid.eq(1),
            req_cdc.sink.we.eq(r_we),
            req_cdc.sink.addr.eq(r_addr),
            req_cdc.sink.len.eq(r_len),
            If(req_cdc.sink.ready,
                NextState("IDLE")
            )
        )

        # usb: read data into xb_ram, xb_done after the last word.
        waddr = Signal(7)
        self.comb += [
            rdata_cdc.source.ready.eq(1),
            xb_wr.eq(rdata_cdc.source.valid),
            xb_waddr.eq(waddr),
            xb_wdata.eq(rdata_cdc.source.data),
        ]
        self.sync.usb += [
            xb_done.eq(0),
            If(rdata_cdc.source.valid,
                waddr.eq(waddr + 1),
                If(rdata_cdc.source.last,
                    waddr.eq(0),
                    xb_done.eq(1),
                )
            )
        ]

        # sys: Wishbone accesses.
        req   = req_cdc.source
        index = Signal(8)
        rdata = Signal(32)
        self.sys_fsm = sys_fsm = FSM(reset_state="IDLE")
        sys_fsm.act("IDLE",
            NextValue(index, 0),
            If(req.valid,
                If(req.we,
                    NextState("WRITE")
                ).Else(
                    NextState("READ")
                )
            )
        )
        sys_fsm.act("WRITE",
            bus.stb.eq(wdata_cdc.source.valid),
            bus.cyc.eq(wdata_cdc.source.valid),
            bus.we.eq(1),
            bus.sel.eq(0xf),
            bus.adr.eq(req.addr[2:] + index),
            bus.dat_w.eq(wdata_cdc.source.data),
            If(bus.stb & (bus.ack | bus.err),
                wdata_cdc.source.ready.eq(1),
                NextValue(index, index + 1),
                If(index == (req.len - 1),
                    req.ready.eq(1),
                    NextState("IDLE")
                )
            )
        )
        sys_fsm.act("READ",
            bus.stb.eq(1),
            bus.cyc.eq(1),
            bus.we.eq(0),
            bus.sel.eq(0xf),
            bus.adr.eq(req.addr[2:] + index),
            If(bus.ack | bus.err,
                NextValue(rdata, Mux(bus.ack, bus.dat_r, 0)),
                NextState("READ-DATA")
            )
        )
        sys_fsm.act("READ-DATA",
            rdata_cdc.sink.valid.eq(1),
            rdata_cdc.sink.data.eq(rdata),
            rdata_cdc.sink.last.eq(index == (req.len - 1)),
            If(rdata_cdc.sink.ready,
                NextValue(index, index + 1),
                If(index == (req.len - 1),
                    req.ready.eq(1),
                    NextState("IDLE")
                ).Else(
                    NextState("READ")
                )
            )
        )

# USB3 Device (Gowin USB 3.0 PHY IP + Kenta Ida's stack) -------------------------------------------

class USB3KIDADevice(LiteXModule):
    """USB3 Device (EP0 Wishbone bridge, EP1 Bulk IN) on Gowin's USB 3.0 PHY IP and Kenta Ida's stack.

    crg: the SoC CRG (OSCA, sys PLL with the usb_ref output: CRG(with_usb_ref=True)).
    sink: capture data (data_width-bit words, first byte on data[0:8], `last`: end of the capture, short
    packet or ZLP). flush: capture restart (sys, pulse): the data not sent yet is dropped.
    """
    def __init__(self, platform, crg, data_width=64,
        vid          = USB3_VID,
        pid          = USB3_PID,
        manufacturer = "Enjoy-Digital",
        product      = "SLogic16U3 LiteX",
        serial       = "0001"):
        assert data_width == 64
        self.platform = platform
        self.sink  = sink = stream.Endpoint([("data", data_width)])
        self.flush = Signal()

        # Status (sys).
        self.ltssm_state = Signal(5)
        self.u0          = Signal()
        self.configured  = Signal()

        # # #

        self.cd_usb = ClockDomain()
        self.descriptor_rom = usb3_kida_descriptor_rom(vid, pid, manufacturer, product, serial)

        # EP1 Bulk IN / EP0 bridge -----------------------------------------------------------------
        self.stream = stream_ = USB3KIDAStream(data_width=data_width)
        self.bridge = bridge  = USB3KIDAEP0Bridge()
        self.bus    = bridge.bus
        self.comb += [
            sink.connect(stream_.sink),
            stream_.flush.eq(self.flush),
        ]

        # Stack ------------------------------------------------------------------------------------
        prst        = Signal()
        ltssm_state = Signal(5)
        u0          = Signal()
        configured  = Signal()
        self.specials += Instance("usb3_kida_top", name=KIDA_INSTANCE,
            p_VENDOR_ID   = vid,
            p_PRODUCT_ID  = pid,
            i_osc         = crg.osc,
            i_ref_clk     = ClockSignal("usb_ref"),
            i_ref_lock    = crg.sys_pll.locked,
            o_pclk        = self.cd_usb.clk,
            o_prst        = prst,
            o_ltssm_state = ltssm_state,
            o_in_u0       = u0,
            o_configured  = configured,
            i_txw_valid   = stream_.txw_valid,
            i_txw_data    = stream_.txw_data,
            i_txw_last    = stream_.txw_last,
            o_txw_ready   = stream_.txw_ready,
            i_in_flush    = stream_.in_flush,
            o_xb_req      = bridge.xb_req,
            o_xb_we       = bridge.xb_we,
            o_xb_addr     = bridge.xb_addr,
            o_xb_len      = bridge.xb_len,
            i_xb_rden     = bridge.xb_rden,
            i_xb_raddr    = bridge.xb_raddr,
            o_xb_rdata    = bridge.xb_rdata,
            i_xb_wr       = bridge.xb_wr,
            i_xb_waddr    = bridge.xb_waddr,
            i_xb_wdata    = bridge.xb_wdata,
            i_xb_done     = bridge.xb_done,
        )
        self.comb += self.cd_usb.rst.eq(prst)
        self.specials += [
            MultiReg(ltssm_state, self.ltssm_state),
            MultiReg(u0,          self.u0),
            MultiReg(configured,  self.configured),
        ]

    def add_sources(self, build_dir):
        """Generate the Gowin IP (once, see gowin_usb3_phy_ip) and the descriptor ROM (in
        build_dir/gateware/usb3_kida), add the sources and the SerDes registers (set_csr). Called at
        build time (the Gowin EDA is needed)."""
        platform  = self.platform
        toolchain = platform.toolchain
        gen_dir   = os.path.join(build_dir, "gateware", "usb3_kida")
        os.makedirs(gen_dir, exist_ok=True)
        for f in gowin_usb3_phy_ip():
            platform.add_source(f)
        rom = os.path.join(gen_dir, "usb3_descriptor_rom.sv")
        open(rom, "w").write(self.descriptor_rom)
        for name in KIDA_SV:
            platform.add_source(rom if name == "usb3_descriptor_rom" else
                os.path.join(KIDA_DIR, "sv", f"{name}.sv"))
        platform.add_source(os.path.join(KIDA_DIR, "usb3_kida_top.v"))
        csr = os.path.abspath(os.path.join(KIDA_DIR, "board", "serdes.csr")).replace("\\", "/")
        toolchain.additional_tcl_commands += [f"set_csr {csr}"]
        toolchain.options["verilog_std"]    = "sysv2017"
        toolchain.options["serdesRetiming"] = 1

class USB3KIDAPHYStatus(LiteXModule):
    """PHY status CSR, as the USB3-PIPE build's usb3_phy status (same CSR and fields for the host): LTSSM
    state (Kenta Ida's LTSSM encoding), U0, ready (device configured)."""
    def __init__(self, usb3):
        from litex.soc.interconnect.csr import CSRStatus, CSRField
        self.u0     = usb3.u0
        self.status = CSRStatus(fields=[
            CSRField("ltssm_state", size=5, offset=0),
            CSRField("u0",          size=1, offset=8),
            CSRField("ready",       size=1, offset=9),
        ])
        self.comb += [
            self.status.fields.ltssm_state.eq(usb3.ltssm_state),
            self.status.fields.u0.eq(usb3.u0),
            self.status.fields.ready.eq(usb3.configured),
        ]

def add_usb3_kida_timing(platform, usb3, crg, sys_clk):
    """Timing constraints (as slogic16u3-trace's usb3d.sdc): the PIPE clock, the PHY IP internal clocks
    (PCS RX clock, UPAR arbiter DRP clock) and the PHY IP ref_clk asynchronous to each other; the CDCs
    (sys <-> usb, OSCA -> usb_ref PHY reset synchronizer) as false paths."""
    platform.add_period_constraint(usb3.cd_usb.clk, 8.0)
    platform.add_false_path_constraints(sys_clk, usb3.cd_usb.clk)
    platform.add_false_path_constraints(crg.osc, crg.cd_usb_ref.clk)
    toolchain = platform.toolchain
    build_timing_constraints = toolchain.build_timing_constraints
    def _build_timing_constraints(vns):
        r = build_timing_constraints(vns)
        u = KIDA_INSTANCE
        lines = [
            f"create_clock -name usb3_rx_clk -period 8 -waveform {{0 4}} [get_nets {{{u}/u_serdes/q0_lane0_fabric_rx_clk}}]",
            f"create_clock -name usb3_drp_clk -period 10 -waveform {{0 5}} "
            f"[get_nets {{{u}/u_serdes/upar_arbiter_wrap_SerDes_Top_inst_drp_clk_o[0]}}]",
            "set_clock_groups -asynchronous"
            f" -group [get_clocks {{{vns.get_name(usb3.cd_usb.clk)}}}]"
            " -group [get_clocks {usb3_rx_clk}]"
            " -group [get_clocks {usb3_drp_clk}]"
            f" -group [get_clocks {{{vns.get_name(crg.cd_usb_ref.clk)}}}]",
        ]
        with open(f"{toolchain._build_name}.sdc", "a") as f:
            f.write("\n" + "\n".join(lines) + "\n")
        return r
    toolchain.build_timing_constraints = _build_timing_constraints
