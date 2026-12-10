// SPDX-License-Identifier: BSD-3-Clause
//
// This file is part of SLogic16U3. Adapted from slogic16u3-trace rtl/usb3d.v
// (Copyright (c) 2026, slogic16u3-trace contributors; BSD-3-Clause, see LICENSE-BSD-3-slogic16u3-trace).
//
// usb3_kida_top: Gowin's USB 3.0 PHY IP (SerDes_Top: GTR12 Q0 lane 0, QPLL0, 125MHz REFCLK0, 32-bit PIPE at
// 125MHz) with Kenta Ida's SuperSpeed stack (sv/: Usb3Top LTSSM/link, Usb3Device protocol/device layers),
// wired as in radiolok's slogic16u3-trace usb3d.v (itself following ciniml's reference top, BSL-1.0), for
// the LiteX SoC (gateware/usb3_kida.py): PHY resets, pclk domain reset, EP1 IN word stream, EP0 SoC bus
// bridge ports and status. Everything here runs on pclk except the PHY reset sequence.

module usb3_kida_top #(
    parameter [15:0] VENDOR_ID  = 16'h1d50,
    parameter [15:0] PRODUCT_ID = 16'h605a
) (
    input  wire        osc,         // OSCA (~51.8MHz): power-up delay
    input  wire        ref_clk,     // 125MHz: the PHY IP's ref_clk (resets, register port)
    input  wire        ref_lock,    // ref_clk PLL locked
    output wire        pclk,        // PIPE clock (125MHz)
    output wire        prst,        // pclk domain reset

    // Status (pclk).
    output wire [4:0]  ltssm_state,
    output wire        in_u0,
    output wire        configured,

    // EP1 IN word stream (pclk): byte 0 in [7:0], last: end of the capture (short packet / ZLP).
    input  wire        txw_valid,
    input  wire [31:0] txw_data,
    input  wire        txw_last,
    output wire        txw_ready,
    input  wire        in_flush,    // pulse: drop the EP1 IN data not sent yet (capture restart)

    // EP0 SoC bus bridge (pclk), see Usb3Device o_xb_*/i_xb_*.
    output wire        xb_req,
    output wire        xb_we,
    output wire [31:0] xb_addr,
    output wire [7:0]  xb_len,
    input  wire        xb_rden,
    input  wire [6:0]  xb_raddr,
    output wire [31:0] xb_rdata,
    input  wire        xb_wr,
    input  wire [6:0]  xb_waddr,
    input  wire [31:0] xb_wdata,
    input  wire        xb_done
);

    // ---------------------------------------------------------------- PHY reset (as in the reference)
    // ~20ms after power-up (2^20 OSCA cycles) and ref_clk locked, then 2^16 ref_clk cycles.
    reg [20:0] seq = 21'd0;
    always @(posedge osc) if (!seq[20]) seq <= seq + 21'd1;
    reg [2:0]  start_s     = 3'd0;
    reg [16:0] phy_rst_cnt = 17'd0;
    wire phy_resetn = phy_rst_cnt[16];
    always @(posedge ref_clk) begin
        start_s <= {start_s[1:0], seq[20] & ref_lock};
        if (!start_s[2])     phy_rst_cnt <= 17'd0;
        else if (!phy_resetn) phy_rst_cnt <= phy_rst_cnt + 17'd1;
    end

    // ---------------------------------------------------------------- PHY
    wire [31:0] rx_data, tx_data;
    wire [3:0]  rx_k, tx_k;
    wire        rx_valid, rx_elecidle, phy_status, power_present;
    wire [2:0]  rx_status;
    wire [1:0]  power_down;
    wire        tx_elecidle, tx_detectrx, rx_polarity, rx_termination;
    SerDes_Top u_serdes (
        .USB3_0_PHY_Top_pclk(pclk),
        .USB3_0_PHY_Top_PipeRxData(rx_data),
        .USB3_0_PHY_Top_PipeRxDataK(rx_k),
        .USB3_0_PHY_Top_PipeRxDataValid(rx_valid),
        .USB3_0_PHY_Top_RxElecIdle(rx_elecidle),
        .USB3_0_PHY_Top_RxStatus(rx_status),
        .USB3_0_PHY_Top_PhyStatus(phy_status),
        .USB3_0_PHY_Top_PowerPresent(power_present),
        .USB3_0_PHY_Top_ref_clk(ref_clk),
        .USB3_0_PHY_Top_phy_resetn(phy_resetn),
        .USB3_0_PHY_Top_PipeTxData(tx_data),
        .USB3_0_PHY_Top_PipeTxDataK(tx_k),
        .USB3_0_PHY_Top_TxDetectRx_loopback(tx_detectrx),
        .USB3_0_PHY_Top_TxElecIdle(tx_elecidle),
        .USB3_0_PHY_Top_RxPolarity(rx_polarity),
        .USB3_0_PHY_Top_RxEqTraining(1'b0),
        .USB3_0_PHY_Top_RxTermination(rx_termination),
        .USB3_0_PHY_Top_TxOnesZeros(1'b0),
        .USB3_0_PHY_Top_PowerDown(power_down),
        .USB3_0_PHY_Top_ElasticityBufferMode(1'b0));

    // pclk domain reset: 2^12 pclk cycles after the PHY reset.
    reg [2:0]  prn_s    = 3'd0;
    reg [12:0] prst_cnt = 13'd0;
    always @(posedge pclk) begin
        prn_s <= {prn_s[1:0], phy_resetn};
        if (!prn_s[2])         prst_cnt <= 13'd0;
        else if (!prst_cnt[12]) prst_cnt <= prst_cnt + 13'd1;
    end
    assign prst = !prst_cnt[12];

    // ---------------------------------------------------------------- link + protocol
    wire        rx_hp_valid;
    wire [95:0] rx_hp_hdr;
    wire        dpp_start, dpp_valid, dpp_end, dpp_err;
    wire [31:0] dpp_data;
    wire [3:0]  dpp_be;
    wire        tx_hp_valid, tx_dpp, tx_hp_ready, tx_hp_idle;
    wire [95:0] tx_hp_hdr;
    wire [10:0] tx_dpp_len;
    wire [12:0] tx_dpp_base;
    wire        dpp_rd;
    wire [12:0] dpp_addr;
    wire [31:0] dpp_rdata;
    wire        u0_entry, hot_reset, warm_reset, link_configured;

    Usb3Top u_usb3 (.i_clk(pclk), .i_rst(prst),
        .i_rx_data(rx_data), .i_rx_k(rx_k), .i_rx_valid(rx_valid), .i_rx_status(rx_status),
        .i_rx_elecidle(rx_elecidle), .i_phy_status(phy_status), .i_power_present(1'b1),
        .o_tx_data(tx_data), .o_tx_k(tx_k), .o_tx_elecidle(tx_elecidle), .o_tx_detectrx(tx_detectrx),
        .o_power_down(power_down), .o_rx_polarity(rx_polarity), .o_rx_termination(rx_termination),
        .o_rx_hp_valid(rx_hp_valid), .o_rx_hp_hdr(rx_hp_hdr),
        .o_dpp_start(dpp_start), .o_dpp_valid(dpp_valid), .o_dpp_data(dpp_data), .o_dpp_be(dpp_be),
        .o_dpp_end(dpp_end), .o_dpp_err(dpp_err),
        .i_tx_hp_valid(tx_hp_valid), .i_tx_hp_hdr(tx_hp_hdr), .i_tx_dpp(tx_dpp), .i_tx_dpp_len(tx_dpp_len),
        .i_tx_dpp_base(tx_dpp_base), .o_tx_hp_ready(tx_hp_ready), .o_tx_hp_idle(tx_hp_idle),
        .o_dpp_rd(dpp_rd), .o_dpp_addr(dpp_addr), .i_dpp_data(dpp_rdata),
        .o_ltssm_state(ltssm_state), .o_in_u0(in_u0), .o_u0_entry(u0_entry), .o_hot_reset(hot_reset),
        .o_warm_reset(warm_reset), .o_configured(link_configured));

    wire        dev_reset, dbg_event, dbg_strobe;
    wire [63:0] dbg_state;
    wire [6:0]  dev_address;
    wire [15:0] vendor_reg;
    wire        reg_wr;
    wire [7:0]  reg_addr;
    wire [15:0] reg_wdata;
    wire        ep_rx_valid, ep_tx_ready;
    wire [7:0]  ep_rx_data;

    Usb3Device #(.VENDOR_ID(VENDOR_ID), .PRODUCT_ID(PRODUCT_ID), .STREAM_FLUSH_US(0)) u_dev (
        .i_clk(pclk), .i_rst(prst),
        .i_in_u0(in_u0), .i_hot_reset(hot_reset), .i_warm_reset(warm_reset),
        .i_rx_hp_valid(rx_hp_valid), .i_rx_hp_hdr(rx_hp_hdr),
        .i_dpp_start(dpp_start), .i_dpp_valid(dpp_valid), .i_dpp_data(dpp_data), .i_dpp_be(dpp_be),
        .i_dpp_end(dpp_end), .i_dpp_err(dpp_err),
        .o_tx_hp_valid(tx_hp_valid), .o_tx_hp_hdr(tx_hp_hdr), .o_tx_dpp(tx_dpp), .o_tx_dpp_len(tx_dpp_len),
        .o_tx_dpp_base(tx_dpp_base), .i_tx_hp_ready(tx_hp_ready), .i_dpp_rd(dpp_rd), .i_dpp_addr(dpp_addr),
        .o_dpp_data(dpp_rdata),
        .o_configured(configured), .o_address(dev_address), .o_reset(dev_reset), .o_dbg_event(dbg_event),
        .o_dbg_strobe(dbg_strobe), .o_dbg_state(dbg_state),
        .o_vendor_reg(vendor_reg), .i_vendor_status({8'h55, 3'b0, ltssm_state, 7'b0, link_configured, 8'h03}),
        .o_reg_wr(reg_wr), .o_reg_addr(reg_addr), .o_reg_wdata(reg_wdata), .i_reg_rdata(32'h534c4f47),
        // EP1 OUT unused (not in the descriptors), the byte-wide EP1 IN input unused.
        .o_rx_valid(ep_rx_valid), .o_rx_data(ep_rx_data), .i_rx_ready(1'b1),
        .i_tx_valid(1'b0), .i_tx_data(8'd0), .o_tx_ready(ep_tx_ready),
        .i_txw_valid(txw_valid), .i_txw_data(txw_data), .o_txw_ready(txw_ready),
        .i_txw_last(txw_last), .i_in_flush(in_flush),
        .o_xb_req(xb_req), .o_xb_we(xb_we), .o_xb_addr(xb_addr), .o_xb_len(xb_len),
        .i_xb_rden(xb_rden), .i_xb_raddr(xb_raddr), .o_xb_rdata(xb_rdata),
        .i_xb_wr(xb_wr), .i_xb_waddr(xb_waddr), .i_xb_wdata(xb_wdata), .i_xb_done(xb_done));

endmodule
