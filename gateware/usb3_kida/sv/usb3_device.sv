// SPDX-License-Identifier: BSL-1.0
// Copyright Kenta Ida 2026.
// Distributed under the Boost Software License, Version 1.0.
//    (See accompanying file LICENSE_1_0.txt or copy at
//          https://www.boost.org/LICENSE_1_0.txt)
/**
 * @file usb3_device.veryl
 * @brief Protocol and device layers of the SuperSpeed sample device
 *        (USB 3.2 ch. 8 / 9) on top of Usb3Top.
 *
 * Endpoints: EP0 control (512 bytes), EP1 OUT bulk (1024 bytes, bMaxBurst 0,
 * one data packet outstanding), EP1 IN bulk (1024 bytes, bMaxBurst
 * IN_BUFS - 1: a ring of IN_BUFS packet buffers; data packets go out back to
 * back up to the NumP the host's ACK allows, are kept until acknowledged and
 * resent from the requested SeqNum on a retry). EP1 is exposed as a byte
 * stream with the same ports as the USB 2.0 UsbDevice (EP1_STREAM): bytes
 * written to i_tx_* are packed into 1024-byte packets and sent when the
 * host asks; a partial packet (or a ZLP after a full one) is sent after
 * STREAM_FLUSH_US of idle. Bytes received on EP1 OUT come out of o_rx_*.
 * i_txw_* is a second, 32-bit entry to the same EP1 IN stream (4 bytes per
 * clock, byte 0 in [7:0]; accepted only at a word boundary of the packet
 * being filled): use one of the two at a time (the byte port wins a clash).
 *
 * Standard requests: GET_STATUS, CLEAR/SET_FEATURE (endpoint halt, U1/U2
 * enable accepted and ignored), SET_ADDRESS, GET_DESCRIPTOR (device,
 * configuration, string, BOS), GET/SET_CONFIGURATION, GET/SET_INTERFACE,
 * SET_SEL, SET_ISOCH_DELAY; vendor 0x01 IN (i_vendor_status), 0x02 OUT
 * (o_vendor_reg = wValue), 0x03 OUT (register write: o_reg_wr with
 * o_reg_addr = wIndex, o_reg_wdata = wValue), 0x04 IN (register read: 4
 * bytes of i_reg_rdata for o_reg_addr = wIndex), MS_VENDOR_CODE IN wIndex 7
 * (MS OS 2.0 set).
 *
 * Data for outgoing DPPs is read by the framer through o_dpp_rd/addr:
 * words 0x000..0x7FF come from the EP1 IN packet buffers, 0xC00 from the
 * small control response register, 0x800.. from the descriptor ROM.
 *
 * slogic: changes for the SLogic16U3 LiteX gateware (marked slogic:):
 * - SoC bus bridge on EP0 (o_xb_* / i_xb_*): LiteX CommUSB vendor requests,
 *   0xC3 read / 0x43 write, bRequest 0, {wIndex, wValue} byte address,
 *   wLength 4..512 (multiple of 4). Their data stage goes through the xb_ram
 *   buffer (framer words 0x1C00..0x1C7F). A read is requested at its SETUP and
 *   its data packet sent once i_xb_done says the buffer is filled (the host's
 *   request waits, as with USB3-PIPE's EP0); a write is requested once its
 *   data packet is in xb_ram (posted: the bridge executes requests in order).
 * - EP1 IN: i_txw_last closes the packet with that word (short packet, or a
 *   ZLP after a full one); STREAM_FLUSH_US = 0 never closes one on idle.
 *   i_in_flush and CLEAR_FEATURE(ENDPOINT_HALT) on EP1 IN drop the data not
 *   sent yet (capture restart).
 */
module Usb3Device
    import usb3_pkg::*;
    import usb3_desc_pkg::*;
#(
    parameter int unsigned          CLK_PER_US      = 125     ,
    parameter logic        [16-1:0] VENDOR_ID       = 16'h1209,
    parameter logic        [16-1:0] PRODUCT_ID      = 16'h0001,
    parameter int unsigned          STREAM_FLUSH_US = 1000
) (
    input var logic i_clk,
    input var logic i_rst,

    // ---- link (Usb3Top) ----
    input  var logic          i_in_u0      ,
    input  var logic          i_hot_reset  ,
    input  var logic          i_warm_reset ,
    input  var logic          i_rx_hp_valid,
    input  var logic [96-1:0] i_rx_hp_hdr  ,
    input  var logic          i_dpp_start  ,
    input  var logic          i_dpp_valid  ,
    input  var logic [32-1:0] i_dpp_data   ,
    input  var logic [4-1:0]  i_dpp_be     ,
    input  var logic          i_dpp_end    ,
    input  var logic          i_dpp_err    ,
    output var logic          o_tx_hp_valid,
    output var logic [96-1:0] o_tx_hp_hdr  ,
    output var logic          o_tx_dpp     ,
    output var logic [11-1:0] o_tx_dpp_len ,
    output var logic [13-1:0] o_tx_dpp_base,
    input  var logic          i_tx_hp_ready,
    input  var logic          i_dpp_rd     ,
    input  var logic [13-1:0] i_dpp_addr   ,
    output var logic [32-1:0] o_dpp_data   ,

    // ---- status ----
    output var logic          o_configured,
    output var logic [7-1:0]  o_address   ,
    output var logic          o_reset     , // pulse: Hot/Warm Reset
    output var logic          o_dbg_event , // pulse (debug): an EP1 IN ACK ignored or with Retry, or a response lost
    output var logic          o_dbg_strobe, // pulse (debug): an EP1 IN ACK handled (1 clock later) or a data packet issued
    output var logic [64-1:0] o_dbg_state , // (debug) {flags, in_ready, in_ack, in_nsent, in_limit, seq_in} after it

    // ---- vendor request scratch ----
    output var logic [16-1:0] o_vendor_reg   ,
    input  var logic [32-1:0] i_vendor_status,
    // ---- vendor register port (requests 0x03 / 0x04) ----
    output var logic          o_reg_wr   , // pulse
    output var logic [8-1:0]  o_reg_addr , // wIndex of the request (valid with o_reg_wr; i_reg_rdata is read for it)
    output var logic [16-1:0] o_reg_wdata, // wValue
    input  var logic [32-1:0] i_reg_rdata, // combinational from o_reg_addr

    // ---- EP1 byte streams ----
    output var logic         o_rx_valid,
    output var logic [8-1:0] o_rx_data ,
    input  var logic         i_rx_ready,
    input  var logic         i_tx_valid,
    input  var logic [8-1:0] i_tx_data ,
    output var logic         o_tx_ready,
    // ---- EP1 IN word stream (4 bytes per clock) ----
    input  var logic          i_txw_valid,
    input  var logic [32-1:0] i_txw_data ,
    output var logic          o_txw_ready,
    input  var logic          i_txw_last , // slogic: with i_txw_valid: last word, the packet closes (short / ZLP)
    input  var logic          i_in_flush , // slogic: drop the EP1 IN data not sent yet (pulse)

    // ---- slogic: SoC bus bridge on EP0 ----
    output var logic          o_xb_req  , // pulse: read (at its SETUP) or write (data in xb_ram)
    output var logic          o_xb_we   , // 1: write
    output var logic [32-1:0] o_xb_addr , // byte address ({wIndex, wValue})
    output var logic [8-1:0]  o_xb_len  , // words (1..128)
    input  var logic          i_xb_rden , // write data: xb_ram read (o_xb_rdata the next clock)
    input  var logic [7-1:0]  i_xb_raddr,
    output var logic [32-1:0] o_xb_rdata,
    input  var logic          i_xb_wr   , // read data: xb_ram write port
    input  var logic [7-1:0]  i_xb_waddr,
    input  var logic [32-1:0] i_xb_wdata,
    input  var logic          i_xb_done  // pulse: a read's data is in xb_ram
);



    localparam int unsigned IN_BUFS    = 16; // EP1 IN packet buffers (1024 bytes each; bMaxBurst = IN_BUFS - 1 in the ROM)
    localparam int unsigned SMALL_ADDR = 13'h1800;
    localparam int unsigned XB_ADDR    = 13'h1C00; // slogic: SoC bus bridge buffer
    // framer read address map (words): EP1 IN buffers 0x0000-0x0FFF, ROM 0x1000 (ROM_BASE), small_r 0x1800,
    // xb_ram 0x1C00-0x1C7F

    // ---------------------------------------------------------------- memories
    logic [32-1:0] in_ram   [IN_BUFS * 256]; // EP1 IN packet buffers
    logic [32-1:0] out_ram  [256]          ; // EP1 OUT packet buffer
    logic [32-1:0] rom_q                   ;
    logic [8-1:0]  rom_addr                ;

    Usb3DescriptorRom #(
        .VENDOR_ID  (VENDOR_ID ),
        .PRODUCT_ID (PRODUCT_ID)
    ) u_rom (
        .i_addr (rom_addr),
        .o_data (rom_q   )
    );
    always_comb rom_addr = i_dpp_addr[7:0];

    logic [32-1:0] small_r;
    logic [32-1:0] dpp_q  ;
    // slogic: SoC bus bridge buffer (one write port: a write's data packet or a read's data from the
    // bridge; one registered read port: the framer, or the bridge reading a write's data)
    logic [32-1:0] xb_ram [128];
    logic [32-1:0] xb_q        ;
    logic          xb_rd       ; // the framer read xb_ram: its data is xb_q
    always_ff @ (posedge i_clk) begin
        if (i_dpp_rd) begin
            if (i_dpp_addr[12:11] == 2'b11) begin
                dpp_q <= small_r;
            end else if (i_dpp_addr[12]) begin
                dpp_q <= rom_q;
            end else begin
                dpp_q <= in_ram[i_dpp_addr[11:0]];
            end
        end
    end
    always_ff @ (posedge i_clk) begin
        if (i_dpp_rd) begin
            xb_rd <= i_dpp_addr[12:10] == 3'b111;
        end
        if (i_dpp_rd && i_dpp_addr[12:10] == 3'b111) begin
            xb_q <= xb_ram[i_dpp_addr[6:0]];
        end else if (i_xb_rden) begin
            xb_q <= xb_ram[i_xb_raddr];
        end
    end
    always_comb o_dpp_data = ((xb_rd) ? ( xb_q ) : ( dpp_q ));
    always_comb o_xb_rdata = xb_q;

    // ---------------------------------------------------------------- device state
    logic          configured;
    logic [7-1:0]  dev_addr  ;
    logic [7-1:0]  addr_pend ;
    logic          addr_apply;
    logic          halt_in   ;
    logic          halt_out  ;
    logic [16-1:0] vendor_reg;
    logic          reset_evt ;
    logic [5-1:0]  seq_in    ; // EP1 IN next sequence number
    logic [5-1:0]  seq_out   ; // EP1 OUT expected sequence number

    always_comb o_configured = configured;
    always_comb o_address    = dev_addr;
    always_comb o_vendor_reg = vendor_reg;
    logic reg_wr      ;
    always_comb o_reg_wr     = reg_wr;
    always_comb o_reset      = reset_evt;

    // ---------------------------------------------------------------- input pipeline stage
    // The link's header and the parser's DPP stream are registered here so
    // that the request decode starts from local registers (timing).
    logic          q_hp_valid ;
    logic [96-1:0] q_hp_hdr   ;
    logic          q_dpp_start;
    logic          q_dpp_valid;
    logic [32-1:0] q_dpp_data ;
    logic [4-1:0]  q_dpp_be   ;
    logic          q_dpp_end  ;
    logic          q_dpp_err  ;
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            q_hp_valid  <= 0;
            q_hp_hdr    <= 0;
            q_dpp_start <= 0;
            q_dpp_valid <= 0;
            q_dpp_data  <= 0;
            q_dpp_be    <= 0;
            q_dpp_end   <= 0;
            q_dpp_err   <= 0;
        end else begin
            q_hp_valid  <= i_rx_hp_valid;
            q_hp_hdr    <= i_rx_hp_hdr;
            q_dpp_start <= i_dpp_start;
            q_dpp_valid <= i_dpp_valid;
            q_dpp_data  <= i_dpp_data;
            q_dpp_be    <= i_dpp_be;
            q_dpp_end   <= i_dpp_end;
            q_dpp_err   <= i_dpp_err;
        end
    end

    // ---------------------------------------------------------------- received header decode (second register stage)
    logic          hp_valid;
    logic [5-1:0]  hp_type ;
    logic [4-1:0]  hp_sub  ;
    logic          hp_rty  ;
    logic          hp_dir  ;
    logic [4-1:0]  hp_ept  ;
    logic [5-1:0]  hp_nump ;
    logic [5-1:0]  hp_seq  ; // TP sequence number
    logic [5-1:0]  hp_acked; // hp_seq - seq_in
    logic [5-1:0]  dp_seq  ; // DP sequence number
    logic          dp_setup;
    logic [16-1:0] dp_len  ;
    logic          hp_mine ;
    logic          d_start ;
    logic          d_valid ;
    logic [32-1:0] d_data  ;
    logic [4-1:0]  d_be    ;
    logic          d_end   ;
    logic          d_err   ;
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            hp_valid <= 0;
            hp_type  <= 0;
            hp_sub   <= 0;
            hp_rty   <= 0;
            hp_dir   <= 0;
            hp_ept   <= 0;
            hp_nump  <= 0;
            hp_seq   <= 0;
            hp_acked <= 0;
            dp_seq   <= 0;
            dp_setup <= 0;
            dp_len   <= 0;
            hp_mine  <= 0;
            d_start  <= 0;
            d_valid  <= 0;
            d_data   <= 0;
            d_be     <= 0;
            d_end    <= 0;
            d_err    <= 0;
        end else begin
            hp_valid <= q_hp_valid;
            hp_type  <= q_hp_hdr[4:0];
            hp_sub   <= q_hp_hdr[35:32];
            hp_rty   <= q_hp_hdr[38];
            hp_dir   <= q_hp_hdr[39];
            hp_ept   <= q_hp_hdr[43:40];
            hp_nump  <= q_hp_hdr[52:48];
            hp_seq   <= q_hp_hdr[57:53];
            // packets an EP1 IN ACK acknowledges, precomputed here (off the ACK handling path;
            // headers are >= 5 clocks apart, so seq_in cannot change in between)
            hp_acked <= q_hp_hdr[57:53] - seq_in;
            dp_seq   <= q_hp_hdr[36:32];
            dp_setup <= q_hp_hdr[47];
            dp_len   <= q_hp_hdr[63:48];
            hp_mine  <= q_hp_hdr[31:25] == dev_addr;
            d_start  <= q_dpp_start;
            d_valid  <= q_dpp_valid;
            d_data   <= q_dpp_data;
            d_be     <= q_dpp_be;
            d_end    <= q_dpp_end;
            d_err    <= q_dpp_err;
        end
    end

    // ---------------------------------------------------------------- header builders
    // addr: the device address the packet is sent from, latched with the request (tx_addr): the ACK
    // that completes a SET_ADDRESS status stage still goes out from the old address (9.4.6), while
    // dev_addr already holds the new one
    function automatic logic [96-1:0] tp_hdr(
        input var logic [7-1:0] addr,
        input var logic [4-1:0] sub ,
        input var logic         dir ,
        input var logic [4-1:0] ept ,
        input var logic [5-1:0] nump,
        input var logic [5-1:0] seq ,
        input var logic         rty 
    ) ;
        return {32'h0, 6'h0, seq, nump, 4'h0, ept, dir, rty, 2'b00, sub, addr, 20'h0, PKT_TP};
    endfunction
    function automatic logic [96-1:0] dp_hdr(
        input var logic [7-1:0]  addr,
        input var logic [4-1:0]  ept ,
        input var logic [5-1:0]  seq ,
        input var logic [16-1:0] len ,
        input var logic          eob 
    ) ;
        return {32'h0, len, 4'h0, ept, 1'b1, eob, 1'b0, seq, addr, 20'h0, PKT_DP};
    endfunction
    localparam logic [4-1:0] SUB_ACK       = 4'b0001;
    localparam logic [4-1:0] SUB_NRDY      = 4'b0010;
    localparam logic [4-1:0] SUB_ERDY      = 4'b0011;
    localparam logic [4-1:0] SUB_STATUS    = 4'b0100;
    localparam logic [4-1:0] SUB_STALL     = 4'b0101;
    localparam logic [4-1:0] SUB_PING      = 4'b0111;
    localparam logic [4-1:0] SUB_PING_RESP = 4'b1000;

    // ---------------------------------------------------------------- transmit request queue (one at a time)
    logic          tx_valid         ;
    logic [70-1:0] rq            [2]; // responses waiting for the link slot (see the hand-off at the end)
    logic [2-1:0]  rq_n             ;
    logic          dbg_ev           ;
    logic [5-1:0]  dbg_nseq         ; // (debug) SeqNum the next new EP1 IN data packet should carry
    always_comb o_dbg_event   = dbg_ev;
    logic dbg_stb      ;
    always_comb o_dbg_strobe  = dbg_stb;
    logic          tx_is_dp     ;
    logic [4-1:0]  tx_sub       ;
    logic          tx_dir       ;
    logic [4-1:0]  tx_ept       ;
    logic [5-1:0]  tx_nump      ;
    logic [5-1:0]  tx_seq       ;
    logic          tx_rty       ;
    logic [7-1:0]  tx_addr      ;
    logic          tx_eob       ;
    logic [16-1:0] tx_dlen      ;
    logic          tx_dpp       ;
    logic [11-1:0] tx_len       ;
    logic [13-1:0] tx_base      ;
    always_comb o_tx_hp_valid = tx_valid;
    always_comb o_tx_hp_hdr   = ((tx_is_dp) ? (
        dp_hdr(tx_addr, tx_ept, tx_seq, tx_dlen, tx_eob)
    ) : (
        tp_hdr(tx_addr, tx_sub, tx_dir, tx_ept, tx_nump, tx_seq, tx_rty)
    ));
    always_comb o_tx_dpp      = tx_dpp;
    always_comb o_tx_dpp_len  = tx_len;
    always_comb o_tx_dpp_base = tx_base;
    logic tx_take      ;
    always_comb tx_take       = tx_valid && i_tx_hp_ready;

    // ---------------------------------------------------------------- control transfer state
    typedef enum logic [3-1:0] {
        Ctrl_Idle,
        Ctrl_DataIn, // we send DPs on ACK
        Ctrl_DataOut, // host sends DPs
        Ctrl_Status, // waiting for STATUS TP
        Ctrl_Stall
    } Ctrl;
    Ctrl           ctrl         ;
    logic [13-1:0] ctrl_base    ;
    logic [11-1:0] ctrl_remain  ; // bytes still to send
    logic          ctrl_zlp     ; // a zero-length DP terminates the transfer
    logic [5-1:0]  ctrl_seq     ;
    logic [5-1:0]  ep0_rx_seq   ; // EP0: next expected OUT data packet sequence number (SETUP 0 -> 1, + data stage)
    logic          ctrl_sending ; // a DP was handed to the link, waiting for its ACK
    logic [11-1:0] ctrl_last_len;
    logic [64-1:0] setup_buf    ;
    logic          setup_pend   ; // SETUP DPP complete, to be processed
    logic          setup_go     ; // decode registered, act now
    logic [13-1:0] r_desc_addr  ;
    logic          r_desc_ok    ;
    logic [11-1:0] r_len_desc   ;
    logic          r_zlp_desc   ;
    logic [11-1:0] r_len1       ;
    logic [11-1:0] r_len2       ;
    logic [11-1:0] r_len4       ;
    logic [11-1:0] r_len_msos   ;
    logic [2-1:0]  dpp_target   ; // 0 none, 1 setup, 2 EP1 OUT, 3 control OUT data (discarded, slogic: or xb_ram)
    logic [8-1:0]  dpp_widx     ;
    logic [11-1:0] dpp_len_q    ; // Data Length of the DP header being received
    logic          dpp_good     ;

    // slogic: SoC bus bridge requests
    logic          xb_out  ; // the control OUT data stage is a bridge write's data (into xb_ram)
    logic          xb_req  ;
    logic          xb_we   ;
    logic [32-1:0] xb_addr ;
    logic [8-1:0]  xb_len  ;
    logic [2-1:0]  xb_rpend; // reads requested, their data not in xb_ram yet
    logic          xb_hreq ; // the host asked for a read's data packet before xb_rpend == 0
    logic          xb_fire ; // the read's data packet was handed over last clock (EP0 state updated now)
    logic [11-1:0] xb_n    ; // the read's data packet length (registered: ctrl_remain is set at the SETUP)
    always_ff @ (posedge i_clk) begin
        xb_n <= ((ctrl_remain >= 512) ? ( 512 ) : ( ctrl_remain ));
    end
    always_comb o_xb_req  = xb_req;
    always_comb o_xb_we   = xb_we;
    always_comb o_xb_addr = xb_addr;
    always_comb o_xb_len  = xb_len;
    always_ff @ (posedge i_clk) begin
        if (d_valid && dpp_target == 3 && xb_out && dpp_widx < 128) begin
            xb_ram[dpp_widx[6:0]] <= d_data;
        end else if (i_xb_wr) begin
            xb_ram[i_xb_waddr] <= i_xb_wdata;
        end
    end

    // request fields
    logic [8-1:0]  bm_req     ;
    logic [8-1:0]  b_req      ;
    logic [16-1:0] w_value    ;
    logic [16-1:0] w_index    ;
    logic [16-1:0] w_length   ;
    always_comb bm_req      = setup_buf[7:0];
    always_comb b_req       = setup_buf[15:8];
    always_comb w_value     = setup_buf[31:16];
    always_comb w_index     = setup_buf[47:32];
    always_comb o_reg_addr  = w_index[7:0];
    always_comb o_reg_wdata = w_value;
    always_comb w_length    = setup_buf[63:48];

    logic [13-1:0] desc_addr;
    logic [11-1:0] desc_len ;
    logic          desc_ok  ;
    always_comb begin
        desc_addr = 0;
        desc_len  = 0;
        desc_ok   = 0;
        case (w_value[15:8])
            8'h01: begin
                desc_addr = DEV_ADDR;
                desc_len  = DEV_LEN;
                desc_ok   = 1;
            end
            8'h02: begin
                if (w_value[7:0] == 0) begin
                    desc_addr = CFG_ADDR;
                    desc_len  = CFG_LEN;
                    desc_ok   = 1;
                end
            end
            8'h03: begin
                case (w_value[7:0])
                    8'd0: begin
                        desc_addr = STR0_ADDR;
                        desc_len  = STR0_LEN;
                        desc_ok   = 1;
                    end
                    8'd1: begin
                        desc_addr = STR1_ADDR;
                        desc_len  = STR1_LEN;
                        desc_ok   = 1;
                    end
                    8'd2: begin
                        desc_addr = STR2_ADDR;
                        desc_len  = STR2_LEN;
                        desc_ok   = 1;
                    end
                    8'd3: begin
                        desc_addr = STR3_ADDR;
                        desc_len  = STR3_LEN;
                        desc_ok   = 1;
                    end
                    default: begin
                    end
                endcase
            end
            8'h0F: begin
                desc_addr = BOS_ADDR;
                desc_len  = BOS_LEN;
                desc_ok   = 1;
            end
            default: begin
            end
        endcase
    end
    function automatic logic [11-1:0] min_len(
        input var logic [11-1:0] a,
        input var logic [16-1:0] b
    ) ;
        return (({5'b0, a} < b) ? ( a ) : ( b[10:0] ));
    endfunction

    // ---------------------------------------------------------------- EP1 IN packet buffers
    logic [11-1:0]      in_wptr              ; // bytes in the buffer being filled (0..1024)
    logic [4-1:0]       in_fill              ; // buffer index being filled
    logic [32-1:0]      in_word              ; // byte accumulator
    logic [IN_BUFS-1:0] in_ready             ; // packet ready per buffer (until acknowledged)
    logic [11-1:0]      in_len      [IN_BUFS];
    logic [4-1:0]       in_ack               ; // oldest unacknowledged buffer (SeqNum seq_in)
    logic [5-1:0]       in_nsent             ; // buffers from in_ack on already sent, not acknowledged
    logic [4-1:0]       c_idx                ; // slogic: in_ack + in_nsent[3:0] (timing: kept, not added each clock)
    logic [5-1:0]       in_limit             ; // packets the host accepts from in_ack on (NumP of its last ACK)
    logic               in_stop              ; // a short packet / ZLP in flight: hold further packets until it is acknowledged
    logic [5-1:0]       in_acked             ; // packets a received EP1 IN ACK acknowledges (its SeqNum - seq_in)
    always_comb in_acked    = hp_acked;
    logic          in_flow    ; // NRDY answered: ERDY when a packet becomes ready
    logic          in_zlp_pend; // last closed packet was full: ZLP after idle
    logic [32-1:0] idle_cnt   ;
    logic          flush      ;
    logic          last_pend  ; // slogic: the stream's last word is in, its packet (or ZLP) not closed yet
    logic          tx_we      ;
    logic          tx_ww      ; // a word from i_txw_*
    logic          tx_any     ;
    always_comb tx_we       = i_tx_valid && o_tx_ready;
    always_comb o_txw_ready = o_tx_ready && in_wptr[1:0] == 0;
    always_comb tx_ww       = i_txw_valid && o_txw_ready && !i_tx_valid;
    always_comb tx_any      = tx_we || tx_ww;
    always_comb o_tx_ready  = configured && !in_ready[in_fill] && in_wptr != 1024;

    always_comb o_dbg_state = {26'b0, in_flow, in_stop, configured, in_ready, in_ack, in_nsent, in_limit, seq_in};

    logic in_close; // close the packet being filled
    always_comb in_close = in_wptr == 1024 || (flush && in_wptr != 0);

    // ---------------------------------------------------------------- EP1 OUT buffer
    logic [11-1:0] out_len ;
    logic [11-1:0] out_rptr;
    logic          out_full; // a packet is in the buffer
    logic          out_flow; // NRDY answered: ERDY when the buffer frees
    logic [32-1:0] out_q   ;
    logic          out_qv  ; // out_q holds the word at out_rptr[10:2]
    logic [9-1:0]  out_qidx;

    always_comb o_rx_valid = out_full && out_qv && out_qidx == out_rptr[10:2] && out_rptr < out_len;
    always_comb o_rx_data  = out_q[out_rptr[1:0] * 8+:8];

    // ---------------------------------------------------------------- main
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            configured    <= 0;
            dev_addr      <= 0;
            addr_pend     <= 0;
            addr_apply    <= 0;
            halt_in       <= 0;
            halt_out      <= 0;
            vendor_reg    <= 0;
            reg_wr        <= 0;
            reset_evt     <= 0;
            seq_in        <= 0;
            dbg_nseq      <= 0;
            seq_out       <= 0;
            tx_valid      <= 0;
            dbg_ev        <= 0;
            dbg_stb       <= 0;
            rq_n          <= 0;
            rq            <= '{0, 0};
            tx_is_dp      <= 0;
            tx_sub        <= 0;
            tx_dir        <= 0;
            tx_ept        <= 0;
            tx_nump       <= 0;
            tx_seq        <= 0;
            tx_rty        <= 0;
            tx_addr       <= 0;
            tx_eob        <= 0;
            tx_dlen       <= 0;
            tx_dpp        <= 0;
            tx_len        <= 0;
            tx_base       <= 0;
            ctrl          <= Ctrl_Idle;
            ctrl_base     <= 0;
            ctrl_remain   <= 0;
            ctrl_zlp      <= 0;
            ctrl_seq      <= 0;
            ep0_rx_seq    <= 0;
            ctrl_sending  <= 0;
            ctrl_last_len <= 0;
            setup_buf     <= 0;
            setup_pend    <= 0;
            setup_go      <= 0;
            r_desc_addr   <= 0;
            r_desc_ok     <= 0;
            r_len_desc    <= 0;
            r_zlp_desc    <= 0;
            r_len1        <= 0;
            r_len2        <= 0;
            r_len4        <= 0;
            r_len_msos    <= 0;
            dpp_target    <= 0;
            dpp_widx      <= 0;
            dpp_len_q     <= 0;
            dpp_good      <= 0;
            small_r       <= 0;
            in_wptr       <= 0;
            in_fill       <= 0;
            in_word       <= 0;
            in_ready      <= 0;
            in_ack        <= 0;
            c_idx         <= 0;
            in_flow       <= 0;
            in_nsent      <= 0;
            in_limit      <= 0;
            in_stop       <= 0;
            in_zlp_pend   <= 0;
            idle_cnt      <= 0;
            flush         <= 0;
            out_len       <= 0;
            out_rptr      <= 0;
            out_full      <= 0;
            out_flow      <= 0;
            out_q         <= 0;
            out_qv        <= 0;
            out_qidx      <= 0;
            last_pend     <= 0; // slogic
            xb_out        <= 0;
            xb_req        <= 0;
            xb_we         <= 0;
            xb_addr       <= 0;
            xb_len        <= 0;
            xb_rpend      <= 0;
            xb_hreq       <= 0;
            xb_fire       <= 0;
        end else begin
            logic          send     ; // request a transmission this clock
            logic          in_acknow; // an EP1 IN ACK is handled this clock (no data packet issued then)
            logic          s_is_dp  ;
            logic [4-1:0]  s_sub    ;
            logic          s_dir    ;
            logic [4-1:0]  s_ept    ;
            logic [5-1:0]  s_nump   ;
            logic [5-1:0]  s_seq    ;
            logic          s_rty    ;
            logic          s_eob    ;
            logic [16-1:0] s_dlen   ;
            logic          s_dpp    ;
            logic [11-1:0] s_len    ;
            logic [13-1:0] s_base   ;
            logic          xb_inc   ; // slogic: a read requested this clock
            logic [70-1:0] s_pack;
            logic          ld    ;
            logic [70-1:0] ld_v  ;
            send      =  0;
            in_acknow =  0;
            xb_inc    =  0;
            xb_req    <= 0;
            s_is_dp   =  0;
            s_sub     =  0;
            s_dir     =  0;
            s_ept     =  0;
            s_nump    =  0;
            s_seq     =  0;
            s_rty     =  0;
            s_eob     =  0;
            s_dlen    =  0;
            s_dpp     =  0;
            s_len     =  0;
            s_base    =  0;
            reset_evt <= 0;
            reg_wr    <= 0;
            flush     <= 0;
            dbg_ev    <= 0;
            dbg_stb   <= 0;

            if (tx_take) begin
                tx_valid <= 0;
            end

            // ---- reset
            if (i_hot_reset || i_warm_reset) begin
                configured   <= 0;
                dev_addr     <= 0;
                addr_apply   <= 0;
                halt_in      <= 0;
                halt_out     <= 0;
                seq_in       <= 0;
                dbg_nseq     <= 0;
                seq_out      <= 0;
                ctrl         <= Ctrl_Idle;
                ctrl_sending <= 0;
                setup_pend   <= 0;
                setup_go     <= 0;
                dpp_target   <= 0;
                in_wptr      <= 0;
                in_ready     <= 0;
                in_fill      <= 0;
                in_ack       <= 0;
                c_idx        <= 0;
                in_flow      <= 0;
                in_nsent     <= 0;
                in_limit     <= 0;
                in_stop      <= 0;
                in_zlp_pend  <= 0;
                out_full     <= 0;
                out_flow     <= 0;
                out_qv       <= 0;
                tx_valid     <= 0;
                rq_n         <= 0;
                reset_evt    <= 1;
                last_pend    <= 0; // slogic
                xb_out       <= 0;
                xb_hreq      <= 0;
                xb_fire      <= 0;
            end

            // ---- EP1 IN byte packing and packet closing
            // (flush is cleared by new data and by the close it causes: once set it used to stay
            // set, so every later one-clock gap in the stream closed a short packet)
            if (tx_ww) begin
                in_ram[{in_fill, in_wptr[9:2]}] <= i_txw_data;
                in_wptr                         <= in_wptr + 4;
                idle_cnt                        <= 0;
                flush                           <= 0;
                last_pend                       <= i_txw_last; // slogic
            end else if (tx_we) begin
                in_word[in_wptr[1:0] * 8+:8] <= i_tx_data;
                if (in_wptr[1:0] == 3) begin
                    in_ram[{in_fill, in_wptr[9:2]}] <= {i_tx_data, in_word[23:0]};
                end
                in_wptr  <= in_wptr + 1;
                idle_cnt <= 0;
                flush    <= 0;
            end else if (configured && (in_wptr != 0 || in_zlp_pend)) begin
                if (last_pend) begin
                    flush <= 1; // slogic: the stream's last word is in: close the packet (or send the ZLP)
                end else if (STREAM_FLUSH_US != 0) begin
                    if (idle_cnt == STREAM_FLUSH_US * CLK_PER_US) begin
                        flush <= 1;
                    end else begin
                        idle_cnt <= idle_cnt + 1;
                    end
                end
            end else begin
                idle_cnt  <= 0;
                last_pend <= 0; // slogic
            end
            if (!tx_any && in_close && !in_ready[in_fill]) begin
                if (in_wptr[1:0] != 0) begin
                    in_ram[{in_fill, in_wptr[9:2]}] <= in_word; // partial last word
                end
                in_len[in_fill]   <= in_wptr;
                in_ready[in_fill] <= 1;
                in_zlp_pend       <= in_wptr == 1024;
                in_wptr           <= 0;
                in_fill           <= in_fill + 1;
                idle_cnt          <= 0;
                flush             <= flush && in_wptr == 1024; // a full packet closed by flush leaves the ZLP to send
            end else if (!tx_any && flush && in_zlp_pend && in_wptr == 0 && !in_ready[in_fill]) begin
                in_len[in_fill]   <= 0; // ZLP terminates the transfer
                in_ready[in_fill] <= 1;
                in_zlp_pend       <= 0;
                in_fill           <= in_fill + 1;
                flush             <= 0;
            end

            // ---- EP1 OUT byte drain
            if (out_full) begin
                if (!out_qv || out_qidx != out_rptr[10:2]) begin
                    out_q    <= out_ram[out_rptr[10:2]];
                    out_qidx <= out_rptr[10:2];
                    out_qv   <= 1;
                end else if (o_rx_valid && i_rx_ready) begin
                    out_rptr <= out_rptr + 1;
                end
                if (out_rptr >= out_len && out_qv) begin
                    out_full <= 0;
                    out_qv   <= 0;
                end
            end

            // ---- DPP reception
            if (d_start) begin
                dpp_widx <= 0;
                dpp_good <= 1;
            end
            if (d_valid) begin
                if (dpp_target == 1) begin
                    if (dpp_widx == 0) begin
                        setup_buf[31:0] <= d_data;
                    end else if (dpp_widx == 1) begin
                        setup_buf[63:32] <= d_data;
                    end
                end else if (dpp_target == 2) begin
                    out_ram[dpp_widx] <= d_data;
                end
                dpp_widx <= dpp_widx + 1;
            end
            if (d_end || d_err) begin
                logic ok;
                ok = d_end;
                case (dpp_target)
                    1: begin
                        // SETUP: ACK Seq 1 NumP 1 (good) / ACK Seq 0 rty (bad)
                        send    = 1;
                        s_is_dp = 0;
                        s_sub   = SUB_ACK;
                        s_dir   = 0;
                        s_ept   = 0;
                        s_nump  = 1;
                        s_seq   = ((ok) ? ( 1 ) : ( 0 ));
                        s_rty   = !ok;
                        if (ok) begin
                            setup_pend <= 1;
                            ep0_rx_seq <= 1;
                        end
                    end
                    2: begin
                        send = 1;
                        if (ok) begin
                            out_len  <= dpp_len_q;
                            out_rptr <= 0;
                            out_full <= 1;
                            seq_out  <= seq_out + 1;
                            s_is_dp  =  0;
                            s_sub    =  SUB_ACK;
                            s_dir    =  0;
                            s_ept    =  1;
                            s_nump   =  1;
                            s_seq    =  seq_out + 1;
                            s_rty    =  0;
                        end else begin
                            s_is_dp = 0;
                            s_sub   = SUB_ACK;
                            s_dir   = 0;
                            s_ept   = 1;
                            s_nump  = 1;
                            s_seq   = seq_out;
                            s_rty   = 1;
                        end
                    end
                    3: begin
                        // control OUT data (SET_SEL ...): accepted and discarded
                        // (slogic: or a bridge write's data, in xb_ram: a bad one is retried)
                        send    = 1;
                        s_is_dp = 0;
                        s_sub   = SUB_ACK;
                        s_dir   = 0;
                        s_ept   = 0;
                        s_nump  = 1;
                        if (xb_out && !ok) begin
                            s_seq = ctrl_seq;
                            s_rty = 1;
                        end else begin
                            ctrl_seq <= ctrl_seq + 1;
                            s_seq    =  ctrl_seq + 1;
                            s_rty    =  0;
                            if (ok) begin
                                ctrl       <= Ctrl_Status;
                                ep0_rx_seq <= ctrl_seq + 1;
                                if (xb_out) begin
                                    xb_req <= 1; // slogic: the write's data is in xb_ram
                                    xb_we  <= 1;
                                    xb_out <= 0;
                                end
                            end
                        end
                    end
                    default: begin
                    end
                endcase
                dpp_target <= 0;
            end

            // ---- received header packets
            if (hp_valid && hp_mine && (hp_type == PKT_TP || hp_type == PKT_DP)) begin
                if (hp_type == PKT_DP) begin
                    if (dp_setup && hp_ept == 0 && dp_seq == 0 && dp_len == 8) begin
                        dpp_target   <= 1;
                        ctrl         <= Ctrl_Idle;
                        ctrl_sending <= 0;
                    end else if (hp_ept == 0 && !hp_dir && ctrl == Ctrl_DataOut && dp_seq == ctrl_seq) begin
                        dpp_target <= 3;
                    end else if (hp_ept == 1 && !hp_dir && configured) begin
                        if (halt_out) begin
                            send    = 1;
                            s_is_dp = 0;
                            s_sub   = SUB_STALL;
                            s_dir   = 0;
                            s_ept   = 1;
                            s_nump  = 0;
                            s_seq   = 0;
                            s_rty   = 0;
                        end else if (dp_seq != seq_out) begin
                            // unexpected sequence number: ignore
                        end else if (out_full) begin
                            send     =  1;
                            s_is_dp  =  0;
                            s_sub    =  SUB_NRDY;
                            s_dir    =  0;
                            s_ept    =  1;
                            s_nump   =  0;
                            s_seq    =  0;
                            s_rty    =  0;
                            out_flow <= 1;
                        end else begin
                            dpp_target <= 2;
                            dpp_len_q  <= dp_len[10:0];
                        end
                    end
                end else begin
                    // transaction packets
                    case (hp_sub) inside
                        SUB_ACK: begin
                            if (hp_ept == 0) begin
                                if (ctrl == Ctrl_DataIn) begin
                                    if (ctrl_sending && hp_seq == 5'((ctrl_seq + 1)) && !hp_rty) begin // (as 5: SeqNum wraps 31 -> 0)
                                        // previous DP accepted
                                        ctrl_sending <= 0;
                                        ctrl_seq     <= ctrl_seq + 1;
                                        ctrl_base    <= ctrl_base + {5'h0, ctrl_last_len[10:2]}
                                            + (((ctrl_last_len[1:0] != 0) ? ( 1 ) : ( 0 )));
                                        ctrl_remain <= ctrl_remain - ctrl_last_len;
                                        if (ctrl_remain == ctrl_last_len && !(ctrl_zlp && ctrl_last_len == 512)) begin
                                            ctrl <= Ctrl_Status;
                                        end
                                    end
                                    if ((ctrl_sending && hp_rty) || !ctrl_sending) begin
                                        // (re)send the next DP of the data stage
                                        if (!ctrl_sending && hp_nump != 0 && xb_rpend != 0 && ctrl_base
                                            == 13'(XB_ADDR)) begin
                                            xb_hreq <= 1; // slogic: a read's data not in xb_ram yet: sent once it is
                                        end else if (hp_nump != 0 && (ctrl_remain != 0 || ctrl_zlp) && ctrl
                                            != Ctrl_Status) begin
                                            logic [11-1:0] n;
                                            n = ((ctrl_remain >= 512) ? ( 512 ) : ( ctrl_remain ));
                                            if (ctrl_sending && hp_rty) begin
                                                n = ctrl_last_len;
                                            end
                                            send          =  1;
                                            s_is_dp       =  1;
                                            s_ept         =  0;
                                            s_seq         =  ctrl_seq;
                                            s_dlen        =  {5'h0, n};
                                            s_eob         =  0;
                                            s_dpp         =  1;
                                            s_len         =  n;
                                            s_base        =  ctrl_base;
                                            ctrl_last_len <= n;
                                            ctrl_sending  <= 1;
                                            if (n == 0) begin
                                                ctrl_zlp <= 0;
                                            end
                                        end
                                    end
                                end else if (ctrl == Ctrl_Stall) begin
                                    send    = 1;
                                    s_is_dp = 0;
                                    s_sub   = SUB_STALL;
                                    s_dir   = 0;
                                    s_ept   = 0;
                                    s_nump  = 0;
                                    s_seq   = 0;
                                    s_rty   = 0;
                                end
                            end else if (hp_ept == 1 && hp_dir && configured) begin
                                // host asks for EP1 IN data
                                if (halt_in) begin
                                    send    = 1;
                                    s_is_dp = 0;
                                    s_sub   = SUB_STALL;
                                    s_dir   = 1;
                                    s_ept   = 1;
                                    s_nump  = 0;
                                    s_seq   = 0;
                                    s_rty   = 0;
                                end else if (in_acked <= in_nsent) begin
                                    dbg_ev    <= hp_rty;
                                    dbg_stb   <= 1;
                                    in_acknow =  1;
                                    // ACK for EP1 IN: SeqNum = the next packet the host expects
                                    // (everything before it is acknowledged), NumP = packets it
                                    // accepts from there, Retry = resend from SeqNum
                                    for (int i = 0; i < IN_BUFS; i++) begin
                                        if ({1'b0, 4'(((4'(i)) - in_ack))} < in_acked) begin
                                            in_ready[i] <= 0;
                                        end
                                    end
                                    in_ack <= in_ack + in_acked[3:0];
                                    seq_in <= seq_in + in_acked;
                                    // Retry: send again from SeqNum. (NumP 0 is not a reason: an xHC still takes packets in
                                    // flight after it, resending them cost 25 % of the throughput)
                                    in_nsent <= ((hp_rty) ? ( 5'd0 ) : ( in_nsent - in_acked ));
                                    if (hp_rty) begin
                                        c_idx <= in_ack + in_acked[3:0]; // slogic
                                    end
                                    if (hp_rty) begin
                                        dbg_nseq <= hp_seq;
                                    end
                                    if (hp_rty || in_nsent == in_acked) begin
                                        in_stop <= 0; // the short packet was acknowledged (or is to be resent)
                                    end
                                    in_limit <= hp_nump;
                                    // nothing left to send: NRDY, ERDY once a packet is ready
                                    if (hp_nump != 0 && (hp_rty || in_nsent == in_acked)
                                        && !in_ready[in_ack + in_acked[3:0]]) begin
                                        send    =  1;
                                        s_is_dp =  0;
                                        s_sub   =  SUB_NRDY;
                                        s_dir   =  1;
                                        s_ept   =  1;
                                        s_nump  =  0;
                                        s_seq   =  0;
                                        s_rty   =  0;
                                        in_flow <= 1;
                                        // flow controlled: nothing goes out before the host's ACK that follows ERDY
                                        in_limit <= 0;
                                    end
                                end else begin
                                    dbg_ev <= 1; // SeqNum outside what is in flight: ignored
                                end
                            end
                        end
                        SUB_STATUS: begin
                            if (hp_ept == 0) begin
                                send = 1;
                                if (ctrl == Ctrl_Status || ctrl == Ctrl_Idle
                                    || (ctrl == Ctrl_DataIn && !ctrl_sending)) begin
                                    // SeqNum: the next OUT data packet sequence number expected on
                                    // EP0 (1 after a SETUP alone), as Gowin's reference device; an
                                    // xHC behind a hub failed SET_ADDRESS on Seq 0 (8.12.2.3)
                                    s_is_dp =  0;
                                    s_sub   =  SUB_ACK;
                                    s_dir   =  0;
                                    s_ept   =  0;
                                    s_nump  =  0;
                                    s_seq   =  ep0_rx_seq;
                                    s_rty   =  0;
                                    ctrl    <= Ctrl_Idle;
                                    if (addr_apply) begin
                                        dev_addr   <= addr_pend;
                                        addr_apply <= 0;
                                    end
                                end else begin
                                    s_is_dp =  0;
                                    s_sub   =  SUB_STALL;
                                    s_dir   =  0;
                                    s_ept   =  0;
                                    s_nump  =  0;
                                    s_seq   =  0;
                                    s_rty   =  0;
                                    ctrl    <= Ctrl_Idle;
                                end
                            end
                        end
                        SUB_PING: begin
                            send    = 1;
                            s_is_dp = 0;
                            s_sub   = SUB_PING_RESP;
                            s_dir   = hp_dir;
                            s_ept   = hp_ept;
                            s_nump  = 0;
                            s_seq   = 0;
                            s_rty   = 0;
                        end
                        default: begin
                        end
                    endcase
                end
            end

            // ---- EP1 IN data packets (bursts up to the host's NumP), ERDY when flow control ends
            // (only with no response waiting: responses go first)
            if (!send && !tx_valid && rq_n == 0) begin
                // (not in the clock an ACK is handled: both update in_nsent, the later nonblocking
                // assignment won and the ACK's decrement was lost - a SeqNum then got skipped)
                if (configured && !halt_in && !in_flow && !in_stop && !in_acknow && in_nsent < in_limit && in_nsent
                    != 5'(IN_BUFS) && in_ready[c_idx]) begin
                    send     =  1;
                    s_is_dp  =  1;
                    s_ept    =  1;
                    s_seq    =  seq_in + in_nsent;
                    dbg_ev   <= (seq_in + in_nsent) != dbg_nseq; // (debug) a SeqNum skipped or repeated
                    dbg_stb  <= 1;
                    dbg_nseq <= seq_in + in_nsent + 5'd1;
                    s_dlen   =  {5'h0, in_len[c_idx]};
                    // EOB stays 0: an xHC takes EOB = 1 as "no more data" and then waits for an ERDY
                    // before it asks again (the next read never started). A short packet / ZLP ends
                    // the host's transfer, though: nothing more goes out until the host has
                    // acknowledged it (in_stop; it drops packets sent after it, which used to leave us
                    // a burst ahead, and ACKs of earlier packets must not restart the burst)
                    s_eob = 0;
                    if (in_len[c_idx] != 11'd1024) begin
                        in_stop <= 1;
                    end
                    s_dpp    =  1;
                    s_len    =  in_len[c_idx];
                    s_base   =  {1'b0, c_idx, 8'h0};
                    in_nsent <= in_nsent + 1;
                    c_idx    <= c_idx + 1;
                end else if (in_flow && in_ready[in_ack] && in_nsent == 0) begin
                    send    =  1;
                    s_is_dp =  0;
                    s_sub   =  SUB_ERDY;
                    s_dir   =  1;
                    s_ept   =  1;
                    s_nump  =  1;
                    s_seq   =  0;
                    s_rty   =  0;
                    in_flow <= 0;
                end else if (out_flow && !out_full) begin
                    send     =  1;
                    s_is_dp  =  0;
                    s_sub    =  SUB_ERDY;
                    s_dir    =  0;
                    s_ept    =  1;
                    s_nump   =  1;
                    s_seq    =  0;
                    s_rty    =  0;
                    out_flow <= 0;
                end else if (xb_hreq && !xb_fire && xb_rpend == 0 && ctrl == Ctrl_DataIn && !ctrl_sending) begin
                    // slogic: a read's data is in xb_ram: the data packet the host asked for (last in
                    // priority: the EP1 IN data packet path stays as timed upstream; only xb_fire
                    // depends on the EP1 decision, the EP0 state follows from it the next clock)
                    send    =  1;
                    s_is_dp =  1;
                    s_ept   =  0;
                    s_seq   =  ctrl_seq;
                    s_dlen  =  {5'h0, xb_n};
                    s_eob   =  0;
                    s_dpp   =  1;
                    s_len   =  xb_n;
                    s_base  =  ctrl_base;
                    xb_fire <= 1;
                end
            end
            if (xb_fire) begin
                ctrl_last_len <= xb_n;
                ctrl_sending  <= 1;
                xb_hreq       <= 0;
                xb_fire       <= 0;
            end

            // ---- SETUP processing: one clock to register the decode, one to act
            if (setup_pend) begin
                setup_pend  <= 0;
                setup_go    <= 1;
                r_desc_addr <= desc_addr;
                r_desc_ok   <= desc_ok;
                r_len_desc  <= min_len(desc_len, w_length);
                r_zlp_desc  <= ({5'b0, desc_len} < w_length) && desc_len[8:0] == 0;
                r_len1      <= min_len(1, w_length);
                r_len2      <= min_len(2, w_length);
                r_len4      <= min_len(4, w_length);
                r_len_msos  <= min_len(MSOS_LEN, w_length);
            end
            if (setup_go) begin
                logic         req_in     ;
                logic [2-1:0] req_type   ;
                logic [5-1:0] req_rcpt   ;
                setup_go    <= 0;
                req_in      =  bm_req[7];
                req_type    =  bm_req[6:5];
                req_rcpt    =  bm_req[4:0];
                ctrl        <= Ctrl_Stall;
                ctrl_seq    <= 0;
                ctrl_zlp    <= 0;
                ctrl_remain <= 0;
                xb_out      <= 0; // slogic
                xb_hreq     <= 0;
                if (req_type == 2'b00) begin
                    case (b_req)
                        8'h00: begin // GET_STATUS
                            if (req_in && w_length == 2) begin
                                small_r <= 0;
                                if (req_rcpt == 2 && w_index[3:0] == 1) begin
                                    small_r[0] <= ((w_index[7]) ? ( halt_in ) : ( halt_out ));
                                end
                                ctrl_base   <= 13'(SMALL_ADDR);
                                ctrl_remain <= 2;
                                ctrl        <= Ctrl_DataIn;
                            end
                        end
                        8'h01, 8'h03: begin // CLEAR_FEATURE / SET_FEATURE
                            if (req_rcpt == 2 && w_value == 0 && w_index[3:0] == 1) begin
                                if (w_index[7]) begin
                                    halt_in <= b_req == 8'h03;
                                    if (b_req == 8'h01) begin
                                        seq_in   <= 0;
                                        dbg_nseq <= 0;
                                        // slogic: the data not sent yet dropped (capture restart)
                                        in_wptr     <= 0;
                                        in_ready    <= 0;
                                        in_fill     <= 0;
                                        in_ack      <= 0;
                                        c_idx       <= 0;
                                        in_nsent    <= 0;
                                        in_limit    <= 0;
                                        in_stop     <= 0;
                                        in_flow     <= 0;
                                        in_zlp_pend <= 0;
                                        flush       <= 0;
                                        last_pend   <= 0;
                                    end
                                end else begin
                                    halt_out <= b_req == 8'h03;
                                    if (b_req == 8'h01) begin
                                        seq_out <= 0;
                                    end
                                end
                                ctrl <= Ctrl_Status;
                            end else if (req_rcpt == 0
                                && (w_value == 1 || w_value == 48 || w_value == 49 || w_value == 50)) begin
                                ctrl <= Ctrl_Status; // REMOTE_WAKEUP / U1_ENABLE / U2_ENABLE / LTM_ENABLE: accepted
                            end else if (req_rcpt == 2 && w_value == 0 && w_index[3:0] == 0) begin
                                ctrl <= Ctrl_Status; // EP0 halt: accepted, no effect
                            end
                        end
                        8'h05: begin // SET_ADDRESS
                            addr_pend  <= w_value[6:0];
                            addr_apply <= 1;
                            ctrl       <= Ctrl_Status;
                        end
                        8'h06: begin // GET_DESCRIPTOR
                            if (req_in && r_desc_ok) begin
                                ctrl_base   <= r_desc_addr;
                                ctrl_remain <= r_len_desc;
                                ctrl_zlp    <= r_zlp_desc;
                                ctrl        <= ((w_length == 0) ? ( Ctrl_Status ) : ( Ctrl_DataIn ));
                            end
                        end
                        8'h08: begin // GET_CONFIGURATION
                            if (req_in) begin
                                small_r     <= {31'b0, configured};
                                ctrl_base   <= 13'(SMALL_ADDR);
                                ctrl_remain <= r_len1;
                                ctrl        <= ((w_length == 0) ? ( Ctrl_Status ) : ( Ctrl_DataIn ));
                            end
                        end
                        8'h09: begin // SET_CONFIGURATION
                            if (w_value[7:0] <= 1) begin
                                configured  <= w_value[0];
                                halt_in     <= 0;
                                halt_out    <= 0;
                                seq_in      <= 0;
                                dbg_nseq    <= 0;
                                seq_out     <= 0;
                                in_wptr     <= 0;
                                in_ready    <= 0;
                                in_fill     <= 0;
                                in_ack      <= 0;
                                c_idx       <= 0;
                                in_flow     <= 0;
                                in_nsent    <= 0;
                                in_limit    <= 0;
                                in_stop     <= 0;
                                in_zlp_pend <= 0;
                                out_full    <= 0;
                                out_flow    <= 0;
                                out_qv      <= 0;
                                ctrl        <= Ctrl_Status;
                            end
                        end
                        8'h0A: begin // GET_INTERFACE
                            if (req_in && configured && w_index[7:0] == 0) begin
                                small_r     <= 0;
                                ctrl_base   <= 13'(SMALL_ADDR);
                                ctrl_remain <= r_len1;
                                ctrl        <= ((w_length == 0) ? ( Ctrl_Status ) : ( Ctrl_DataIn ));
                            end
                        end
                        8'h0B: begin // SET_INTERFACE
                            if (configured && w_index[7:0] == 0 && w_value[7:0] == 0) begin
                                seq_in   <= 0;
                                dbg_nseq <= 0;
                                seq_out  <= 0;
                                ctrl     <= Ctrl_Status;
                            end
                        end
                        8'h30: begin // SET_SEL: 6 bytes OUT, discarded
                            if (!req_in && w_length == 6) begin
                                ctrl <= Ctrl_DataOut;
                            end
                        end
                        8'h31: begin // SET_ISOCH_DELAY
                            if (!req_in && w_length == 0) begin
                                ctrl <= Ctrl_Status;
                            end
                        end
                        default: begin
                        end
                    endcase
                end else if (req_type == 2'b10) begin
                    case (b_req) inside
                        8'h00: begin // slogic: SoC bus bridge (LiteX CommUSB: recipient Other, 4..512 bytes)
                            if (req_rcpt == 3 && w_length != 0 && w_length[1:0] == 0 && w_length < 513) begin
                                xb_addr <= {w_index, w_value};
                                xb_len  <= w_length[9:2];
                                if (req_in) begin
                                    xb_req      <= 1;
                                    xb_we       <= 0;
                                    xb_inc      =  1;
                                    ctrl_base   <= 13'(XB_ADDR);
                                    ctrl_remain <= w_length[10:0];
                                    ctrl        <= Ctrl_DataIn;
                                end else begin
                                    xb_out <= 1;
                                    ctrl   <= Ctrl_DataOut;
                                end
                            end
                        end
                        8'h01: begin // vendor IN: status word
                            if (req_in) begin
                                small_r     <= i_vendor_status;
                                ctrl_base   <= 13'(SMALL_ADDR);
                                ctrl_remain <= r_len4;
                                ctrl        <= ((w_length == 0) ? ( Ctrl_Status ) : ( Ctrl_DataIn ));
                            end
                        end
                        8'h02: begin // vendor OUT: scratch register
                            if (!req_in && w_length == 0) begin
                                vendor_reg <= w_value;
                                ctrl       <= Ctrl_Status;
                            end
                        end
                        8'h03: begin // vendor OUT: register write
                            if (!req_in && w_length == 0) begin
                                reg_wr <= 1;
                                ctrl   <= Ctrl_Status;
                            end
                        end
                        8'h04: begin // vendor IN: register read
                            if (req_in) begin
                                small_r     <= i_reg_rdata;
                                ctrl_base   <= 13'(SMALL_ADDR);
                                ctrl_remain <= r_len4;
                                ctrl        <= ((w_length == 0) ? ( Ctrl_Status ) : ( Ctrl_DataIn ));
                            end
                        end
                        MS_VENDOR_CODE: begin // MS OS 2.0 descriptor set
                            if (req_in && w_index == 7) begin
                                ctrl_base   <= MSOS_ADDR;
                                ctrl_remain <= r_len_msos;
                                ctrl_zlp    <= 0;
                                ctrl        <= ((w_length == 0) ? ( Ctrl_Status ) : ( Ctrl_DataIn ));
                            end
                        end
                        default: begin
                        end
                    endcase
                end
                // a request with no data stage goes straight to the status stage;
                // a DataIn request with nothing to send as well
                if (ctrl == Ctrl_DataIn && ctrl_remain == 0 && !ctrl_zlp) begin
                    ctrl <= Ctrl_Status;
                end
            end

            // ---- hand the request to the link. A response produced while the slot is busy (an
            // EP1 IN burst keeps it busy) waits in rq instead of being dropped: losing the ACK of
            // an EP1 OUT packet made the host fail the transfer.

            s_pack = {
                dev_addr, s_is_dp, s_sub, s_dir, s_ept, s_nump, s_seq, s_rty, s_eob, s_dlen, s_dpp, s_len, s_base
            }; // dev_addr: before this clock's update (old address for SET_ADDRESS)
            ld   = 0;
            ld_v = s_pack;
            if (!tx_valid) begin
                if (rq_n == 0) begin
                    ld = send;
                end else begin
                    ld   = 1;
                    ld_v = rq[0];
                    if (rq_n == 2) begin
                        rq[0] <= rq[1];
                        if (send) begin
                            rq[1] <= s_pack;
                        end else begin
                            rq_n <= 1;
                        end
                    end else if (send) begin
                        rq[0] <= s_pack;
                    end else begin
                        rq_n <= 0;
                    end
                end
            end else if (send) begin
                if (rq_n == 0) begin
                    rq[0] <= s_pack;
                    rq_n  <= 1;
                end else if (rq_n == 1) begin
                    rq[1] <= s_pack;
                    rq_n  <= 2;
                end else begin
                    dbg_ev <= 1; // dropped (responses are >= 5 clocks apart, should not happen)
                end
            end
            if (ld) begin
                tx_valid <= 1;
                tx_addr  <= ld_v[69:63];
                tx_is_dp <= ld_v[62];
                tx_sub   <= ld_v[61:58];
                tx_dir   <= ld_v[57];
                tx_ept   <= ld_v[56:53];
                tx_nump  <= ld_v[52:48];
                tx_seq   <= ld_v[47:43];
                tx_rty   <= ld_v[42];
                tx_eob   <= ld_v[41];
                tx_dlen  <= ld_v[40:25];
                tx_dpp   <= ld_v[24];
                tx_len   <= ld_v[23:13];
                tx_base  <= ld_v[12:0];
            end

            // ---- slogic: bridge reads outstanding (requested here, completed by i_xb_done)
            xb_rpend <= xb_rpend + {1'b0, xb_inc} - {1'b0, i_xb_done && (xb_rpend != 0 || xb_inc)};

            // ---- slogic: EP1 IN flush (capture restart): the data not sent yet dropped, the host's
            // request (in_flow, in_limit) kept. Nothing in flight then (after a CLEAR_FEATURE).
            if (i_in_flush && in_nsent == 0 && !in_stop) begin
                in_wptr     <= 0;
                in_ready    <= 0;
                in_fill     <= in_ack;
                in_zlp_pend <= 0;
                flush       <= 0;
                last_pend   <= 0;
                idle_cnt    <= 0;
            end
        end
    end
endmodule
