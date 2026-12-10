// SPDX-License-Identifier: BSL-1.0
// Copyright Kenta Ida 2026.
// Distributed under the Boost Software License, Version 1.0.
//    (See accompanying file LICENSE_1_0.txt or copy at
//          https://www.boost.org/LICENSE_1_0.txt)
/**
 * @file usb3_tx_framer.veryl
 * @brief Transmit-side framer for USB 3.2 Gen1 (7.2): builds link
 *        commands, header packets and data packet payloads as a
 *        continuous 4-symbol/clock stream (before scrambling).
 *
 * Everything is kept word aligned on the wire: SKP ordered sets are sent
 * as SKP SKP IS IS (6.4.3 allows Idle Symbols around a scheduled SKP OS)
 * and a DPP whose length is not a multiple of 4 is padded with Idle
 * Symbols after DPPEND. Priority when idle: scheduled SKP OS, then link
 * command, then header packet (7.2.2.3: no link command before the
 * scheduled SKPs).
 *
 * DPP data is pulled from a synchronous read port: o_dpp_rd requests
 * word o_dpp_addr and i_dpp_data must carry it on the next clock. Words
 * are requested two ahead and registered (dq) before use.
 */
module Usb3TxFramer
    import usb3_pkg::*;
    import usb3_crc_pkg::*;
(
    input var logic i_clk   ,
    input var logic i_rst   ,
    input var logic i_enable, // U0: otherwise Logical Idle is produced and requests wait

    input  var logic          i_lc_valid,
    input  var logic [11-1:0] i_lc_word ,
    output var logic          o_lc_ready, // request accepted this clock

    input  var logic          i_hp_valid   ,
    input  var logic [96-1:0] i_hp_hdr     ,
    input  var logic [11-1:0] i_hp_lcw     , // LCW information bits (HSN, DL, ...)
    input  var logic          i_hp_dpp     , // a DPP follows the header
    input  var logic [11-1:0] i_hp_dpp_len , // 0..1024
    input  var logic [13-1:0] i_hp_dpp_base, // word address of the payload in the data RAM
    output var logic          o_hp_ready   ,

    output var logic          o_dpp_rd  ,
    output var logic [13-1:0] o_dpp_addr, // = base + word index
    input  var logic [32-1:0] i_dpp_data,

    output var logic [32-1:0] o_data,
    output var logic [4-1:0]  o_k   ,
    output var logic          o_busy // a packet / link command is being sent
);



    typedef enum logic [4-1:0] {
        State_Idle,
        State_Lc1,
        State_Hp0,
        State_Hp1,
        State_Hp2,
        State_Hp3,
        State_Hp4,
        State_DppData,
        State_DppTail0,
        State_DppTail
    } State;

    localparam int unsigned SKP_INTERVAL = 354;

    State          state  ;
    logic [10-1:0] skp_cnt; // symbols since the last SKP OS
    logic [96-1:0] hdr    ;
    logic [16-1:0] lcw    ;
    logic          has_dpp;
    logic [11-1:0] dlen   ;
    logic [11-1:0] remain ; // data bytes not yet emitted
    logic [16-1:0] crc16  ;
    logic [32-1:0] crc32  ;
    logic [16-1:0] lcword ;
    logic [96-1:0] tail   ;
    logic [12-1:0] tail_k ;
    logic [2-1:0]  tail_n ; // tail words still queued (0..2)
    logic [13-1:0] addr   ;

    logic skp_due;
    always_comb skp_due = skp_cnt >= SKP_INTERVAL;

    // Data words are requested two words ahead and land in dq one clock
    // after i_dpp_data, so the DPP tail builder works from a register.
    logic [32-1:0] dq; // word being emitted / next word

    always_comb o_dpp_addr = addr;

    // CRC helpers over the word being emitted
    // CRC-16 runs over the three header words only (not the data path)
    logic [16-1:0] crc16_w ;
    logic [32-1:0] hdr_word;
    always_comb hdr_word = (((state) ==? (State_Hp0)) ? (
        hdr[31:0]
    ) : ((state) ==? (State_Hp1)) ? (
        hdr[63:32]
    ) : (
        hdr[95:64]
    ));
    always_comb crc16_w = crc16_w4(crc16, hdr_word);
    logic [32-1:0] crc32_w; // over a full data word
    logic [32-1:0] crc32_t; // over the (remain % 4) tail bytes
    always_comb crc32_w = crc32_w4(crc32, dq);
    always_comb begin
        crc32_t = (((remain[1:0]) ==? (1)) ? (
            crc32_w1(crc32, dq[7:0])
        ) : ((remain[1:0]) ==? (2)) ? (
            crc32_w2(crc32, dq[15:0])
        ) : ((remain[1:0]) ==? (3)) ? (
            crc32_w3(crc32, dq[23:0])
        ) : (
            crc32
        ));
    end

    // tail of the DPP: m = remain (0..3) data bytes, CRC-32, DPPEND, idle pad
    logic [96-1:0] tail0  ;
    logic [12-1:0] tail0_k;
    always_comb begin
        logic [32-1:0] cfin;
        logic [2-1:0]  m   ;
        logic [96-1:0] t   ;
        logic [12-1:0] tk  ;
        m    = remain[1:0];
        cfin = ((m == 0) ? ( ~crc32 ) : ( ~crc32_t ));
        t    = 0;
        tk   = 0;
        for (int j = 0; j < 12; j++) begin
            // NOTE: a width cast of the (signed int) loop variable is signed in
            // the generated SV, so compare through unsigned temporaries.
            logic [4-1:0] jj;
            logic [4-1:0] mm;
            jj = j;
            mm = {2'b00, m};
            if (jj < mm) begin
                t[j * 8+:8] = dq[jj[1:0] * 8+:8];
            end else if (jj < mm + 4) begin
                t[j * 8+:8] = cfin[(jj - mm) * 8+:8];
            end else if (jj < mm + 8) begin
                t[j * 8+:8] = ((jj == mm + 7) ? ( K_EPF ) : ( K_END ));
                tk[j]       = 1;
            end
        end
        tail0   = t;
        tail0_k = tk;
    end

    // ---------------------------------------------------------------- comb
    logic start_skp;
    logic start_lc ;
    logic start_hp ;
    always_comb begin
        start_skp  = 0;
        start_lc   = 0;
        start_hp   = 0;
        o_lc_ready = 0;
        o_hp_ready = 0;
        o_dpp_rd   = 0;
        o_data     = 0;
        o_k        = 0;
        o_busy     = state != State_Idle;
        case (state)
            State_Idle: begin
                if (i_enable) begin
                    if (skp_due) begin
                        start_skp = 1;
                        o_data    = {8'h00, 8'h00, K_SKP, K_SKP};
                        o_k       = 4'b0011;
                    end else if (i_lc_valid) begin
                        start_lc   = 1;
                        o_lc_ready = 1;
                        o_data     = {K_EPF, K_SLC, K_SLC, K_SLC};
                        o_k        = 4'b1111;
                    end else if (i_hp_valid) begin
                        start_hp   = 1;
                        o_hp_ready = 1;
                        o_data     = {K_EPF, K_SHP, K_SHP, K_SHP};
                        o_k        = 4'b1111;
                    end
                end
            end
            State_Lc1: begin
                o_data = {lcword, lcword};
            end
            State_Hp0: begin
                o_data = hdr[31:0];
            end
            State_Hp1: begin
                o_data = hdr[63:32];
            end
            State_Hp2: begin
                o_data = hdr[95:64];
            end
            State_Hp3: begin
                o_data   = {lcw, ~crc16[15:8], ~crc16[7:0]};
                o_dpp_rd = has_dpp && remain != 0; // word 0, two clocks ahead
            end
            State_Hp4: begin
                // DPPSTART (only reached when has_dpp); request word 1
                o_data   = {K_EPF, K_SDP, K_SDP, K_SDP};
                o_k      = 4'b1111;
                o_dpp_rd = remain >= 5;
            end
            State_DppData: begin
                // one full data word (remain >= 4) from dq; request the word after next
                o_data   = dq;
                o_dpp_rd = remain >= 9;
            end
            State_DppTail0: begin
                // first word of [data(remain)] CRC-32 DPPEND [idle pad]
                o_data = tail0[31:0];
                o_k    = tail0_k[3:0];
            end
            State_DppTail: begin
                o_data = tail[31:0];
                o_k    = tail_k[3:0];
            end
            default: begin
            end
        endcase
    end

    // ---------------------------------------------------------------- seq
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            state   <= State_Idle;
            skp_cnt <= 0;
            hdr     <= 0;
            lcw     <= 0;
            has_dpp <= 0;
            dlen    <= 0;
            remain  <= 0;
            crc16   <= 0;
            crc32   <= 0;
            lcword  <= 0;
            tail    <= 0;
            tail_k  <= 0;
            tail_n  <= 0;
            addr    <= 0;
            dq      <= 0;
        end else begin
            // prefetch bookkeeping: the read address advances with every
            // request, the returned word is registered into dq one clock later
            if (o_dpp_rd) begin
                addr <= addr + 1;
            end
            dq <= i_dpp_data;

            // symbol counter for SKP scheduling (reset while not enabled)
            if (!i_enable) begin
                skp_cnt <= 0;
            end else if (start_skp) begin
                skp_cnt <= skp_cnt - SKP_INTERVAL + 2; // the two Idle Symbols count
            end else if (skp_cnt < 1023 - 4) begin
                skp_cnt <= skp_cnt + 4;
            end

            case (state)
                State_Idle: begin
                    if (start_lc) begin
                        lcword <= lcw_make(i_lc_word);
                        state  <= State_Lc1;
                    end else if (start_hp) begin
                        hdr     <= i_hp_hdr;
                        lcw     <= lcw_make(i_hp_lcw);
                        has_dpp <= i_hp_dpp;
                        dlen    <= i_hp_dpp_len;
                        remain  <= i_hp_dpp_len;
                        crc16   <= 16'hFFFF;
                        crc32   <= 32'hFFFFFFFF;
                        addr    <= i_hp_dpp_base;
                        state   <= State_Hp0;
                    end
                end
                State_Lc1: begin
                    state <= State_Idle;
                end
                State_Hp0: begin
                    crc16 <= crc16_w;
                    state <= State_Hp1;
                end
                State_Hp1: begin
                    crc16 <= crc16_w;
                    state <= State_Hp2;
                end
                State_Hp2: begin
                    crc16 <= crc16_w;
                    state <= State_Hp3;
                end
                State_Hp3: begin
                    state <= ((has_dpp) ? ( State_Hp4 ) : ( State_Idle ));
                end
                State_Hp4: begin
                    state <= ((remain >= 4) ? ( State_DppData ) : ( State_DppTail0 ));
                end
                State_DppData: begin
                    crc32  <= crc32_w;
                    remain <= remain - 4;
                    state  <= ((remain >= 8) ? ( State_DppData ) : ( State_DppTail0 ));
                end
                State_DppTail0: begin
                    // queue the remaining tail words (1 when m == 0, else 2)
                    tail   <= {32'h0, tail0[95:32]};
                    tail_k <= {4'h0, tail0_k[11:4]};
                    tail_n <= ((remain[1:0] == 0) ? ( 1 ) : ( 2 ));
                    state  <= State_DppTail;
                end
                State_DppTail: begin
                    tail   <= {32'h0, tail[95:32]};
                    tail_k <= {4'h0, tail_k[11:4]};
                    tail_n <= tail_n - 1;
                    if (tail_n == 1) begin
                        state <= State_Idle;
                    end
                end
                default: begin
                end
            endcase
        end
    end
endmodule
