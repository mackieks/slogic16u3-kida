// SPDX-License-Identifier: BSL-1.0
// Copyright Kenta Ida 2026.
// Distributed under the Boost Software License, Version 1.0.
//    (See accompanying file LICENSE_1_0.txt or copy at
//          https://www.boost.org/LICENSE_1_0.txt)
/**
 * @file usb3_rx_parser.veryl
 * @brief Receive-side framing parser for USB 3.2 Gen1 (7.2, 6.4).
 *
 * Works on the 8-symbol window of Usb3RxFifo (SKP already removed) and
 * consumes 4..7 symbols per clock so that packet bodies are always
 * word-aligned internally, whatever their alignment on the wire:
 *   - SEARCH: looks for HPSTART / LCSTART / COM COM COM COM at symbol
 *     offsets 0..3 (3-of-4 rule for framing sets, Table 7-9/7-10), counts
 *     Logical Idle symbols, and gives polarity hints (D21.5 runs)
 *   - header packet: 16 symbols -> o_hp_* with CRC-16 / CRC-5 result
 *   - link command: 4 symbols -> o_lc_* (both copies equal and CRC-5 OK)
 *   - DPP: DPPSTART must immediately follow a DP header; data is streamed
 *     as words with byte enables, then CRC-32 and DPPEND/DPPABORT are
 *     checked (7.2.4.1.9)
 *   - TS1/TS2 (16 symbols, raw) -> o_ts_* for the LTSSM
 * Outputs are registered (one clock after the symbols were consumed).
 * Clocks without a PHY word (RxValid 0, which the PHY may insert anywhere,
 * also inside a packet) are skipped: the window holds and the parser stalls
 * (i_adv = 0); only a long gap advances the window with empty words.
 */
module Usb3RxParser
    import usb3_pkg::*;
    import usb3_crc_pkg::*;
(
    input var logic i_clk   ,
    input var logic i_rst   ,
    input var logic i_enable, // 0: drain the window and stay idle
    input var logic i_adv   , // the window shifts by 4 at the end of this clock (Usb3RxFifo o_adv); 0: hold everything

    input var logic [192-1:0] i_raw , // 24-symbol window from Usb3RxFifo (j = 0 oldest)
    input var logic [192-1:0] i_desc,
    input var logic [24-1:0]  i_k   ,
    input var logic [192-1:0] i_cls ,
    input var logic [5-1:0]   i_fill,

    output var logic         o_ts_valid    , // a complete TS1/TS2 was received
    output var logic [2-1:0] o_ts_type     , // 1 = TS1, 2 = TS2
    output var logic [8-1:0] o_ts_cfg      , // link configuration byte (symbol 5)
    output var logic         o_ts_inv      , // TS1 whose fillers were D21.5 (polarity inverted)
    output var logic         o_pol_inv_hint, // 4 consecutive D21.5 seen while searching
    output var logic         o_idle8       , // >= 8 consecutive Logical Idle symbols received

    output var logic          o_lc_valid,
    output var logic [11-1:0] o_lc_word ,

    output var logic          o_hp_valid ,
    output var logic [96-1:0] o_hp_hdr   , // header bytes 0..11, byte 0 = [7:0]
    output var logic [16-1:0] o_hp_lcw   ,
    output var logic          o_hp_crc_ok, // CRC-16 and CRC-5 good, no K-code inside

    output var logic          o_dpp_start,
    output var logic          o_dpp_valid,
    output var logic [32-1:0] o_dpp_data ,
    output var logic [4-1:0]  o_dpp_be   ,
    output var logic          o_dpp_end  , // DPPEND seen and CRC-32 good
    output var logic          o_dpp_err   // missing / aborted / corrupt DPP
);



    typedef enum logic [3-1:0] {
        State_Search,
        State_HpBody,
        State_LcBody,
        State_DppStart,
        State_DppData,
        State_DppTail1,
        State_DppTail2,
        State_TsBody
    } State;

    State state;

    // ---------------------------------------------------------------- read position
    // The next 8 symbols are selected from the window by the registered
    // position; the parser consumes pop symbols per clock and the window
    // shifts by 4 every clock. pos stays within 0..POS_MAX: the states that
    // may consume more than 4 symbols only run while pos <= 4 (otherwise
    // they stall for a clock, which moves pos down by 4).
    //
    // Ordered-set detection is precomputed for every window position and
    // registered (hit_r): position p of the current window was position
    // p + 4 one clock ago, so hit_r[p] is derived from last clock's window.
    // The decision loop is then: pos -> small flag mux -> priority -> pop.
    localparam int unsigned                N            = 24;
    localparam int unsigned                POS_MAX      = 7;
    localparam int unsigned                H_SHP        = 0;
    localparam int unsigned                H_SLC        = 1;
    localparam int unsigned                H_COM        = 2;
    localparam int unsigned                H_SDP        = 3;
    localparam int unsigned                H_END        = 4;
    logic        [3-1:0]        pos         ;
    logic        [64-1:0]       v_raw       ;
    logic        [64-1:0]       v_desc      ;
    logic        [8-1:0]        v_k         ;
    logic        [64-1:0]       v_cls       ;
    logic        [5-1:0]        i_avail     ; // 11 when the 8 symbols at pos are valid and progress is allowed, else 0
    logic        [5-1:0]        hit_c   [21]; // {END, SDP, COM4, SLC, SHP} ordered set starting at window position p
    logic        [(8 * 17)-1:0] hit_r       ; // flat, 8 bits per position (an array maps to LUT RAM; a stride of 5 made a multiplier)

    function automatic logic cls_at(
        input var int unsigned p,
        input var int unsigned b
    ) ;
        return i_cls[p * 8 + b];
    endfunction
    // framing ordered set (v v v EPF) at absolute position p, one symbol may be wrong
    function automatic logic fos_at(
        input var int unsigned p,
        input var int unsigned b
    ) ;
        logic m0;
        logic m1;
        logic m2;
        logic m3;
        m0 = cls_at(p, b);
        m1 = cls_at(p + 1, b);
        m2 = cls_at(p + 2, b);
        m3 = cls_at(p + 3, CLS_EPF);
        return (m0 && m1 && m2) || (m0 && m1 && m3) || (m0 && m2 && m3) || (m1 && m2 && m3);
    endfunction
    always_comb begin
        for (int p = 0; p < 21; p++) begin
            hit_c[p][H_SHP] = fos_at(p, CLS_SHP);
            hit_c[p][H_SLC] = fos_at(p, CLS_SLC);
            hit_c[p][H_COM] = cls_at(p, CLS_COM) && cls_at(p + 1, CLS_COM) && cls_at(p + 2, CLS_COM)
                && cls_at(p + 3, CLS_COM);
            hit_c[p][H_SDP] = fos_at(p, CLS_SDP);
            hit_c[p][H_END] = fos_at(p, CLS_END);
        end
    end
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            hit_r <= 0;
        end else begin
            if (i_adv) begin
                for (int p = 0; p < 17; p++) begin
                    hit_r[p * 8+:8] <= {3'b0, hit_c[p + 4]};
                end
            end
        end
    end
    always_comb begin
        logic enough;
        for (int j = 0; j < 8; j++) begin
            logic [5-1:0] p               ;
            p                = pos + j;
            v_raw[j * 8+:8]  = i_raw[p * 8+:8];
            v_desc[j * 8+:8] = i_desc[p * 8+:8];
            v_k[j]           = i_k[p];
            v_cls[j * 8+:8]  = i_cls[p * 8+:8];
        end
        // the states that consume exactly 4 symbols keep pos; Search and the
        // DPP end may consume up to 7 and are only allowed while pos <= 4
        enough = ({2'b0, pos} + i_fill >= 5'(N)) && (pos <= 4 || !(state == State_Search || state == State_DppTail2));
        i_avail = ((enough) ? ( 11 ) : ( 0 ));
    end

    logic [2-1:0]  widx  ; // word index inside a body
    logic [96-1:0] hdr   ;
    logic [16-1:0] crc16 ;
    logic          kbad  ;
    logic [11-1:0] remain; // DPP data bytes still to come
    logic [32-1:0] crc32 ;
    logic [32-1:0] crc_rx;
    // rln: CRC-32 in two stages. The DPP states only register the word and its byte count (cq_*);
    // crc32 takes them one clock later. DppTail2 registers the received CRC and the END / K flags
    // (dq_*); the compare and o_dpp_end / o_dpp_err follow one clock later, when crc32 already holds
    // the tail. Before, pos -> window mux -> CRC-32 of 4 bytes -> crc32 was one clock (~14 LUT levels).
    logic          cq_valid    ;
    logic [3-1:0]  cq_len      ; // bytes in cq_data (1..4)
    logic [32-1:0] cq_data     ;
    logic          dq_valid    ;
    logic          dq_ok       ; // no K symbol in the CRC, DPPEND at its place
    logic [32-1:0] dq_crc      ;
    logic [2-1:0]  ts_cnt   [3]; // filler votes: [0] D10.2, [1] D5.2, [2] D21.5 (per word, 0..4 -> saturate)
    logic [3-1:0]  ts_ok       ; // all fillers so far matched: {D21.5, D5.2, D10.2}
    logic [4-1:0]  idle_cnt    ;

    function automatic logic [8-1:0] sym(
        input var logic [64-1:0] w,
        input var logic [3-1:0]  j
    ) ;
        return w[j * 8+:8];
    endfunction

    // K-code at window offset j equal to v
    // class bit b of the symbol at window offset j
    function automatic logic isc(
        input var logic        [3-1:0] j,
        input var int unsigned         b
    ) ;
        return v_cls[j * 8 + b];
    endfunction

    // ordered set of kind h at window offset s (from the registered flags)
    function automatic logic hit_at(
        input var logic        [2-1:0] s2,
        input var int unsigned         h 
    ) ;
        logic [4-1:0] p;
        p = {1'b0, pos} + {2'b0, s2};
        return hit_r[p * 8 + h];
    endfunction

    // ---------------------------------------------------------------- comb
    logic [4-1:0]  pop     ;
    State          nstate  ;
    logic          found   ;
    logic [2-1:0]  found_s ;
    logic          found_hp;
    logic          found_lc;
    logic          found_ts;
    logic [4-1:0]  w_k     ; // K flags of window symbols 0..3
    logic [32-1:0] w_desc  ; // descrambled symbols 0..3
    logic [32-1:0] w_raw   ;

    always_comb w_k    = v_k[3:0];
    always_comb w_desc = v_desc[31:0];
    always_comb w_raw  = v_raw[31:0];

    always_comb begin
        logic [2-1:0] s       ;
        found    = 0;
        found_s  = 0;
        found_hp = 0;
        found_lc = 0;
        found_ts = 0;
        for (int i = 0; i < 4; i++) begin
            s = 2'(i);
            if (!found) begin
                if (hit_at(s, H_SHP)) begin
                    found    = 1;
                    found_s  = s;
                    found_hp = 1;
                end else if (hit_at(s, H_SLC)) begin
                    found    = 1;
                    found_s  = s;
                    found_lc = 1;
                end else if (hit_at(s, H_COM)) begin
                    found    = 1;
                    found_s  = s;
                    found_ts = 1;
                end
            end
        end
    end

    logic [16-1:0] crc16_w;
    logic [32-1:0] crc32_w;
    always_comb crc16_w = crc16_w4(crc16, w_desc);
    always_comb begin
        // rln: from the registered word (cq_*), not from the window
        crc32_w = (((cq_len) ==? (1)) ? (
            crc32_w1(crc32, cq_data[7:0])
        ) : ((cq_len) ==? (2)) ? (
            crc32_w2(crc32, cq_data[15:0])
        ) : ((cq_len) ==? (3)) ? (
            crc32_w3(crc32, cq_data[23:0])
        ) : (
            crc32_w4(crc32, cq_data)
        ));
    end

    always_comb begin
        pop    = 0;
        nstate = state;
        if (!i_enable) begin
            pop    = 0;
            nstate = State_Search;
        end else begin
            case (state)
                State_Search: begin
                    if (i_avail >= 7) begin
                        if (found) begin
                            pop    = found_s + 4;
                            nstate = ((found_hp) ? ( State_HpBody ) : (found_lc) ? ( State_LcBody ) : ( State_TsBody ));
                        end else begin
                            pop = 4;
                        end
                    end
                end
                State_HpBody: begin
                    if (i_avail >= 4) begin
                        pop = 4;
                        if (widx == 3) begin
                            // DP header with good CRC: the DPP must follow immediately
                            if (hdr[4:0] == PKT_DP && !kbad && w_k == 0 && ~crc16 == {w_desc[15:8], w_desc[7:0]}
                                && lcw_ok(w_desc[31:16])) begin
                                nstate = State_DppStart;
                            end else begin
                                nstate = State_Search;
                            end
                        end
                    end
                end
                State_LcBody: begin
                    if (i_avail >= 4) begin
                        pop    = 4;
                        nstate = State_Search;
                    end
                end
                State_DppStart: begin
                    if (i_avail >= 4) begin
                        if (hit_at(0, H_SDP)) begin
                            pop    = 4;
                            nstate = ((remain >= 4) ? ( State_DppData ) : ( State_DppTail1 ));
                        end else begin
                            nstate = State_Search;
                        end
                    end
                end
                State_DppData: begin
                    // remain >= 4 here: one full data word
                    if (i_avail >= 4) begin
                        pop = 4;
                        if (w_k != 0) begin
                            nstate = State_Search;
                        end else if (remain >= 8) begin
                            nstate = State_DppData;
                        end else begin
                            nstate = State_DppTail1;
                        end
                    end
                end
                State_DppTail1: begin
                    // remain (0..3) data bytes + (4 - remain) CRC bytes
                    if (i_avail >= 4) begin
                        pop    = 4;
                        nstate = State_DppTail2;
                    end
                end
                State_DppTail2: begin
                    // remain CRC bytes then DPPEND / DPPABORT
                    if (i_avail >= remain[2:0] + 4) begin
                        pop    = remain[2:0] + 4;
                        nstate = State_Search;
                    end
                end
                State_TsBody: begin
                    if (i_avail >= 4) begin
                        pop = 4;
                        if (widx == 2) begin
                            nstate = State_Search;
                        end
                    end
                end
            endcase
        end
    end

    // ---------------------------------------------------------------- seq
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            state          <= State_Search;
            pos            <= 0;
            widx           <= 0;
            hdr            <= 0;
            crc16          <= 0;
            kbad           <= 0;
            remain         <= 0;
            crc32          <= 0;
            crc_rx         <= 0;
            cq_valid       <= 0;
            cq_len         <= 0;
            cq_data        <= 0;
            dq_valid       <= 0;
            dq_ok          <= 0;
            dq_crc         <= 0;
            ts_ok          <= 0;
            idle_cnt       <= 0;
            o_ts_valid     <= 0;
            o_ts_type      <= 0;
            o_ts_cfg       <= 0;
            o_ts_inv       <= 0;
            o_pol_inv_hint <= 0;
            o_idle8        <= 0;
            o_lc_valid     <= 0;
            o_lc_word      <= 0;
            o_hp_valid     <= 0;
            o_hp_hdr       <= 0;
            o_hp_lcw       <= 0;
            o_hp_crc_ok    <= 0;
            o_dpp_start    <= 0;
            o_dpp_valid    <= 0;
            o_dpp_data     <= 0;
            o_dpp_be       <= 0;
            o_dpp_end      <= 0;
            o_dpp_err      <= 0;
        end else begin
            o_ts_valid     <= 0;
            o_pol_inv_hint <= 0;
            o_lc_valid     <= 0;
            o_hp_valid     <= 0;
            o_dpp_start    <= 0;
            o_dpp_valid    <= 0;
            o_dpp_end      <= 0;
            o_dpp_err      <= 0;
            // rln: second CRC stage (any clock, not only i_adv): word into crc32, then the DPP verdict
            if (cq_valid) begin
                crc32    <= crc32_w;
                cq_valid <= 0;
            end
            if (dq_valid && !cq_valid) begin
                dq_valid <= 0;
                if (dq_ok && dq_crc == ~crc32) begin
                    o_dpp_end <= 1;
                end else begin
                    o_dpp_err <= 1;
                end
            end
            // a clock without a PHY word (RxValid 0) does not exist for the parser: the window
            // holds (Usb3RxFifo), so nothing is consumed and no state moves; only the pulses drop
            if (i_adv) begin
                state <= nstate;
                // window advanced by 4: the read position moves down unless it is
                // already at the bottom (window not yet full, nothing consumed)
                if (pop == 0 && pos < 4) begin
                    pos <= 0;
                end else begin
                    pos <= pos + pop - 4;
                end

                if (!i_enable) begin
                    pos      <= 0;
                    cq_valid <= 0; // rln
                    dq_valid <= 0;
                    widx     <= 0;
                    idle_cnt <= 0;
                    o_idle8  <= 0;
                end else begin
                    case (state)
                        State_Search: begin
                            if (i_avail >= 7) begin
                                if (found) begin
                                    widx     <= 0;
                                    kbad     <= 0;
                                    crc16    <= 16'hFFFF;
                                    ts_ok    <= 3'b111;
                                    idle_cnt <= 0;
                                    o_idle8  <= 0;
                                end else begin
                                    // idle counting / polarity hints over the 4 consumed symbols
                                    logic [4-1:0] c;
                                    c = idle_cnt;
                                    for (int i = 0; i < 4; i++) begin
                                        if (v_cls[i * 8 + CLS_IDLE]) begin
                                            if (c != 15) begin
                                                c = c + 1;
                                            end
                                        end else if (!v_cls[i * 8 + CLS_SKP]) begin
                                            c = 0; // SKP ordered sets do not break the idle run (6.4.3.1)
                                        end
                                    end
                                    idle_cnt <= c;
                                    o_idle8  <= c >= 8;
                                    if (w_k == 0 && w_raw == {D21_5, D21_5, D21_5, D21_5}) begin
                                        o_pol_inv_hint <= 1;
                                    end
                                end
                            end
                        end
                        State_HpBody: begin
                            if (i_avail >= 4) begin
                                widx <= widx + 1;
                                if (w_k != 0) begin
                                    kbad <= 1;
                                end
                                if (widx != 3) begin
                                    hdr[widx * 32+:32] <= w_desc;
                                    crc16              <= crc16_w;
                                end else begin
                                    o_hp_valid  <= 1;
                                    o_hp_hdr    <= hdr;
                                    o_hp_lcw    <= w_desc[31:16];
                                    o_hp_crc_ok <= !kbad && w_k == 0 && ~crc16 == {w_desc[15:8], w_desc[7:0]}
                                        && lcw_ok(w_desc[31:16]);
                                    remain <= hdr[58:48]; // Data Length (DW1[31:16]), max 1024
                                    if (hdr[63:59] != 0) begin
                                        remain <= 11'h7FF; // > 1024: treat as babble, DPP will fail
                                    end
                                    crc32 <= 32'hFFFFFFFF;
                                end
                            end
                        end
                        State_LcBody: begin
                            if (i_avail >= 4) begin
                                o_lc_valid <= w_k == 0 && w_desc[15:0] == w_desc[31:16] && lcw_ok(w_desc[15:0]);
                                o_lc_word  <= w_desc[10:0];
                            end
                        end
                        State_DppStart: begin
                            if (i_avail >= 4) begin
                                if (hit_at(0, H_SDP)) begin
                                    o_dpp_start <= 1;
                                end else begin
                                    o_dpp_err <= 1;
                                end
                            end
                        end
                        State_DppData: begin
                            if (i_avail >= 4) begin
                                if (w_k != 0) begin
                                    o_dpp_err <= 1;
                                end else begin
                                    o_dpp_valid <= 1;
                                    o_dpp_data  <= w_desc;
                                    o_dpp_be    <= 4'b1111;
                                    cq_valid    <= 1; // rln: crc32 next clock
                                    cq_len      <= 4;
                                    cq_data     <= w_desc;
                                    remain      <= remain - 4;
                                end
                            end
                        end
                        State_DppTail1: begin
                            if (i_avail >= 4) begin
                                if (w_k != 0) begin
                                    o_dpp_err <= 1;
                                end
                                o_dpp_valid <= remain != 0;
                                o_dpp_data  <= w_desc;
                                o_dpp_be    <= (((remain[1:0]) ==? (0)) ? (
                                    4'b0000
                                ) : ((remain[1:0]) ==? (1)) ? (
                                    4'b0001
                                ) : ((remain[1:0]) ==? (2)) ? (
                                    4'b0011
                                ) : (
                                    4'b0111
                                ));
                                cq_valid <= remain[1:0] != 0; // rln: crc32 next clock
                                cq_len   <= {1'b0, remain[1:0]};
                                cq_data  <= w_desc;
                                case (remain[1:0])
                                    0      : crc_rx[31:0] <= w_desc;
                                    1      : crc_rx[23:0] <= w_desc[31:8];
                                    2      : crc_rx[15:0] <= w_desc[31:16];
                                    default: crc_rx[7:0]  <= w_desc[31:24];
                                endcase
                            end
                        end
                        State_DppTail2: begin
                            if (i_avail >= remain[2:0] + 4) begin
                                logic [32-1:0] crc_full;
                                logic          kk      ;
                                logic [2-1:0]  r       ;
                                r        = remain[1:0];
                                crc_full = crc_rx;
                                kk       = 0;
                                case (r)
                                    0: begin
                                    end
                                    1: begin
                                        crc_full[31:24] = sym(v_desc, 0);
                                        kk              = v_k[0];
                                    end
                                    2: begin
                                        crc_full[31:16] = v_desc[15:0];
                                        kk              = v_k[0] | v_k[1];
                                    end
                                    default: begin
                                        crc_full[31:8] = v_desc[23:0];
                                        kk             = v_k[0] | v_k[1] | v_k[2];
                                    end
                                endcase
                                // rln: verdict one clock later (above), against the finished crc32
                                dq_valid <= 1;
                                dq_ok    <= !kk && hit_at(r, H_END);
                                dq_crc   <= crc_full;
                            end
                        end
                        State_TsBody: begin
                            if (i_avail >= 4) begin
                                logic [3-1:0] ok  ;
                                widx <= widx + 1;
                                ok   =  ts_ok;
                                if (widx == 0) begin
                                    o_ts_cfg <= w_raw[15:8];
                                    for (int i = 2; i < 4; i++) begin
                                        if (w_k[i] || w_raw[i * 8+:8] != D10_2) begin
                                            ok[0] = 0;
                                        end
                                        if (w_k[i] || w_raw[i * 8+:8] != D5_2) begin
                                            ok[1] = 0;
                                        end
                                        if (w_k[i] || w_raw[i * 8+:8] != D21_5) begin
                                            ok[2] = 0;
                                        end
                                    end
                                end else begin
                                    for (int i = 0; i < 4; i++) begin
                                        if (w_k[i] || w_raw[i * 8+:8] != D10_2) begin
                                            ok[0] = 0;
                                        end
                                        if (w_k[i] || w_raw[i * 8+:8] != D5_2) begin
                                            ok[1] = 0;
                                        end
                                        if (w_k[i] || w_raw[i * 8+:8] != D21_5) begin
                                            ok[2] = 0;
                                        end
                                    end
                                end
                                ts_ok <= ok;
                                if (widx == 2) begin
                                    o_ts_valid <= ok != 0;
                                    o_ts_type  <= ((ok[1]) ? ( 2 ) : ( 1 ));
                                    o_ts_inv   <= ok[2];
                                end
                            end
                        end
                    endcase
                end
            end
        end
    end
endmodule
