// SPDX-License-Identifier: BSL-1.0
// Copyright Kenta Ida 2026.
// Distributed under the Boost Software License, Version 1.0.
//    (See accompanying file LICENSE_1_0.txt or copy at
//          https://www.boost.org/LICENSE_1_0.txt)
/**
 * @file usb3_scrambler.veryl
 * @brief 4-symbol/clock USB 3.2 Gen1 (de)scrambler (6.3.1.3, Appendix B).
 *
 * The same block is used on both directions. Per symbol, byte 0 first:
 *   - K28.5 (COM): LFSR reset to FFFFh, symbol passed through, no advance
 *   - K28.1 (SKP): symbol passed through, LFSR not advanced
 *   - other K-codes: passed through, LFSR advanced 8 bits
 *   - D-codes: XORed with the LFSR output (unless i_bypass), LFSR advanced
 * o_data is combinational from i_data and the LFSR state; the LFSR is
 * updated at the clock edge when i_valid is set.
 */
module Usb3Scrambler
    import usb3_pkg::*;
(
    input  var logic          i_clk   ,
    input  var logic          i_rst   ,
    input  var logic          i_valid , // consume this word
    input  var logic          i_bypass, // scrambling disabled (TS2 Disable Scrambling)
    input  var logic [32-1:0] i_data  ,
    input  var logic [4-1:0]  i_k     ,
    output var logic [32-1:0] o_data  ,
    output var logic [16-1:0] o_lfsr   // state before this word (debug)
);


    logic [16-1:0] lfsr    ;
    logic [16-1:0] lfsr_nxt;

    always_comb o_lfsr = lfsr;

    always_comb begin
        logic [16-1:0] l     ;
        logic [8-1:0]  d     ;
        logic          k     ;
        l      = lfsr;
        o_data = 0;
        for (int i = 0; i < 4; i++) begin
            d = i_data[i * 8+:8];
            k = i_k[i];
            if (k && d == K_COM) begin
                o_data[i * 8+:8] = d;
                l                = LFSR_INIT;
            end else if (k && d == K_SKP) begin
                o_data[i * 8+:8] = d;
            end else begin
                o_data[i * 8+:8] = (((k || i_bypass)) ? ( d ) : ( d ^ lfsr_mask(l) ));
                l                = lfsr_adv8(l);
            end
        end
        lfsr_nxt = l;
    end

    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            lfsr <= LFSR_INIT;
        end else if (i_valid) begin
            lfsr <= lfsr_nxt;
        end
    end
endmodule
