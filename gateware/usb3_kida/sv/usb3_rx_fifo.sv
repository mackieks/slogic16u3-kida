// SPDX-License-Identifier: BSL-1.0
// Copyright Kenta Ida 2026.
// Distributed under the Boost Software License, Version 1.0.
//    (See accompanying file LICENSE_1_0.txt or copy at
//          https://www.boost.org/LICENSE_1_0.txt)
/**
 * @file usb3_rx_fifo.veryl
 * @brief Receive symbol window: a plain shift register of the last 24
 *        symbols (6 PIPE words) with the raw and descrambled copies, the K
 *        flag and the class bits of each symbol, plus a fill count.
 *
 * Nothing is removed or realigned here: the parser keeps a registered
 * read position into this window, which keeps its decision loop short.
 * The window shifts by one word on every PHY word. A clock without one
 * (RxValid 0: the PHY's elastic buffer inserts them anywhere, also inside a
 * packet) holds it and o_adv = 0 stalls the parser; only after GAP_FLUSH
 * such clocks in a row is a word without class bits shifted in, so that the
 * last symbols of a stream (e.g. LPMA before U3) still reach the parser.
 * SKP symbols stay in the stream and are ignored by the parser.
 */
module Usb3RxFifo #(
    parameter int unsigned GAP_FLUSH = 6 // clocks without a PHY word before the window advances anyway
) (
    input  var logic           i_clk  ,
    input  var logic           i_rst  ,
    input  var logic           i_flush, // discard everything (link state change)
    input  var logic           i_valid,
    input  var logic [32-1:0]  i_raw  ,
    input  var logic [32-1:0]  i_desc ,
    input  var logic [4-1:0]   i_k    ,
    input  var logic [32-1:0]  i_cls  , // symbol class bits (usb3_pkg::sym_class) per symbol
    output var logic [192-1:0] o_raw  , // window symbol j = [j*8 +: 8], j = 0 oldest
    output var logic [192-1:0] o_desc ,
    output var logic [24-1:0]  o_k    ,
    output var logic [192-1:0] o_cls  ,
    output var logic [5-1:0]   o_fill , // valid symbols at the top of the window (saturates at 24)
    output var logic           o_adv   // the window shifts at the end of this clock
);
    localparam int unsigned N = 24;

    logic [5-1:0] fill  ;
    always_comb o_fill = fill;
    logic [3-1:0] gap   ; // clocks without a PHY word in a row (saturating)
    always_comb o_adv  = i_valid || gap >= 3'(GAP_FLUSH);

    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            fill   <= 0;
            gap    <= 0;
            o_raw  <= 0;
            o_desc <= 0;
            o_k    <= 0;
            o_cls  <= 0;
        end else if (i_flush) begin
            fill <= 0;
            gap  <= 0;
        end else if (o_adv) begin
            gap <= ((i_valid) ? ( 0 ) : ( gap ));
            if (i_valid) begin
                o_raw  <= {i_raw, o_raw[191:32]};
                o_desc <= {i_desc, o_desc[191:32]};
                o_k    <= {i_k, o_k[23:4]};
                o_cls  <= {i_cls, o_cls[191:32]};
            end else begin
                o_raw  <= {32'h0, o_raw[191:32]};
                o_desc <= {32'h0, o_desc[191:32]};
                o_k    <= {4'h0, o_k[23:4]};
                o_cls  <= {32'h0, o_cls[191:32]};
            end
            if (fill <= 5'((N - 4))) begin
                fill <= fill + 4;
            end
        end else if (gap != 7) begin
            gap <= gap + 1;
        end
    end
endmodule
