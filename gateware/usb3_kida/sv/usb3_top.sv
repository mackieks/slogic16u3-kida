// SPDX-License-Identifier: BSL-1.0
// Copyright Kenta Ida 2026.
// Distributed under the Boost Software License, Version 1.0.
//    (See accompanying file LICENSE_1_0.txt or copy at
//          https://www.boost.org/LICENSE_1_0.txt)
/**
 * @file usb3_top.veryl
 * @brief USB 3.2 Gen1 x1 device link: PIPE 3.x (32-bit, 125 MHz) on one
 *        side, header packets / data packet payloads for the protocol
 *        layer on the other.
 *
 *   PIPE Rx -> Usb3Scrambler (descramble) -> Usb3RxFifo -> Usb3RxParser
 *            -> Usb3Ltssm (training sets, LFPS, idle)
 *            -> Usb3Link  (link commands, header packets)
 *   Usb3Link -> Usb3TxFramer -> mux with LTSSM ordered sets ->
 *   Usb3Scrambler -> PIPE Tx
 *
 * Everything runs on PCLK. The PHY reset / PCLK-stable sequencing is left
 * to the board top (i_rst must stay asserted until PCLK is running).
 */
module Usb3Top
    import usb3_pkg::*;
#(
    parameter int unsigned CLK_HZ     = 125_000_000,
    parameter int unsigned TSEQ_COUNT = 65536  
) (
    input var logic i_clk,
    input var logic i_rst,

    // PIPE
    input  var logic [32-1:0] i_rx_data       ,
    input  var logic [4-1:0]  i_rx_k          ,
    input  var logic          i_rx_valid      ,
    input  var logic [3-1:0]  i_rx_status     ,
    input  var logic          i_rx_elecidle   ,
    input  var logic          i_phy_status    ,
    input  var logic          i_power_present ,
    output var logic [32-1:0] o_tx_data       ,
    output var logic [4-1:0]  o_tx_k          ,
    output var logic          o_tx_elecidle   ,
    output var logic          o_tx_detectrx   ,
    output var logic [2-1:0]  o_power_down    ,
    output var logic          o_rx_polarity   ,
    output var logic          o_rx_termination,

    // protocol layer
    output var logic          o_rx_hp_valid,
    output var logic [96-1:0] o_rx_hp_hdr  ,
    output var logic          o_dpp_start  ,
    output var logic          o_dpp_valid  ,
    output var logic [32-1:0] o_dpp_data   ,
    output var logic [4-1:0]  o_dpp_be     ,
    output var logic          o_dpp_end    ,
    output var logic          o_dpp_err    ,
    input  var logic          i_tx_hp_valid,
    input  var logic [96-1:0] i_tx_hp_hdr  ,
    input  var logic          i_tx_dpp     ,
    input  var logic [11-1:0] i_tx_dpp_len ,
    input  var logic [13-1:0] i_tx_dpp_base,
    output var logic          o_tx_hp_ready,
    output var logic          o_tx_hp_idle ,
    output var logic          o_dpp_rd     ,
    output var logic [13-1:0] o_dpp_addr   ,
    input  var logic [32-1:0] i_dpp_data   ,

    // status
    output var logic [5-1:0] o_ltssm_state,
    output var logic         o_in_u0      ,
    output var logic         o_u0_entry   ,
    output var logic         o_hot_reset  ,
    output var logic         o_warm_reset ,
    output var logic         o_configured 
);

    // ---------------------------------------------------------------- receive
    logic [32-1:0] rx_desc ;
    logic          rx_flush;
    logic          rx_en   ;

    Usb3Scrambler u_dscr (
        .i_clk    (i_clk     ),
        .i_rst    (i_rst     ),
        .i_valid  (i_rx_valid),
        .i_bypass (1'b0      ),
        .i_data   (i_rx_data ),
        .i_k      (i_rx_k    ),
        .o_data   (rx_desc   ),
        .o_lfsr   (          )
    );

    logic [32-1:0] rx_cls;
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            rx_cls[i * 8+:8] = sym_class(i_rx_k[i], i_rx_data[i * 8+:8], rx_desc[i * 8+:8]);
        end
    end
    // pipeline stage in front of the FIFO (descrambler + class decode)
    logic          p_valid;
    logic [32-1:0] p_raw  ;
    logic [32-1:0] p_desc ;
    logic [4-1:0]  p_k    ;
    logic [32-1:0] p_cls  ;
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            p_valid <= 0;
            p_raw   <= 0;
            p_desc  <= 0;
            p_k     <= 0;
            p_cls   <= 0;
        end else begin
            p_valid <= i_rx_valid;
            p_raw   <= i_rx_data;
            p_desc  <= rx_desc;
            p_k     <= i_rx_k;
            p_cls   <= rx_cls;
        end
    end

    logic [192-1:0] f_raw ;
    logic [192-1:0] f_desc;
    logic [24-1:0]  f_k   ;
    logic [192-1:0] f_cls ;
    logic [5-1:0]   f_fill;
    logic           f_adv ;

    Usb3RxFifo u_fifo (
        .i_clk   (i_clk   ),
        .i_rst   (i_rst   ),
        .i_flush (rx_flush),
        .i_valid (p_valid ),
        .i_raw   (p_raw   ),
        .i_desc  (p_desc  ),
        .i_k     (p_k     ),
        .i_cls   (p_cls   ),
        .o_raw   (f_raw   ),
        .o_desc  (f_desc  ),
        .o_k     (f_k     ),
        .o_cls   (f_cls   ),
        .o_fill  (f_fill  ),
        .o_adv   (f_adv   )
    );

    logic          ts_valid    ;
    logic [2-1:0]  ts_type     ;
    logic [8-1:0]  ts_cfg      ;
    logic          ts_inv      ;
    logic          pol_inv_hint;
    logic          idle8       ;
    logic          lc_valid    ;
    logic [11-1:0] lc_word     ;
    logic          hp_valid    ;
    logic [96-1:0] hp_hdr      ;
    logic [16-1:0] hp_lcw      ;
    logic          hp_crc_ok   ;

    Usb3RxParser u_parser (
        .i_clk          (i_clk       ),
        .i_rst          (i_rst       ),
        .i_enable       (rx_en       ),
        .i_adv          (f_adv       ),
        .i_raw          (f_raw       ),
        .i_desc         (f_desc      ),
        .i_k            (f_k         ),
        .i_cls          (f_cls       ),
        .i_fill         (f_fill      ),
        .o_ts_valid     (ts_valid    ),
        .o_ts_type      (ts_type     ),
        .o_ts_cfg       (ts_cfg      ),
        .o_ts_inv       (ts_inv      ),
        .o_pol_inv_hint (pol_inv_hint),
        .o_idle8        (idle8       ),
        .o_lc_valid     (lc_valid    ),
        .o_lc_word      (lc_word     ),
        .o_hp_valid     (hp_valid    ),
        .o_hp_hdr       (hp_hdr      ),
        .o_hp_lcw       (hp_lcw      ),
        .o_hp_crc_ok    (hp_crc_ok   ),
        .o_dpp_start    (o_dpp_start ),
        .o_dpp_valid    (o_dpp_valid ),
        .o_dpp_data     (o_dpp_data  ),
        .o_dpp_be       (o_dpp_be    ),
        .o_dpp_end      (o_dpp_end   ),
        .o_dpp_err      (o_dpp_err   )
    );

    // ---------------------------------------------------------------- LTSSM
    logic          in_u0        ;
    logic          u0_entry     ;
    logic          from_recovery;
    logic          go_recovery  ;
    logic          go_u3        ;
    logic          go_inactive  ;
    logic          go_disabled  ;
    logic          scr_bypass   ;
    logic          tx_idle      ;
    logic          tx_sel_ts    ;
    logic [32-1:0] ts_data      ;
    logic [4-1:0]  ts_k         ;

    Usb3Ltssm #(
        .CLK_HZ     (CLK_HZ    ),
        .TSEQ_COUNT (TSEQ_COUNT)
    ) u_ltssm (
        .i_clk            (i_clk           ),
        .i_rst            (i_rst           ),
        .o_power_down     (o_power_down    ),
        .o_tx_elecidle    (o_tx_elecidle   ),
        .o_tx_detectrx    (o_tx_detectrx   ),
        .o_rx_termination (o_rx_termination),
        .o_rx_polarity    (o_rx_polarity   ),
        .i_phy_status     (i_phy_status    ),
        .i_rx_status      (i_rx_status     ),
        .i_rx_elecidle    (i_rx_elecidle   ),
        .i_power_present  (i_power_present ),
        .i_ts_valid       (ts_valid        ),
        .i_ts_type        (ts_type         ),
        .i_ts_cfg         (ts_cfg          ),
        .i_ts_inv         (ts_inv          ),
        .i_pol_inv_hint   (pol_inv_hint    ),
        .i_idle8          (idle8           ),
        .i_go_recovery    (go_recovery     ),
        .i_go_u3          (go_u3           ),
        .i_go_inactive    (go_inactive     ),
        .i_go_disabled    (go_disabled     ),
        .o_state          (o_ltssm_state   ),
        .o_in_u0          (in_u0           ),
        .o_u0_entry       (u0_entry        ),
        .o_from_recovery  (from_recovery   ),
        .o_hot_reset      (o_hot_reset     ),
        .o_warm_reset     (o_warm_reset    ),
        .o_scr_bypass     (scr_bypass      ),
        .o_rx_enable      (rx_en           ),
        .o_rx_flush       (rx_flush        ),
        .o_tx_idle        (tx_idle         ),
        .o_tx_sel_ts      (tx_sel_ts       ),
        .o_ts_data        (ts_data         ),
        .o_ts_k           (ts_k            )
    );
    always_comb o_in_u0    = in_u0;
    always_comb o_u0_entry = u0_entry;

    // ---------------------------------------------------------------- link layer
    logic          f_lc_valid   ;
    logic [11-1:0] f_lc_word    ;
    logic          f_lc_ready   ;
    logic          f_hp_valid   ;
    logic [96-1:0] f_hp_hdr     ;
    logic [11-1:0] f_hp_lcw     ;
    logic          f_hp_dpp     ;
    logic [11-1:0] f_hp_dpp_len ;
    logic [13-1:0] f_hp_dpp_base;
    logic          f_hp_ready   ;
    logic          f_busy       ;

    Usb3Link #(
        .CLK_HZ (CLK_HZ)
    ) u_link (
        .i_clk           (i_clk        ),
        .i_rst           (i_rst        ),
        .i_in_u0         (in_u0        ),
        .i_u0_entry      (u0_entry     ),
        .i_from_recovery (from_recovery),
        .o_go_recovery   (go_recovery  ),
        .o_go_u3         (go_u3        ),
        .o_go_inactive   (go_inactive  ),
        .o_go_disabled   (go_disabled  ),
        .i_lc_valid      (lc_valid     ),
        .i_lc_word       (lc_word      ),
        .i_hp_valid      (hp_valid     ),
        .i_hp_hdr        (hp_hdr       ),
        .i_hp_lcw        (hp_lcw       ),
        .i_hp_crc_ok     (hp_crc_ok    ),
        .o_lc_valid      (f_lc_valid   ),
        .o_lc_word       (f_lc_word    ),
        .i_lc_ready      (f_lc_ready   ),
        .o_hp_valid      (f_hp_valid   ),
        .o_hp_hdr        (f_hp_hdr     ),
        .o_hp_lcw        (f_hp_lcw     ),
        .o_hp_dpp        (f_hp_dpp     ),
        .o_hp_dpp_len    (f_hp_dpp_len ),
        .o_hp_dpp_base   (f_hp_dpp_base),
        .i_hp_ready      (f_hp_ready   ),
        .i_tx_busy       (f_busy       ),
        .o_rx_hp_valid   (o_rx_hp_valid),
        .o_rx_hp_hdr     (o_rx_hp_hdr  ),
        .i_tx_hp_valid   (i_tx_hp_valid),
        .i_tx_hp_hdr     (i_tx_hp_hdr  ),
        .i_tx_dpp        (i_tx_dpp     ),
        .i_tx_dpp_len    (i_tx_dpp_len ),
        .i_tx_dpp_base   (i_tx_dpp_base),
        .o_tx_hp_ready   (o_tx_hp_ready),
        .o_tx_hp_idle    (o_tx_hp_idle ),
        .o_configured    (o_configured ),
        .o_force_pm      (             )
    );

    // ---------------------------------------------------------------- transmit
    logic [32-1:0] fr_data;
    logic [4-1:0]  fr_k   ;

    Usb3TxFramer u_framer (
        .i_clk         (i_clk           ),
        .i_rst         (i_rst           ),
        .i_enable      (in_u0 || tx_idle),
        .i_lc_valid    (f_lc_valid      ),
        .i_lc_word     (f_lc_word       ),
        .o_lc_ready    (f_lc_ready      ),
        .i_hp_valid    (f_hp_valid      ),
        .i_hp_hdr      (f_hp_hdr        ),
        .i_hp_lcw      (f_hp_lcw        ),
        .i_hp_dpp      (f_hp_dpp        ),
        .i_hp_dpp_len  (f_hp_dpp_len    ),
        .i_hp_dpp_base (f_hp_dpp_base   ),
        .o_hp_ready    (f_hp_ready      ),
        .o_dpp_rd      (o_dpp_rd        ),
        .o_dpp_addr    (o_dpp_addr      ),
        .i_dpp_data    (i_dpp_data      ),
        .o_data        (fr_data         ),
        .o_k           (fr_k            ),
        .o_busy        (f_busy          )
    );

    // pipeline register between the framer / LTSSM word mux and the scrambler
    // (the DPP tail builder and the scrambler chain do not fit one 8 ns cycle)
    logic [32-1:0] tx_mux_data;
    logic [4-1:0]  tx_mux_k   ;
    logic          tx_bypass  ;
    logic [32-1:0] scr_data   ;
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            tx_mux_data <= 0;
            tx_mux_k    <= 0;
            tx_bypass   <= 0;
        end else begin
            tx_mux_data <= ((tx_sel_ts) ? ( ts_data ) : ( fr_data ));
            tx_mux_k    <= ((tx_sel_ts) ? ( ts_k ) : ( fr_k ));
            tx_bypass   <= tx_sel_ts || scr_bypass;
        end
    end

    Usb3Scrambler u_scr (
        .i_clk    (i_clk      ),
        .i_rst    (i_rst      ),
        .i_valid  (1'b1       ),
        .i_bypass (tx_bypass  ),
        .i_data   (tx_mux_data),
        .i_k      (tx_mux_k   ),
        .o_data   (scr_data   ),
        .o_lfsr   (           )
    );

    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            o_tx_data <= 0;
            o_tx_k    <= 0;
        end else begin
            o_tx_data <= scr_data;
            o_tx_k    <= tx_mux_k;
        end
    end
endmodule
