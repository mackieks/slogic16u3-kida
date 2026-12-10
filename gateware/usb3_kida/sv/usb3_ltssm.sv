// SPDX-License-Identifier: BSL-1.0
// Copyright Kenta Ida 2026.
// Distributed under the Boost Software License, Version 1.0.
//    (See accompanying file LICENSE_1_0.txt or copy at
//          https://www.boost.org/LICENSE_1_0.txt)
/**
 * @file usb3_ltssm.veryl
 * @brief Link Training and Status State Machine of a USB 3.2 Gen1 x1
 *        upstream (device) port on a PIPE 3.x PHY (7.5, 6.9, PIPE 8.x).
 *
 * Implemented states: eSS.Disabled, eSS.Inactive, Rx.Detect, Polling
 * (LFPS / RxEQ / Active / Configuration / Idle), U0, U3, Recovery
 * (Active / Configuration / Idle), Hot Reset (Active / Exit) and Warm
 * Reset detection. U1/U2 are never entered (the link layer refuses
 * LGO_U1/U2 with LXU), Compliance Mode and Loopback are not implemented.
 *
 * The PHY is kept in P0 except in Rx.Detect / Polling.LFPS / eSS.Inactive /
 * eSS.Disabled / U3 where P2 is used (P3 would stop PCLK on the Gowin PHY).
 * LFPS is transmitted through the PIPE control decode (P0: TxElecIdle and
 * TxDetectRx both 1; P2: TxElecIdle 0) and received through RxElecIdle.
 * Polling.LFPS stays in P2 (POLL_LFPS_P2) and the PHY goes to P0 on the way
 * to Polling.RxEQ, whose TSEQs start once PhyStatus confirms it: the Gowin
 * USB 3.0 PHY puts no LFPS on the line for the P0 decode (SLogic16U3: the
 * host never left Polling.LFPS), and its reference controller does the same.
 *
 * Training ordered sets are produced on o_ts_data/o_ts_k while
 * o_tx_sel_ts is set (the scrambler must be bypassed for them, 6.4.1.1);
 * otherwise the framer owns the transmit stream.
 *
 * Timers are counted in microseconds from a 125 MHz PCLK (CLK_HZ).
 */
module Usb3Ltssm
    import usb3_pkg::*;
#(
    parameter int unsigned CLK_HZ            = 125_000_000,
    parameter int unsigned DISABLED_RETRY_MS = 1000       , // 0: stay in eSS.Disabled until VBUS cycles
    parameter int unsigned TSEQ_COUNT        = 65536      , // ordered sets sent in Polling.RxEQ (shorten for simulation)
    // Polling.LFPS exit: bursts sent in all / after the first received one. The spec minimums are 16
    // and 4 (7.5.4.3.2); Gowin's reference device sends 27 / 10, which covers bursts the partner
    // misses while its receiver settles (a partner that missed ours stays in Polling.LFPS for good)
    parameter int unsigned POLL_LFPS_SENT     = 27,
    parameter int unsigned POLL_LFPS_AFTER_RX = 10,
    parameter bit          POLL_LFPS_P2       = 1  // Polling.LFPS in P2 (TxElecIdle 0 = LFPS), else in P0
) (
    input var logic i_clk,
    input var logic i_rst, // PHY reset released and PCLK stable

    // PIPE
    output var logic [2-1:0] o_power_down    ,
    output var logic         o_tx_elecidle   ,
    output var logic         o_tx_detectrx   ,
    output var logic         o_rx_termination,
    output var logic         o_rx_polarity   ,
    input  var logic         i_phy_status    ,
    input  var logic [3-1:0] i_rx_status     ,
    input  var logic         i_rx_elecidle   , // asynchronous, synchronised here
    input  var logic         i_power_present , // VBUS

    // receive-side observations (from Usb3RxParser)
    input var logic         i_ts_valid    ,
    input var logic [2-1:0] i_ts_type     ,
    input var logic [8-1:0] i_ts_cfg      ,
    input var logic         i_ts_inv      ,
    input var logic         i_pol_inv_hint,
    input var logic         i_idle8       ,

    // requests from the link layer
    input var logic i_go_recovery,
    input var logic i_go_u3      , // LPMA received / PM_ENTRY_TIMER after LAU for LGO_U3
    input var logic i_go_inactive,
    input var logic i_go_disabled,

    // status
    output var logic [5-1:0] o_state        ,
    output var logic         o_in_u0        ,
    output var logic         o_u0_entry     , // one clock on entry to U0
    output var logic         o_from_recovery, // qualifies o_u0_entry: entered from Recovery
    output var logic         o_hot_reset    , // one clock: Hot Reset performed
    output var logic         o_warm_reset   , // one clock: Warm Reset detected
    output var logic         o_scr_bypass   , // scrambling disabled by the link partner
    output var logic         o_rx_enable    , // parser enabled
    output var logic         o_rx_flush     , // flush the receive FIFO
    output var logic         o_tx_idle      , // Polling.Idle etc.: framer may send Idle only

    // training set transmit
    output var logic          o_tx_sel_ts,
    output var logic [32-1:0] o_ts_data  ,
    output var logic [4-1:0]  o_ts_k 
);


    typedef enum logic [5-1:0] {
        State_PhyWait,
        State_Disabled,
        State_Inactive,
        State_RxDetectReset,
        State_RxDetectActive,
        State_RxDetectQuiet,
        State_PollingLfps,
        State_PollingRxEq,
        State_PollingActive,
        State_PollingConfig,
        State_PollingIdle,
        State_U0,
        State_U3,
        State_U3Wake,
        State_RecoveryActive,
        State_RecoveryConfig,
        State_RecoveryIdle,
        State_HotResetActive,
        State_HotResetExit
    } State;

    localparam int unsigned US_CLKS = CLK_HZ / 1_000_000;

    State state  ;
    always_comb o_state = state;

    // ---------------------------------------------------------------- time base
    logic [8-1:0] us_div ;
    logic         tick_us;
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            us_div  <= 0;
            tick_us <= 0;
        end else if (us_div == 8'((US_CLKS - 1))) begin
            us_div  <= 0;
            tick_us <= 1;
        end else begin
            us_div  <= us_div + 1;
            tick_us <= 0;
        end
    end
    logic [20-1:0] t_us   ; // state timer, microseconds (max ~1 s)
    logic          t_clear;

    // ---------------------------------------------------------------- LFPS receive
    logic [2-1:0] ei_sync     ;
    logic         ei          ; // 1 = electrical idle (no LFPS)
    always_comb ei           = ei_sync[1];
    logic [6-1:0]  lfps_low_clk; // cycles LFPS has been present (saturating, for the 300 ns threshold)
    logic [16-1:0] lfps_low_us ; // microseconds LFPS has been present continuously
    logic [8-1:0]  lfps_gap_us ; // microseconds since LFPS ended (saturating)
    logic          lfps_burst  ; // one clock: a Polling.LFPS-like burst (0.3..3 us) just ended
    logic          lfps_long   ; // LFPS present for >= 0.3 us (Ux exit / wake / reset candidate)
    logic          warm_reset  ; // LFPS present for >= tResetDelay
    logic [2-1:0]  burst_cnt   ; // consecutive Polling.LFPS bursts received (saturating at 2)
    logic [4-1:0]  tx_after_rx ; // bursts sent since the last received burst (saturating at POLL_LFPS_AFTER_RX)
    logic          tar_full    ; // rln: tx_after_rx == POLL_LFPS_AFTER_RX, set with the increment (keeps the compare off the next-state path)

    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            ei_sync      <= 2'b11;
            lfps_low_clk <= 0;
            lfps_low_us  <= 0;
            lfps_gap_us  <= 8'hFF;
            lfps_burst   <= 0;
            warm_reset   <= 0;
            burst_cnt    <= 0;
        end else begin
            ei_sync    <= {ei_sync[0], i_rx_elecidle};
            lfps_burst <= 0;
            warm_reset <= 0;
            if (!ei) begin
                if (lfps_low_clk != 6'h3F) begin
                    lfps_low_clk <= lfps_low_clk + 1;
                end
                if (tick_us && lfps_low_us != 16'hFFFF) begin
                    lfps_low_us <= lfps_low_us + 1;
                end
                if (tick_us && lfps_low_us == 20_000) begin
                    warm_reset <= 1; // tResetDelay 18..50 ms
                end
            end else begin
                if (lfps_low_clk != 0) begin
                    // LFPS just ended: classify
                    if (lfps_low_clk >= 30 && lfps_low_us < 3) begin
                        lfps_burst <= 1;
                    end
                    lfps_gap_us <= 0;
                end else if (tick_us && lfps_gap_us != 8'hFF) begin
                    lfps_gap_us <= lfps_gap_us + 1;
                end
                lfps_low_clk <= 0;
                lfps_low_us  <= 0;
            end
            // consecutive Polling.LFPS bursts: next burst within ~20 us of the previous one. Once
            // two in a row were seen the condition holds for the rest of Polling.LFPS: the partner
            // may stop sending (it has its own exit condition) before we have sent our share
            if (lfps_burst) begin
                burst_cnt <= ((burst_cnt == 2 || (lfps_gap_us < 20 && burst_cnt != 0)) ? ( 2 ) : ( 1 ));
            end else if (lfps_gap_us >= 40 && burst_cnt != 2) begin
                burst_cnt <= 0;
            end
            if (state != State_PollingLfps) begin
                burst_cnt <= 0;
            end
        end
    end
    always_comb lfps_long = !ei && lfps_low_clk >= 30;

    // ---------------------------------------------------------------- LFPS transmit (Polling bursts)
    logic         lfps_tx; // request LFPS on the line
    logic [4-1:0] pb_us  ; // Polling burst phase timer
    logic         pb_on  ;
    logic [5-1:0] pb_sent; // bursts sent (saturating at POLL_LFPS_SENT)
    logic         pb_full; // rln: pb_sent == POLL_LFPS_SENT, set with the increment (keeps the compare off the next-state path)
    logic         pb_edge; // one clock at the end of a transmitted burst

    // ---------------------------------------------------------------- TS transmit
    logic [3-1:0]  ts_word  ; // word index within the ordered set (TS: 0..3, TSEQ: 0..7)
    logic [8-1:0]  ts_cfg_tx; // link configuration byte we transmit
    logic [5-1:0]  ts_sent  ; // ordered sets sent since the event of interest (saturating)
    logic [17-1:0] tseq_cnt ; // TSEQ ordered sets sent (65536)
    logic          tseq_done; // tseq_cnt == TSEQ_COUNT, registered (the 17-bit compare sat in front of the state update)
    logic [10-1:0] skp_cnt  ; // symbols since the last SKP OS during training
    logic          skp_now  ; // this word is SKP SKP SKP SKP
    logic [5-1:0]  idle_sent; // idle words sent after idle received (16 symbols = 4 words)
    logic          idle_rx  ; // 8 consecutive idle symbols were received in this state

    // receive-side consecutive TS counting
    logic [4-1:0]  ts_cnt  ; // consecutive identical TS1/TS2 received
    logic [10-1:0] ts_last ; // {type, cfg} of the previous TS
    logic          ts8     ; // 8 consecutive identical TS received (sticky within state; TS2 only in the Configuration substates)
    logic [2-1:0]  ts8_type;
    logic [8-1:0]  ts8_cfg ;
    logic [2-1:0]  ts2_rst0; // consecutive TS2 with Reset=0 (Hot Reset.Active)
    logic          ts1_seen; // a TS1 arrived in U0 -> Recovery

    // ---------------------------------------------------------------- PIPE handshakes
    logic [2-1:0] pd       ;
    logic         pd_wait  ; // waiting for PhyStatus after a PowerDown change
    logic         det_req  ; // receiver detection in progress
    logic         det_done ;
    logic         det_found;
    logic [4-1:0] det_fail ; // consecutive failed detections
    logic         phy_ready;

    always_comb o_power_down     = pd;
    always_comb o_tx_detectrx    = det_req || (lfps_tx && pd == 2'b00);
    always_comb o_tx_elecidle    = ((pd == 2'b00) ? (
        (lfps_tx || !(o_tx_sel_ts || o_in_u0 || o_tx_idle))
    ) : (
        !lfps_tx
    ));
    always_comb o_rx_termination = state != State_Disabled;

    always_comb o_in_u0   = state == State_U0;
    logic tx_idle_c;
    always_comb tx_idle_c = state == State_PollingIdle || state == State_RecoveryIdle || state == State_HotResetExit;
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            o_tx_idle <= 0;
        end else begin
            o_tx_idle <= tx_idle_c;
        end
    end
    // registered (the state decode would otherwise sit on the parser's pop loop)
    logic rx_en_c;
    always_comb rx_en_c = state == State_PollingRxEq || state == State_PollingActive || state == State_PollingConfig
        || state == State_PollingIdle || state == State_U0 || state == State_RecoveryActive || state
        == State_RecoveryConfig || state == State_RecoveryIdle || state == State_HotResetActive || state
        == State_HotResetExit;
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            o_rx_enable <= 0;
        end else begin
            o_rx_enable <= rx_en_c;
        end
    end
    // registered: the state decode would otherwise feed the transmit mux and the
    // TS sequencing in the same clock
    logic tx_sel_c;
    always_comb tx_sel_c = (state == State_PollingRxEq && !pd_wait) || state == State_PollingActive || state
        == State_PollingConfig || state == State_RecoveryActive || state == State_RecoveryConfig || state
        == State_HotResetActive;
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            o_tx_sel_ts <= 0;
        end else begin
            o_tx_sel_ts <= tx_sel_c;
        end
    end

    // training set word generator
    always_comb begin
        logic [8-1:0] filler   ;
        logic         ts2      ;
        ts2       = state == State_PollingConfig || state == State_RecoveryConfig || state == State_HotResetActive;
        filler    = ((ts2) ? ( D5_2 ) : ( D10_2 ));
        o_ts_data = 0;
        o_ts_k    = 0;
        if (skp_now) begin
            o_ts_data = {K_SKP, K_SKP, K_SKP, K_SKP};
            o_ts_k    = 4'b1111;
        end else if (state == State_PollingRxEq) begin
            case (ts_word)
                0: begin
                    o_ts_data = 32'hC017FFBC;
                    o_ts_k    = 4'b0001;
                end
                1      : o_ts_data = 32'h02E7B214;
                2      : o_ts_data = 32'h286E7282;
                3      : o_ts_data = 32'hBF6DBEA6;
                default: o_ts_data = {D10_2, D10_2, D10_2, D10_2};
            endcase
        end else begin
            case (ts_word[1:0])
                0: begin
                    o_ts_data = {K_COM, K_COM, K_COM, K_COM};
                    o_ts_k    = 4'b1111;
                end
                1      : o_ts_data = {filler, filler, ts_cfg_tx, 8'h00};
                default: o_ts_data = {filler, filler, filler, filler};
            endcase
        end
    end

    // ---------------------------------------------------------------- state machine
    State nstate ;
    logic timeout;
    logic ts_done; // one clock: last word of an ordered set transmitted

    // registered timeout flags (one clock late, cleared on every state
    // change together with t_us; keeps the 20-bit comparators off the
    // state-machine path)
    logic [8-1:0] tmo_r ;
    logic [8-1:0] tmo_c ;
    logic         st_chg; // set for one clock after a state change
    always_comb begin
        tmo_c[0] = t_us >= 100;
        tmo_c[1] = t_us >= 1000;
        tmo_c[2] = t_us >= 2_000;
        tmo_c[3] = t_us >= 6_000;
        tmo_c[4] = t_us >= 10_000;
        tmo_c[5] = t_us >= 12_000;
        tmo_c[6] = t_us >= 360_000;
        tmo_c[7] = t_us >= 20'((DISABLED_RETRY_MS * 1000));
    end
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            tmo_r <= 0;
        end else begin
            tmo_r <= ((st_chg) ? ( 0 ) : ( tmo_c ));
        end
    end
    // tmo_r is computed from the previous state's t_us in the first clock of a new state: masked
    // there (st_chg). Without this a state entered after a long stay elsewhere timed out at once
    // (U0 -> Recovery.Active -> eSS.Inactive on every Hot Reset; the Polling states were covered
    // by the PhyStatus wait of their PowerDown change)
    logic [8-1:0] tmo;
    always_comb tmo = ((st_chg) ? ( 8'h00 ) : ( tmo_r ));

    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            state           <= State_PhyWait;
            t_us            <= 0;
            pd              <= 2'b10;
            pd_wait         <= 0;
            det_req         <= 0;
            det_done        <= 0;
            det_found       <= 0;
            det_fail        <= 0;
            phy_ready       <= 0;
            lfps_tx         <= 0;
            pb_us           <= 0;
            pb_on           <= 0;
            pb_sent         <= 0;
            pb_full         <= 0;
            pb_edge         <= 0;
            tx_after_rx     <= 0;
            tar_full        <= 0;
            ts_word         <= 0;
            ts_cfg_tx       <= 0;
            ts_sent         <= 0;
            tseq_cnt        <= 0;
            tseq_done       <= 0;
            skp_cnt         <= 0;
            skp_now         <= 0;
            idle_sent       <= 0;
            idle_rx         <= 0;
            ts_cnt          <= 0;
            ts_last         <= 0;
            ts8             <= 0;
            ts8_type        <= 0;
            ts8_cfg         <= 0;
            ts2_rst0        <= 0;
            ts1_seen        <= 0;
            o_rx_polarity   <= 0;
            o_u0_entry      <= 0;
            o_from_recovery <= 0;
            o_hot_reset     <= 0;
            o_warm_reset    <= 0;
            o_scr_bypass    <= 0;
            o_rx_flush      <= 0;
        end else begin
            logic enter       ; // state change this clock
            State ns          ;
            ns           =  state;
            o_u0_entry   <= 0;
            o_hot_reset  <= 0;
            o_warm_reset <= 0;
            o_rx_flush   <= 0;
            pb_edge      <= 0;
            det_done     <= 0;
            ts_done      <= 0;

            // ---- state timer
            if (tick_us && t_us != 20'hFFFFF) begin
                t_us <= t_us + 1;
            end
            // slogic: cleared in the first clock of a state (st_chg, a register) instead of from ns
            // (timing): the timeouts are masked then (tmo), the direct t_us compares gated with st_chg
            if (st_chg) begin
                t_us <= 0;
            end
            // slogic: as above for the detection failures count, cleared entering eSS.Disabled, eSS.Inactive
            // or U3 (only used in Rx.Detect.Active)
            if (st_chg && (state == State_Disabled || state == State_Inactive || state == State_U3)) begin
                det_fail <= 0;
            end

            // ---- PowerDown / PhyStatus handshake
            if (i_phy_status) begin
                pd_wait   <= 0;
                phy_ready <= 1;
                if (det_req) begin
                    det_req   <= 0;
                    det_done  <= 1;
                    det_found <= i_rx_status == 3'b011;
                end
            end

            // ---- consecutive TS reception
            if (i_ts_valid) begin
                if (ts_cnt != 0 && ts_last == {i_ts_type, i_ts_cfg}) begin
                    if (ts_cnt != 15) begin
                        ts_cnt <= ts_cnt + 1;
                    end
                end else begin
                    ts_cnt <= 1;
                end
                ts_last <= {i_ts_type, i_ts_cfg};
                // the Configuration substates wait for TS2 only: the partner keeps sending TS1 for a
                // while after we enter them (a host sent 16+ TS1 into our Polling.Configuration),
                // which must not latch ts8 ahead of its TS2
                if ((ts_cnt >= 7 && ts_last == {i_ts_type, i_ts_cfg}) && !ts8
                    && (i_ts_type == 2 || !(state == State_PollingConfig || state == State_RecoveryConfig))) begin
                    ts8      <= 1;
                    ts8_type <= i_ts_type;
                    ts8_cfg  <= i_ts_cfg;
                    ts_sent  <= 0;
                end
                if (i_ts_type == 2 && !i_ts_cfg[0]) begin
                    if (ts2_rst0 != 3) begin
                        ts2_rst0 <= ts2_rst0 + 1;
                    end
                end else begin
                    ts2_rst0 <= 0;
                end
                if (i_ts_type == 1) begin
                    ts1_seen <= 1;
                end
                // polarity: TS1 fillers seen as D21.5
                if (i_ts_inv && (state == State_PollingRxEq || state == State_PollingActive)) begin
                    o_rx_polarity <= !o_rx_polarity;
                end
            end
            if (i_pol_inv_hint && (state == State_PollingRxEq || state == State_PollingActive)) begin
                o_rx_polarity <= !o_rx_polarity;
            end
            if (i_idle8) begin
                idle_rx <= 1;
            end

            // rln: TSEQ / SKP counters cleared in the first clock of Polling.RxEq (st_chg is a register),
            // not from ns at the entry: the 17-bit reset fanout hung off the whole next-state logic.
            // Nothing counts in that clock (ts_word restarts at 0, a TSEQ ends at ts_word 7).
            if (st_chg && state == State_PollingRxEq) begin
                tseq_cnt <= 0;
                skp_cnt  <= 0;
            end
            // ---- training set transmit sequencing (one word per clock)
            if (o_tx_sel_ts) begin
                if (skp_now) begin
                    skp_now <= 0;
                end else if (state == State_PollingRxEq) begin
                    ts_word <= ts_word + 1;
                    if (ts_word == 7) begin
                        ts_word <= 0;
                        if (tseq_cnt != 17'h1FFFF) begin
                            tseq_cnt <= tseq_cnt + 1;
                        end
                        if (tseq_cnt == 17'((TSEQ_COUNT - 1))) begin
                            tseq_done <= 1;
                        end
                    end
                end else begin
                    if (ts_word[1:0] == 3) begin
                        ts_word <= 0;
                        ts_done <= 1;
                        if (ts_sent != 31) begin
                            ts_sent <= ts_sent + 1;
                        end
                        // SKP: two ordered sets (4 symbols) every 2*354 symbols during training
                        if (skp_cnt >= 708 - 16) begin
                            skp_now <= 1;
                            skp_cnt <= 0;
                        end
                    end else begin
                        ts_word <= ts_word + 1;
                    end
                    if (!skp_now) begin
                        skp_cnt <= skp_cnt + 4;
                    end
                end
            end else begin
                ts_word <= 0;
                skp_now <= 0;
            end
            // idle words sent after idle received
            // rln: cleared in the first clock of a state (st_chg is a register) instead of from ns; every
            // use is gated by idle_rx, which the entry action still clears, so the old count is never seen
            if (st_chg) begin
                idle_sent <= 0;
            end
            if (o_tx_idle && idle_rx && idle_sent != 31) begin
                idle_sent <= idle_sent + 1;
            end

            // ---- Polling.LFPS burst generator: 1 us on, 10 us period
            if (state == State_PollingLfps) begin
                if (tick_us) begin
                    pb_us <= pb_us + 1;
                    if (pb_us == 0) begin
                        pb_on <= 1;
                    end else if (pb_us == 1) begin
                        pb_on   <= 0;
                        pb_edge <= 1;
                        if (pb_sent != 5'(POLL_LFPS_SENT)) begin
                            pb_sent <= pb_sent + 1;
                            pb_full <= pb_sent == 5'((POLL_LFPS_SENT - 1));
                        end
                        if (tx_after_rx != 4'(POLL_LFPS_AFTER_RX)) begin
                            tx_after_rx <= tx_after_rx + 1;
                            tar_full    <= tx_after_rx == 4'((POLL_LFPS_AFTER_RX - 1));
                        end
                    end else if (pb_us == 9) begin
                        pb_us <= 15; // next tick wraps to 0
                    end
                end
                lfps_tx <= pb_on;
                // "4 bursts sent after receiving one": count from the first burst of
                // the consecutive sequence, not from every burst
                if (lfps_burst && burst_cnt == 0) begin
                    tx_after_rx <= 0;
                    tar_full    <= 0;
                end
            end else if (state == State_U3Wake) begin
                lfps_tx <= 1;
            end else begin
                lfps_tx <= 0;
                pb_on   <= 0;
                pb_us   <= 15;
            end
            // rln: outside Polling.LFPS the burst counters sit at 0 (like pb_us at 15), so they are 0 on
            // entry without an entry action: that reset hung off the whole next-state logic
            if (state != State_PollingLfps) begin
                pb_sent     <= 0;
                pb_full     <= 0;
                tx_after_rx <= 0;
                tar_full    <= 0;
            end

            // ---- transitions
            if (i_power_present == 0 && state != State_PhyWait) begin
                ns = State_Disabled;
            end else if (warm_reset && state != State_Disabled && state != State_PhyWait) begin
                ns           =  State_RxDetectReset;
                o_warm_reset <= 1;
            end else begin
                case (state)
                    State_PhyWait: begin
                        pd <= 2'b10;
                        if (phy_ready || tmo[1]) begin
                            ns = State_RxDetectActive;
                        end
                    end
                    State_Disabled: begin
                        pd <= 2'b10;
                        if (DISABLED_RETRY_MS != 0 && tmo[7]) begin
                            ns = State_RxDetectActive;
                        end
                    end
                    State_Inactive: begin
                        pd <= 2'b10;
                        // eSS.Inactive.Quiet (12 ms) then far-end termination check
                        if (tmo[5] && !det_req && !pd_wait) begin
                            det_req <= 1;
                            t_us    <= 0;
                        end
                        if (det_done && !det_found) begin
                            ns = State_RxDetectActive;
                        end
                    end
                    State_RxDetectReset: begin
                        pd <= 2'b10;
                        if (ei && lfps_low_clk == 0) begin
                            ns = State_RxDetectActive;
                        end
                    end
                    State_RxDetectActive: begin
                        pd <= 2'b10;
                        if (!det_req && !pd_wait && !det_done && t_us >= 2 && !st_chg) begin
                            det_req <= 1;
                        end
                        if (det_done) begin
                            if (det_found) begin
                                det_fail <= 0;
                                ns       =  State_PollingLfps;
                            end else if (det_fail == 7) begin
                                det_fail <= 0;
                                ns       =  State_Disabled;
                            end else begin
                                det_fail <= det_fail + 1;
                                ns       =  State_RxDetectQuiet;
                            end
                        end
                    end
                    State_RxDetectQuiet: begin
                        pd <= 2'b10;
                        if (tmo[5]) begin
                            ns = State_RxDetectActive;
                        end
                    end
                    State_PollingLfps: begin
                        pd <= ((POLL_LFPS_P2) ? ( 2'b10 ) : ( 2'b00 ));
                        if (!pd_wait) begin
                            if (pb_full && burst_cnt == 2 && tar_full && !pb_on) begin
                                ns = State_PollingRxEq;
                            end else if (tmo[6]) begin
                                ns = State_Disabled;
                            end
                        end
                    end
                    State_PollingRxEq: begin
                        if (tseq_done && ts_word == 0) begin
                            ns = State_PollingActive;
                        end
                    end
                    State_PollingActive: begin
                        if (ts8 && ts_done) begin
                            ns = State_PollingConfig;
                        end else if (tmo[5]) begin
                            ns = State_Disabled;
                        end
                    end
                    State_PollingConfig: begin
                        if (ts8 && ts8_type == 2 && ts_sent >= 16 && ts_done) begin
                            ns = State_PollingIdle;
                        end else if (tmo[5]) begin
                            ns = State_Disabled;
                        end
                    end
                    State_PollingIdle: begin
                        if (idle_rx && idle_sent >= 4) begin
                            ns = ((ts8_cfg[0]) ? ( State_HotResetActive ) : ( State_U0 ));
                        end else if (tmo[2]) begin
                            ns = State_Disabled;
                        end
                    end
                    State_U0: begin
                        if (i_go_disabled) begin
                            ns = State_Disabled;
                        end else if (i_go_inactive) begin
                            ns = State_Inactive;
                        end else if (i_go_u3) begin
                            ns = State_U3;
                        end else if (i_go_recovery || ts1_seen) begin
                            ns = State_RecoveryActive;
                        end
                    end
                    State_U3: begin
                        pd <= 2'b10;
                        // host wakeup: LFPS present -> respond with LFPS (>= 80 us), then Recovery
                        if (lfps_long && !pd_wait) begin
                            ns = State_U3Wake;
                        end
                    end
                    State_U3Wake: begin
                        pd <= 2'b10;
                        if (tmo[0] && ei) begin
                            ns = State_RecoveryActive;
                        end else if (tmo[4]) begin
                            ns = State_U3;
                        end
                    end
                    State_RecoveryActive: begin
                        pd <= 2'b00;
                        if (!pd_wait) begin
                            if (ts8 && ts_done) begin
                                ns = State_RecoveryConfig;
                            end else if (tmo[5]) begin
                                ns = State_Inactive;
                            end
                        end
                    end
                    State_RecoveryConfig: begin
                        if (ts8 && ts8_type == 2 && ts_sent >= 16 && ts_done) begin
                            ns = State_RecoveryIdle;
                        end else if (tmo[3]) begin
                            ns = State_Inactive;
                        end
                    end
                    State_RecoveryIdle: begin
                        if (idle_rx && idle_sent >= 4) begin
                            ns = ((ts8_cfg[0]) ? ( State_HotResetActive ) : ( State_U0 ));
                        end else if (tmo[2]) begin
                            ns = State_Inactive;
                        end
                    end
                    State_HotResetActive: begin
                        // >= 16 TS2(Reset=1) sent, 2 consecutive TS2(Reset=0) received,
                        // 4 TS2(Reset=0) sent after receiving one
                        if (ts_sent >= 16 && ts_cfg_tx[0] && ts2_rst0 >= 2 && ts_done) begin
                            ts_cfg_tx <= 0;
                            ts_sent   <= 0;
                        end
                        if (!ts_cfg_tx[0] && ts_sent >= 4 && ts_done) begin
                            ns = State_HotResetExit;
                        end else if (tmo[5]) begin
                            ns = State_Inactive;
                        end
                    end
                    State_HotResetExit: begin
                        if (idle_rx && idle_sent >= 4) begin
                            ns = State_U0;
                        end else if (tmo[2]) begin
                            ns = State_Inactive;
                        end
                    end
                    default: begin
                    end
                endcase
            end

            // ---- entry actions
            st_chg <= ns != state;
            if (ns != state) begin
                state    <= ns;
                ts_cnt   <= 0;
                ts8      <= 0;
                ts_sent  <= 0;
                ts_word  <= 0;
                ts2_rst0 <= 0;
                ts1_seen <= 0;
                idle_rx  <= 0; // rln: idle_sent: on st_chg
                skp_now  <= 0;
                // drop buffered symbols only where a new training phase starts;
                // entering U0 / Idle must keep the partner's symbols already received
                o_rx_flush <= ns == State_PollingActive || ns == State_RecoveryActive || ns == State_HotResetActive
                    || !rx_en_c;
                case (ns)
                    State_PollingLfps: begin
                        // rln: pb_sent, tx_after_rx (and flags) are 0 and pb_us is 15 outside Polling.LFPS
                        o_scr_bypass  <= 0;
                        o_rx_polarity <= 0;
                    end
                    State_PollingRxEq: begin
                        tseq_done <= 0; // rln: tseq_cnt, skp_cnt: on st_chg (above)
                    end
                    State_PollingActive, State_RecoveryActive: begin
                        ts_cfg_tx <= 0;
                    end
                    State_PollingConfig, State_RecoveryConfig: begin
                        ts_cfg_tx <= 0;
                    end
                    State_PollingIdle, State_RecoveryIdle: begin
                        o_scr_bypass <= ts8_cfg[3];
                    end
                    State_HotResetActive: begin
                        ts_cfg_tx   <= 8'h01;
                        o_hot_reset <= 1;
                    end
                    State_U0: begin
                        o_u0_entry      <= 1;
                        o_from_recovery <= state == State_RecoveryIdle;
                    end
                    default: begin
                    end
                endcase
                // PowerDown change -> wait for PhyStatus
                if (((ns == State_PollingLfps && !POLL_LFPS_P2) || ns == State_PollingRxEq || ns
                        == State_RecoveryActive) && pd != 2'b00) begin
                    pd      <= 2'b00;
                    pd_wait <= 1;
                end else if ((ns == State_U3 || ns == State_Inactive || ns == State_Disabled || ns
                        == State_RxDetectActive || ns == State_RxDetectReset) && pd != 2'b10) begin
                    pd      <= 2'b10;
                    pd_wait <= 1;
                end
            end
        end
    end
endmodule
