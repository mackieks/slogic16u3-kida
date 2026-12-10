// SPDX-License-Identifier: BSL-1.0
// Copyright Kenta Ida 2026.
// Distributed under the Boost Software License, Version 1.0.
//    (See accompanying file LICENSE_1_0.txt or copy at
//          https://www.boost.org/LICENSE_1_0.txt)
/**
 * @file usb3_link.veryl
 * @brief USB 3.2 Gen1 link layer of an upstream port in U0 (7.2.4):
 *        header sequence numbers, Rx header buffer credits, LGOOD/LCRD/
 *        LBAD/LRTY handling with a 4-entry Tx header buffer, keep-alive
 *        (LUP), link power management commands (LXU for U1/U2, LAU/LPMA
 *        for U3), the U0 timers and the Port Capability / Port
 *        Configuration LMP exchange (8.4.5, 8.4.6).
 *
 * Header packets other than LMPs are passed to the protocol layer
 * (o_rx_hp_*). Every properly received header packet is LGOOD'ed and
 * credited immediately (the protocol layer consumes headers at line rate).
 *
 * Transmit requests from the protocol layer are queued in the Tx header
 * buffer and resent (with their DPP) on LBAD / after Recovery.
 */
module Usb3Link
    import usb3_pkg::*;
#(
    parameter int unsigned CLK_HZ     = 125_000_000,
    parameter int unsigned PORTCFG_US = 1000        // tPortConfiguration is 20 us; be lenient
) (
    input var logic i_clk,
    input var logic i_rst,

    // LTSSM
    input  var logic i_in_u0        ,
    input  var logic i_u0_entry     ,
    input  var logic i_from_recovery,
    output var logic o_go_recovery  ,
    output var logic o_go_u3        ,
    output var logic o_go_inactive  ,
    output var logic o_go_disabled  ,

    // receive parser
    input var logic          i_lc_valid ,
    input var logic [11-1:0] i_lc_word  ,
    input var logic          i_hp_valid ,
    input var logic [96-1:0] i_hp_hdr   ,
    input var logic [16-1:0] i_hp_lcw   ,
    input var logic          i_hp_crc_ok,

    // transmit framer
    output var logic          o_lc_valid   ,
    output var logic [11-1:0] o_lc_word    ,
    input  var logic          i_lc_ready   ,
    output var logic          o_hp_valid   ,
    output var logic [96-1:0] o_hp_hdr     ,
    output var logic [11-1:0] o_hp_lcw     ,
    output var logic          o_hp_dpp     ,
    output var logic [11-1:0] o_hp_dpp_len ,
    output var logic [13-1:0] o_hp_dpp_base,
    input  var logic          i_hp_ready   ,
    input  var logic          i_tx_busy    ,

    // protocol layer
    output var logic          o_rx_hp_valid, // TP / DP / ITP header received properly
    output var logic [96-1:0] o_rx_hp_hdr  ,
    input  var logic          i_tx_hp_valid,
    input  var logic [96-1:0] i_tx_hp_hdr  ,
    input  var logic          i_tx_dpp     ,
    input  var logic [11-1:0] i_tx_dpp_len ,
    input  var logic [13-1:0] i_tx_dpp_base,
    output var logic          o_tx_hp_ready, // request accepted (queued)
    output var logic          o_tx_hp_idle , // nothing queued or unacknowledged

    output var logic o_configured, // Port Configuration done
    output var logic o_force_pm   // Set Link Function: Force_LinkPM_Accept
);


    localparam int unsigned US_CLKS = CLK_HZ / 1_000_000;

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

    // U0 as seen by this module: one clock behind the LTSSM so that the cycle
    // carrying i_u0_entry still runs the "outside U0" initialisation
    logic in_u0;
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            in_u0 <= 0;
        end else begin
            in_u0 <= i_in_u0;
        end
    end

    // ---------------------------------------------------------------- link command queue
    // Up to three commands can be queued per clock (slot a: LGOOD/LBAD/LUP,
    // slot b: LCRD, slot c: LRTY/LXU/LAU); the framer drains one per 2 clocks.
    logic [11-1:0] lcq     [8];
    logic [3-1:0]  lcq_wr     ;
    logic [3-1:0]  lcq_rd     ;
    logic [4-1:0]  lcq_cnt    ;
    logic          push_a     ;
    logic          push_b     ;
    logic          push_c     ;
    logic [11-1:0] lc_a       ;
    logic [11-1:0] lc_b       ;
    logic [11-1:0] lc_c       ;
    logic          lcq_pop    ;

    always_comb o_lc_valid = lcq_cnt != 0 && in_u0;
    always_comb o_lc_word  = lcq[lcq_rd];
    always_comb lcq_pop    = o_lc_valid && i_lc_ready;

    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            lcq_wr  <= 0;
            lcq_rd  <= 0;
            lcq_cnt <= 0;
        end else if (!in_u0) begin
            lcq_wr  <= 0;
            lcq_rd  <= 0;
            lcq_cnt <= 0;
        end else begin
            logic [3-1:0] w;
            logic [4-1:0] n;
            w = lcq_wr;
            n = lcq_cnt;
            if (push_a) begin
                lcq[w] <= lc_a;
                w      =  w + 1;
                n      =  n + 1;
            end
            if (push_b) begin
                lcq[w] <= lc_b;
                w      =  w + 1;
                n      =  n + 1;
            end
            if (push_c) begin
                lcq[w] <= lc_c;
                w      =  w + 1;
                n      =  n + 1;
            end
            if (lcq_pop) begin
                lcq_rd <= lcq_rd + 1;
                n      =  n - 1;
            end
            lcq_wr  <= w;
            lcq_cnt <= n;
        end
    end

    // ---------------------------------------------------------------- Tx header buffer (4 entries, in order)
    logic [96-1:0] txb_hdr  [4];
    logic          txb_dpp  [4];
    logic [11-1:0] txb_len  [4];
    logic [13-1:0] txb_base [4];
    logic [3-1:0]  txb_hsn  [4];
    logic [2-1:0]  txb_head    ; // oldest unacknowledged
    logic [3-1:0]  txb_cnt     ; // entries (0..4)
    logic [3-1:0]  txb_sent    ; // entries handed to the framer since (re)start (<= txb_cnt)
    logic [2-1:0]  txb_next    ; // = head + sent
    always_comb txb_next = txb_head + txb_sent[1:0];

    // ---------------------------------------------------------------- link state
    logic [3-1:0]  tx_hsn       ;
    logic [3-1:0]  ack_hsn      ;
    logic [3-1:0]  rx_hsn       ;
    logic [3-1:0]  remote_credit;
    logic [2-1:0]  tx_cred_idx  ; // next LCRD_x letter we send
    logic [2-1:0]  rx_cred_idx  ; // next LCRD_x letter we expect
    logic          adv_rx       ; // partner's LGOOD_n advertisement received
    logic          cred_rx      ; // at least one LCRD_x received since U0 entry
    logic [3-1:0]  adv_cnt      ; // advertisement progress: 0 none, 1 LGOOD+LCRD_A, 2..4 LCRD_B..D queued
    logic          ignore_hp    ; // after LBAD until LRTY
    logic [2-1:0]  lbad_cnt     ;
    logic          retry        ; // LRTY queued, resend unacknowledged entries
    logic          lau_sent     ;
    logic          go_u3        ;
    logic [4-1:0]  pending_us   ; // PENDING_HP_TIMER (10 us)
    logic          pending_on   ;
    logic [2-1:0]  pending_tmo  ; // consecutive PENDING_HP_TIMER expiries
    logic [13-1:0] credit_us    ; // CREDIT_HP_TIMER (5 ms)
    logic          credit_on    ;
    logic [4-1:0]  u0l_us       ; // tU0LTimeout (10 us)
    logic [10-1:0] u0rec_us     ; // tU0RecoveryTimeout (1 ms)
    logic [4-1:0]  pm_us        ; // PM_ENTRY_TIMER (8 us)
    logic [11-1:0] portcfg_us   ;
    logic          portcfg_wait ;
    logic          configured   ;
    logic          force_pm     ;
    logic [2-1:0]  lmp_req      ; // 1: Port Capability, 2: Port Configuration Response
    logic          go_recovery  ;
    logic          go_inactive  ;
    logic          go_disabled  ;

    always_comb o_go_recovery = go_recovery;
    always_comb o_go_u3       = go_u3;
    always_comb o_go_inactive = go_inactive;
    always_comb o_go_disabled = go_disabled;
    always_comb o_configured  = configured;
    always_comb o_force_pm    = force_pm;
    always_comb o_tx_hp_idle  = txb_cnt == 0 && !i_tx_hp_valid && lmp_req == 0;

    // ---------------------------------------------------------------- transmit side
    // A header packet may be handed to the framer when the partner advertised
    // and credits remain. New requests are queued into the Tx buffer first.
    logic can_send;
    always_comb can_send = in_u0 && adv_rx && cred_rx && remote_credit != 0;

    logic         hp_present; // an entry is being offered to the framer
    logic [3-1:0] txb_unsent; // entries queued but not yet transmitted
    always_comb txb_unsent = txb_cnt - txb_sent;

    // link commands (including a just-queued LRTY) always go first
    always_comb hp_present = in_u0 && lcq_cnt == 0 && !push_a && !push_b && !push_c && txb_unsent != 0
        && (retry || can_send);
    always_comb o_hp_valid    = hp_present;
    always_comb o_hp_hdr      = txb_hdr[txb_next];
    always_comb o_hp_lcw      = {8'h0, txb_hsn[txb_next]};
    always_comb o_hp_dpp      = txb_dpp[txb_next];
    always_comb o_hp_dpp_len  = txb_len[txb_next];
    always_comb o_hp_dpp_base = txb_base[txb_next];

    logic hp_accept;
    always_comb hp_accept = hp_present && i_hp_ready;

    // queue acceptance: internal LMP first, then the protocol layer
    logic queue_room   ;
    always_comb queue_room    = in_u0 && txb_cnt != 4 && !retry && adv_cnt == 4;
    always_comb o_tx_hp_ready = queue_room && lmp_req == 0 && i_tx_hp_valid;

    function automatic logic [96-1:0] lmp_port_capability() ;
        return {32'h0, 32'h0002_0004, 32'h0000_0280};
    endfunction
    function automatic logic [96-1:0] lmp_port_config_response() ;
        return {32'h0, 32'h0, 32'h0000_02C0};
    endfunction

    // ---------------------------------------------------------------- main control
    always_ff @ (posedge i_clk) begin
        if (i_rst) begin
            txb_head      <= 0;
            txb_cnt       <= 0;
            txb_sent      <= 0;
            tx_hsn        <= 0;
            ack_hsn       <= 0;
            rx_hsn        <= 0;
            remote_credit <= 0;
            tx_cred_idx   <= 0;
            rx_cred_idx   <= 0;
            adv_rx        <= 0;
            cred_rx       <= 0;
            adv_cnt       <= 0;
            ignore_hp     <= 0;
            lbad_cnt      <= 0;
            retry         <= 0;
            lau_sent      <= 0;
            go_u3         <= 0;
            pending_us    <= 0;
            pending_on    <= 0;
            pending_tmo   <= 0;
            credit_us     <= 0;
            credit_on     <= 0;
            u0l_us        <= 0;
            u0rec_us      <= 0;
            pm_us         <= 0;
            portcfg_us    <= 0;
            portcfg_wait  <= 0;
            configured    <= 0;
            force_pm      <= 0;
            lmp_req       <= 0;
            go_recovery   <= 0;
            go_inactive   <= 0;
            go_disabled   <= 0;
            push_a        <= 0;
            push_b        <= 0;
            push_c        <= 0;
            lc_a          <= 0;
            lc_b          <= 0;
            lc_c          <= 0;
            o_rx_hp_valid <= 0;
            o_rx_hp_hdr   <= 0;
        end else begin
            logic [3-1:0]  cnt ;
            logic [2-1:0]  head;
            logic [3-1:0]  sent;
            logic          pa  ;
            logic          pb  ;
            logic          pc  ;
            logic [11-1:0] la  ;
            logic [11-1:0] lb  ;
            logic [11-1:0] lc  ;
            cnt  = txb_cnt;
            head = txb_head;
            sent = txb_sent;
            pa   = 0;
            pb   = 0;
            pc   = 0;
            la   = 0;
            lb   = 0;
            lc   = 0;

            o_rx_hp_valid <= 0;
            go_recovery   <= 0;
            go_inactive   <= 0;
            go_disabled   <= 0;

            if (!in_u0) begin
                // outside U0: hold state; counters reset on U0 entry
                adv_rx       <= 0;
                cred_rx      <= 0;
                adv_cnt      <= 0;
                ignore_hp    <= 0;
                lbad_cnt     <= 0;
                retry        <= 0;
                lau_sent     <= 0;
                go_u3        <= 0;
                pending_on   <= 0;
                credit_on    <= 0;
                portcfg_wait <= 0;
                lmp_req      <= 0;
                sent         =  0; // everything unacknowledged will be retransmitted
                if (i_u0_entry) begin
                    remote_credit <= 0;
                    tx_cred_idx   <= 0;
                    rx_cred_idx   <= 0;
                    u0l_us        <= 0;
                    u0rec_us      <= 0;
                    pending_tmo   <= ((i_from_recovery) ? ( pending_tmo ) : ( 0 ));
                    if (!i_from_recovery) begin
                        tx_hsn     <= 0;
                        rx_hsn     <= 0;
                        cnt        =  0;
                        head       =  0;
                        configured <= 0;
                    end
                end
            end else begin
                // ---- advertisement right after U0 entry: LGOOD_(rx_hsn-1), LCRD_A..D
                if (adv_cnt == 0) begin
                    logic [3-1:0] hm1        ;
                    hm1         =  rx_hsn - 1;
                    pa          =  1;
                    la          =  LC_LGOOD + {8'h0, hm1};
                    pb          =  1;
                    lb          =  LC_LCRD + 0;
                    adv_cnt     <= 1;
                    tx_cred_idx <= 1;
                    pending_on  <= 1;
                    pending_us  <= 0;
                    credit_on   <= 1;
                    credit_us   <= 0;
                    if (!configured) begin
                        lmp_req      <= 1;
                        portcfg_wait <= 1;
                        portcfg_us   <= 0;
                    end
                end else if (adv_cnt < 4) begin
                    pb          =  1;
                    lb          =  LC_LCRD + {9'h0, tx_cred_idx};
                    tx_cred_idx <= tx_cred_idx + 1;
                    adv_cnt     <= adv_cnt + 1;
                end

                // ---- timers
                if (tick_us) begin
                    if (pending_on && pending_us != 15) begin
                        pending_us <= pending_us + 1;
                    end
                    if (credit_on && credit_us != 13'h1FFF) begin
                        credit_us <= credit_us + 1;
                    end
                    if (u0l_us != 15) begin
                        u0l_us <= u0l_us + 1;
                    end
                    if (u0rec_us != 10'h3FF) begin
                        u0rec_us <= u0rec_us + 1;
                    end
                    if (lau_sent && pm_us != 15) begin
                        pm_us <= pm_us + 1;
                    end
                    if (portcfg_wait && portcfg_us != 11'h7FF) begin
                        portcfg_us <= portcfg_us + 1;
                    end
                end
                if (i_tx_busy || lcq_pop || hp_accept) begin
                    u0l_us <= 0;
                end
                if (u0l_us >= 10 && lcq_cnt == 0 && !pa) begin
                    pa     =  1;
                    la     =  LC_LUP;
                    u0l_us <= 0;
                end
                if (u0rec_us >= 1000) begin
                    go_recovery <= 1;
                    u0rec_us    <= 0;
                end
                if (pending_on && pending_us >= 10) begin
                    pending_on <= 0;
                    if (pending_tmo == 3) begin
                        go_inactive <= 1;
                    end else begin
                        pending_tmo <= pending_tmo + 1;
                        go_recovery <= 1;
                    end
                end
                if (credit_on && credit_us >= 5000) begin
                    credit_on   <= 0;
                    go_recovery <= 1;
                end
                if (lau_sent && pm_us >= 8) begin
                    go_u3 <= 1;
                end
                if (portcfg_wait && portcfg_us >= 11'(PORTCFG_US)) begin
                    portcfg_wait <= 0;
                    go_disabled  <= 1;
                end

                // ---- framer handed an entry
                if (hp_accept) begin
                    sent = sent + 1;
                    if (!retry) begin
                        remote_credit <= remote_credit - 1;
                    end
                    if (!pending_on) begin
                        pending_on <= 1;
                        pending_us <= 0;
                    end
                    credit_on <= 1;
                    if (retry && sent == cnt) begin
                        retry <= 0;
                    end
                end

                // ---- received link command
                if (i_lc_valid) begin
                    u0rec_us <= 0;
                    if (i_lc_word[10:3] == 8'h00) begin
                        // LGOOD_n
                        logic [3-1:0] ng ;
                        logic [3-1:0] ngp;
                        ng  = i_lc_word[2:0];
                        ngp = ng + 1;
                        if (!adv_rx) begin
                            adv_rx  <= 1;
                            ack_hsn <= ngp;
                            // after Recovery: drop entries the partner already received,
                            // the rest is retransmitted
                            if (i_from_recovery) begin
                                // entries carry consecutive HSNs, so the number already
                                // received by the partner is (ngp - head HSN) mod 8, capped
                                logic [3-1:0] drop;
                                drop = ngp - txb_hsn[head];
                                if (drop > cnt) begin
                                    drop = cnt;
                                end
                                head = head + drop[1:0];
                                cnt  = cnt - drop;
                                sent = 0;
                                if (cnt != 0) begin
                                    retry <= 1;
                                end
                            end
                            pending_on <= cnt != 0;
                            pending_us <= 0;
                        end else if (ng == ack_hsn && cnt != 0 && sent != 0) begin
                            head        =  head + 1;
                            cnt         =  cnt - 1;
                            sent        =  sent - 1;
                            ack_hsn     <= ack_hsn + 1;
                            pending_tmo <= 0;
                            if (cnt == 0) begin
                                pending_on <= 0;
                            end else begin
                                pending_us <= 0;
                            end
                        end else begin
                            go_recovery <= 1;
                        end
                    end else if (i_lc_word[10:2] == 9'h020) begin
                        // LCRD_x
                        if (i_lc_word[1:0] == rx_cred_idx) begin
                            rx_cred_idx <= rx_cred_idx + 1;
                            cred_rx     <= 1;
                            if (remote_credit != 4) begin
                                remote_credit <= remote_credit + 1;
                            end
                            credit_us <= 0;
                            credit_on <= remote_credit != 3; // < 4 after increment
                        end else begin
                            go_recovery <= 1;
                        end
                    end else if (i_lc_word == LC_LBAD) begin
                        if (!retry) begin
                            retry <= 1;
                            sent  =  0;
                            pc    =  1;
                            lc    =  LC_LRTY;
                        end
                    end else if (i_lc_word == LC_LRTY) begin
                        ignore_hp <= 0;
                    end else if (i_lc_word == LC_LGO_U1 || i_lc_word == LC_LGO_U2) begin
                        pc = 1;
                        lc = LC_LXU;
                    end else if (i_lc_word == LC_LGO_U3) begin
                        pc       =  1;
                        lc       =  LC_LAU;
                        lau_sent <= 1;
                        pm_us    <= 0;
                    end else if (i_lc_word == LC_LPMA) begin
                        if (lau_sent) begin
                            go_u3 <= 1;
                        end
                    end
                end

                // ---- received header packet
                if (i_hp_valid) begin
                    u0rec_us <= 0;
                    if (!i_hp_crc_ok) begin
                        if (!ignore_hp) begin
                            if (lbad_cnt == 2) begin
                                go_recovery <= 1;
                            end else begin
                                lbad_cnt  <= lbad_cnt + 1;
                                ignore_hp <= 1;
                                pa        =  1;
                                la        =  LC_LBAD;
                            end
                        end
                    end else if (ignore_hp) begin
                        // dropped until LRTY
                    end else if (i_hp_lcw[2:0] != rx_hsn) begin
                        go_recovery <= 1;
                    end else begin
                        lbad_cnt <= 0;
                        pa       =  1;
                        la       =  LC_LGOOD + {8'h0, rx_hsn};
                        rx_hsn   <= rx_hsn + 1;
                        // credit returned right away (our Rx buffers never run out)
                        pb          =  1;
                        lb          =  LC_LCRD + {9'h0, tx_cred_idx};
                        tx_cred_idx <= tx_cred_idx + 1;
                        if (i_hp_hdr[4:0] == PKT_LMP) begin
                            case (i_hp_hdr[8:5])
                                4'b0001: force_pm <= i_hp_hdr[10]; // Set Link Function bit 1
                                4'b0100: begin
                                end // Port Capability
                                4'b0101: begin
                                    // Port Configuration: answer, done
                                    lmp_req      <= 2;
                                    configured   <= 1;
                                    portcfg_wait <= 0;
                                end
                                default: begin
                                end
                            endcase
                        end else begin
                            o_rx_hp_valid <= 1;
                            o_rx_hp_hdr   <= i_hp_hdr;
                        end
                    end
                end

                // ---- queue new header packets into the Tx buffer
                if (queue_room && lmp_req != 0) begin
                    logic [2-1:0] w          ;
                    w           =  txb_head + txb_cnt[1:0]; // free slot from the registered state (a pop this clock only moves head)
                    txb_hdr[w]  <= ((lmp_req == 1) ? ( lmp_port_capability() ) : ( lmp_port_config_response() ));
                    txb_dpp[w]  <= 0;
                    txb_len[w]  <= 0;
                    txb_base[w] <= 0;
                    txb_hsn[w]  <= tx_hsn;
                    tx_hsn      <= tx_hsn + 1;
                    cnt         =  cnt + 1;
                    lmp_req     <= 0;
                end else if (o_tx_hp_ready) begin
                    logic [2-1:0] w          ;
                    w           =  txb_head + txb_cnt[1:0]; // free slot from the registered state (a pop this clock only moves head)
                    txb_hdr[w]  <= i_tx_hp_hdr;
                    txb_dpp[w]  <= i_tx_dpp;
                    txb_len[w]  <= i_tx_dpp_len;
                    txb_base[w] <= i_tx_dpp_base;
                    txb_hsn[w]  <= tx_hsn;
                    tx_hsn      <= tx_hsn + 1;
                    cnt         =  cnt + 1;
                end
            end

            txb_head <= head;
            txb_cnt  <= cnt;
            txb_sent <= sent;
            push_a   <= pa;
            push_b   <= pb;
            push_c   <= pc;
            lc_a     <= la;
            lc_b     <= lb;
            lc_c     <= lc;
        end
    end
endmodule
