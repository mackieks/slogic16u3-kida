// SPDX-License-Identifier: BSL-1.0
// Copyright Kenta Ida 2026.
// Distributed under the Boost Software License, Version 1.0.
//    (See accompanying file LICENSE_1_0.txt or copy at
//          https://www.boost.org/LICENSE_1_0.txt)
/**
 * @file usb3_pkg.veryl
 * @brief Constants and bit-exact helper functions for the USB 3.2 Gen1
 *        (SuperSpeed, 5 Gbps, x1) link layer.
 *
 * References are to USB 3.2 Rev 1.1 (doc/spec_notes.md has the digest).
 *
 * CRC conventions (7.2.1.1.2, 7.2.1.1.3, 7.2.1.2.2): all three CRCs feed
 * byte 0 bit 0 first, start from all ones, complement the remainder and
 * map remainder bit i to field bit (W-1-i). With the register kept in
 * reflected form (shift right, reflected polynomial) that is exactly
 * "field = ~reg", so the helpers below keep reflected registers:
 *   CRC-16: poly 0x100B  -> reflected 0xD008, init 0xFFFF
 *   CRC-32: poly 0x04C11DB7 -> reflected 0xEDB88320, init 0xFFFFFFFF
 *   CRC-5 : poly 0x05    -> reflected 0x14,   init 0x1F
 * The field is transmitted little-endian (byte 0 = field[7:0]).
 * test/usb3_ref.py is the Python model these were checked against.
 */
package usb3_pkg;
    // K-codes (Table 6-2 / Appendix A)
    localparam logic [8-1:0] K_SKP = 8'h3C; // K28.1 clock compensation
    localparam logic [8-1:0] K_SDP = 8'h5C; // K28.2 start of DPP
    localparam logic [8-1:0] K_EDB = 8'h7C; // K28.3 end bad (DPPABORT)
    localparam logic [8-1:0] K_SUB = 8'h9C; // K28.4 decode error substitute
    localparam logic [8-1:0] K_COM = 8'hBC; // K28.5 comma
    localparam logic [8-1:0] K_SHP = 8'hFB; // K27.7 start header packet
    localparam logic [8-1:0] K_END = 8'hFD; // K29.7 end of DPP
    localparam logic [8-1:0] K_SLC = 8'hFE; // K30.7 start link command
    localparam logic [8-1:0] K_EPF = 8'hF7; // K23.7 end packet framing

    // Training set data symbols
    localparam logic [8-1:0] D10_2 = 8'h4A; // TS1 / TSEQ filler
    localparam logic [8-1:0] D5_2  = 8'h45; // TS2 filler
    localparam logic [8-1:0] D21_5 = 8'hB5; // D10.2 seen with inverted polarity

    // Link command words, bits [10:0] (Table 7-4)
    localparam logic [11-1:0] LC_LGOOD  = 11'h000; // + n (0..7)
    localparam logic [11-1:0] LC_LCRD   = 11'h080; // + x (0..3 = A..D)
    localparam logic [11-1:0] LC_LRTY   = 11'h100;
    localparam logic [11-1:0] LC_LBAD   = 11'h180;
    localparam logic [11-1:0] LC_LGO_U1 = 11'h201;
    localparam logic [11-1:0] LC_LGO_U2 = 11'h202;
    localparam logic [11-1:0] LC_LGO_U3 = 11'h203;
    localparam logic [11-1:0] LC_LAU    = 11'h280;
    localparam logic [11-1:0] LC_LXU    = 11'h300;
    localparam logic [11-1:0] LC_LPMA   = 11'h380;
    localparam logic [11-1:0] LC_LUP    = 11'h400;
    localparam logic [11-1:0] LC_LDN    = 11'h580;

    // Header packet types (Table 8-1, DW0[4:0])
    localparam logic [5-1:0] PKT_LMP = 5'b00000;
    localparam logic [5-1:0] PKT_TP  = 5'b00100;
    localparam logic [5-1:0] PKT_DP  = 5'b01000;
    localparam logic [5-1:0] PKT_ITP = 5'b01100;

    localparam logic [16-1:0] LFSR_INIT = 16'hFFFF;

    // Symbol class bits precomputed at the receive FIFO input (keeps the
    // parser's ordered-set detection off the K-code comparators)
    localparam int unsigned CLS_COM  = 0;
    localparam int unsigned CLS_SHP  = 1;
    localparam int unsigned CLS_SLC  = 2;
    localparam int unsigned CLS_SDP  = 3;
    localparam int unsigned CLS_END  = 4;
    localparam int unsigned CLS_SKP  = 5; // K28.1 (left in the stream; neutral for idle counting)
    localparam int unsigned CLS_EPF  = 6;
    localparam int unsigned CLS_IDLE = 7; // descrambled D0.0

    function automatic logic [8-1:0] sym_class(
        input var logic         k   ,
        input var logic [8-1:0] raw ,
        input var logic [8-1:0] desc
    ) ;
        logic [8-1:0] c          ;
        c           = 0;
        c[CLS_COM]  = k && raw == K_COM;
        c[CLS_SHP]  = k && raw == K_SHP;
        c[CLS_SLC]  = k && raw == K_SLC;
        c[CLS_SDP]  = k && raw == K_SDP;
        c[CLS_END]  = k && raw == K_END;
        c[CLS_SKP]  = k && raw == K_SKP;
        c[CLS_EPF]  = k && raw == K_EPF;
        c[CLS_IDLE] = !k && desc == 8'h00;
        return c;
    endfunction

    /// Advance the x^16+x^5+x^4+x^3+1 LFSR by 8 serial shifts (Appendix B).
    function automatic logic [16-1:0] lfsr_adv8(
        input var logic [16-1:0] b
    ) ;
        logic [16-1:0] o    ;
        o[0]  = b[8];
        o[1]  = b[9];
        o[2]  = b[10];
        o[3]  = b[11] ^ b[8];
        o[4]  = b[12] ^ b[9] ^ b[8];
        o[5]  = b[13] ^ b[10] ^ b[9] ^ b[8];
        o[6]  = b[14] ^ b[11] ^ b[10] ^ b[9];
        o[7]  = b[15] ^ b[12] ^ b[11] ^ b[10];
        o[8]  = b[0] ^ b[13] ^ b[12] ^ b[11];
        o[9]  = b[1] ^ b[14] ^ b[13] ^ b[12];
        o[10] = b[2] ^ b[15] ^ b[14] ^ b[13];
        o[11] = b[3] ^ b[15] ^ b[14];
        o[12] = b[4] ^ b[15];
        o[13] = b[5];
        o[14] = b[6];
        o[15] = b[7];
        return o;
    endfunction

    /// Scrambling mask for one byte: data bit i is XORed with LFSR bit 15-i.
    function automatic logic [8-1:0] lfsr_mask(
        input var logic [16-1:0] l
    ) ;
        return {l[8], l[9], l[10], l[11], l[12], l[13], l[14], l[15]};
    endfunction

    /// One byte through the reflected CRC-16 register (poly 0x100B).
    function automatic logic [16-1:0] crc16_byte(
        input var logic [16-1:0] crc,
        input var logic [8-1:0]  d  
    ) ;
        logic [16-1:0] r;
        r = crc ^ {8'h00, d};
        for (int i = 0; i < 8; i++) begin
            r = ((r[0]) ? ( ({1'b0, r[15:1]} ^ 16'hD008) ) : ( {1'b0, r[15:1]} ));
        end
        return r;
    endfunction

    /// One byte through the reflected CRC-32 register (poly 0x04C11DB7).
    function automatic logic [32-1:0] crc32_byte(
        input var logic [32-1:0] crc,
        input var logic [8-1:0]  d  
    ) ;
        logic [32-1:0] r;
        r = crc ^ {24'h0, d};
        for (int i = 0; i < 8; i++) begin
            r = ((r[0]) ? ( ({1'b0, r[31:1]} ^ 32'hEDB88320) ) : ( {1'b0, r[31:1]} ));
        end
        return r;
    endfunction

    /// CRC-5 field (bits [15:11] of a link control / link command word) over
    /// the 11 information bits, bit 0 first. Returned value bit 0 maps to
    /// word bit 11 (7.2.1.1.3).
    function automatic logic [5-1:0] crc5_11(
        input var logic [11-1:0] v
    ) ;
        logic [5-1:0] r;
        r = 5'h1F;
        for (int i = 0; i < 11; i++) begin
            r = (((r[0] ^ v[i])) ? ( ({1'b0, r[4:1]} ^ 5'h14) ) : ( {1'b0, r[4:1]} ));
        end
        return ~r;
    endfunction

    /// Build a 16-bit link control / link command word from 11 information bits.
    function automatic logic [16-1:0] lcw_make(
        input var logic [11-1:0] v
    ) ;
        return {crc5_11(v), v};
    endfunction

    /// CRC-5 check of a received 16-bit word.
    function automatic logic lcw_ok(
        input var logic [16-1:0] w
    ) ;
        return w[15:11] == crc5_11(w[10:0]);
    endfunction
endpackage
