// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Choose a slice QP and one QP per macroblock row to control the mean byte rate.
// A virtual buffer receives the complete coded picture and drains set_mean bytes per
// picture interval. A separate signed balance tracks bytes above the IDR and P targets.
// Buffer space and balance determine the picture budget. The last picture of each type
// supplies a starting QP, a byte count and an estimate of bytes outside macroblock reports.
//
// A microprogram shares a 30-bit arithmetic logic unit (ALU) between setup, row decisions
// and the picture update. Each instruction can store the current accumulator (ACC)
// in the register file (RF) while the ALU computes its next value.
// Separate counters track reported bits, planned bits and actual bytes.
//
// Wait for update_done after reset or a picture, then pulse pic_start. Hold picture
// type and settings through start_ready, when slice_qp is valid. The setup includes seven
// clocks per omitted picture with a previous rate and 35 division steps of five clocks.
// Pictures with a constant QP do not start the controller and leave its state unchanged.
//
// Accept macroblocks in raster order only with start_ready and mb_qp_valid high.
// Pulse mb_accept on each acceptance. Report header and texture
// bits once per accepted macroblock with its raster index. There is no report stall.
// Row r uses the first max(0, r*W_MBS - 4) reports in raster order. With the plan
// and preceding row accounting ready, the 14-instruction decision makes the QP usable
// 16 clocks after the last required report, or later if the previous row is unfinished.
//
// Pulse au_done with or after the last byte, after the final acceptance. The controller
// waits for all reports before finishing the update. rc_reset abandons the picture and
// clears feedback history while retaining the peak and event counts.

`default_nettype none

module rate_ctrl #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    localparam int LAG   = 4,
    localparam int D_MIN_SHIFT = 1,
    localparam int MB_IDX_W = (W_MBS * H_MBS > 1) ? $clog2(W_MBS * H_MBS) : 1
) (
    input  wire                clk,
    input  wire                rst,
    input  wire                rc_reset,
    // Picture type, gap, byte targets and QP bounds for setup.
    input  wire                pic_start,
    input  wire                pic_is_idr,
    input  wire [7:0]          pic_gap,         // camera frames not coded before this picture
    input  wire [23:0]         set_mean, set_p_target, set_idr_target, set_buf,
    input  wire [5:0]          set_qp_min, set_qp_max,
    input  wire [5:0]          init_qp,
    output logic               start_ready,
    output logic [5:0]         slice_qp,
    // QP for the next acceptance and one indexed bit report per macroblock.
    input  wire                mb_accept,
    output logic [5:0]         mb_qp,
    output logic               mb_qp_valid,
    input  wire                stats_valid,
    input  wire [MB_IDX_W-1:0] stats_mb_idx,
    input  wire [15:0]         stats_bits_header, stats_bits_texture,
    // Pulse au_byte for each Annex B byte, including headers and emulation prevention.
    input  wire                au_byte,
    input  wire                au_done,
    output logic               update_done,
    // st_clear resets the peak fullness and the three event counters.
    input  wire                st_clear,
    output logic [23:0]        st_f, st_f_hwm, st_pic_bytes, st_target,
    output logic [5:0]         st_start_qp, st_qp_lo, st_qp_hi,
    output logic [15:0]        st_rows_at_max, st_guard, st_overflow
);

    // ---- Feedback constants ----
    // Shifts specify fractions of the target or capacity. The initial allowances
    // for bytes outside the macroblock reports differ between IDR and P pictures.
    localparam int K_SHIFT            = 2;
    localparam int TARGET_FLOOR_SHIFT = 3;
    localparam int D_MAX_SHIFT        = 0;
    localparam int RESERVE_SHIFT      = 1;
    localparam int GUARD_SHIFT        = 2;
    localparam int GUARD_STEP         = 4;
    localparam int UNCOUNTED_IDR      = 64;
    localparam int UNCOUNTED_P        = 512;
    localparam int IDR_FLOOR_OFFSET   = 0;
    localparam bit IDR_FLOOR_EN       = 1'b1;
    // Avoid accumulating credit for omitted pictures and for P pictures below
    // target at minimum QP.
    localparam bit NO_IDLE_CREDIT     = 1'b1;
    // Step entries give a budget shift and the signed QP adjustment.
    localparam int STEP_N             = 4;
    localparam int STEP_SH [STEP_N]   = '{1, 2, 0, 1};
    localparam int STEP_ST [STEP_N]   = '{2, 1, -2, -1};
    // START_F = -1 selects a shifted size. Other entries compare against the size
    // plus or minus a fraction. START_C gives the signed QP correction.
    localparam int START_N            = 8;
    localparam int START_B [START_N]  = '{2, 1, 0, 0, 2, 1, 0, 0};
    localparam int START_F [START_N]  = '{-1, -1, 2, 3, -1, -1, 2, 3};
    localparam int START_C [START_N]  = '{12, 6, 3, 1, -12, -6, -2, -1};
    localparam int BYTES_MAX   = 32'hFFFFFF;
    localparam int S_BITS      = 28;
    localparam int S_MAX       = (1 << S_BITS) - 1;
    localparam int PLAN_FRAC   = 8;
    localparam int QP_LOWEST   = 20;
    localparam int QP_HIGHEST  = 51;

    // ---- Report intervals and arithmetic widths ----
    // The first decision with feedback needs SEG0 reports. Each later decision
    // consumes a row's worth. Retain enough segments for the reporting delay.
    localparam int NMB    = W_MBS * H_MBS;
    localparam int AW     = 30;                         // ALU / register-file width
    localparam int NSEG   = 1 + (LAG + W_MBS - 1) / W_MBS;
    localparam int R0     = (LAG + W_MBS) / W_MBS;      // first row with feedback
    localparam int SEG0   = W_MBS * R0 - LAG;           // size of the first counted segment
    // After the final normal decision, one row plus LAG reports remain to be counted.
    localparam int LASTSZ = W_MBS + LAG - (NSEG - 1) * W_MBS;
    localparam int SEGW   = $clog2(W_MBS * 131070 + 1); // one segment's bit sum
    localparam int CW     = $clog2(W_MBS + 1);
    // Keep a sign bit for distances from the segment boundary. Only indices within
    // the ring and reporting delay need to be distinguished across a counter wrap.
    localparam int BW     = $clog2(NSEG * W_MBS + LAG + 1) + 1;
    localparam int RDW    = $clog2(H_MBS + 2);
    localparam int COLW   = (W_MBS > 1) ? $clog2(W_MBS) : 1;
    localparam longint QFP_MAX = (64'd2048 * 64'd16777215) / 64'(NMB);
    localparam int QW     = $clog2(QFP_MAX + 1);        // Q_FP width (24 at 80x45)
    localparam int QSW    = (QW > 6) ? QW : 6;
    localparam int PW     = 35;                         // bit budget with eight fractional bits
    localparam int TPW    = 27;                         // up to 24 bits of bytes times eight
    localparam int QITER  = TPW + PLAN_FRAC;
    localparam int SQW    = $clog2(103 * H_MBS + 1);    // 2*sum(ROW_QP) + H_MBS
    localparam int TPF    = TARGET_FLOOR_SHIFT - 3;

    // The picture update counts the complete segments left and then the remainder of LASTSZ reports.
    localparam int E_NW   = NSEG - 1;

    // Check that the largest sum and the segment layout fit the datapath. The report total saturates
    // at S_BITS after each segment. The guard adds up to eight times a buffer size to it.
    if ((64'd1 << S_BITS) + 64'(W_MBS) * 64'd131070 >= 64'd1 << (AW - 1) ||
        (64'd1 << S_BITS) + 64'd8 * 64'(BYTES_MAX) >= 64'd1 << (AW - 1)) begin : g_err_sum
        $fatal(1, "rate_ctrl: a row of %0d macroblocks is too wide for the 30-bit datapath", W_MBS);
    end
    if (NSEG > 32) begin : g_err_lag
        $fatal(1, "rate_ctrl: more than 32 statistics segments required");
    end
    // The rows before the first one with feedback use the starting QP. At least one row must follow.
    if (H_MBS <= R0) begin : g_err_end
        $fatal(1, "rate_ctrl: picture too short for feedback");
    end

    // ---- Table entries and thresholds ----
    // A nonnegative bit count cannot undershoot by more than the entire budget.
    // Omit that unreachable step and zero adjustments when assigning table codes.
    function automatic bit step_live(input int k);
        return !(STEP_ST[k] == 0 || (STEP_ST[k] < 0 && STEP_SH[k] == 0));
    endfunction
    function automatic int step_nl();
        int n; n = 0;
        for (int k = 0; k < STEP_N; k++) if (step_live(k)) n++;
        return n;
    endfunction
    function automatic int step_idx(input int j);   // table index of live entry j
        int n; n = 0;
        for (int k = 0; k < STEP_N; k++)
            if (step_live(k)) begin
                if (n == j) return k;
                n++;
            end
        return 0;
    endfunction
    function automatic int start_ns();
        int n; n = 0;
        for (int k = 0; k < START_N; k++) if (START_C[k] != 0) n++;
        return n;
    endfunction
    function automatic int start_idx(input int j);
        int n; n = 0;
        for (int k = 0; k < START_N; k++)
            if (START_C[k] != 0) begin
                if (n == j) return k;
                n++;
            end
        return 0;
    endfunction
    localparam int NL = step_nl();
    localparam int NS = start_ns();
    localparam int CB = (NL > 0) ? $clog2(NL + 1) : 1;   // step code width
    // Rows share one threshold register for each distinct nonzero shift.
    function automatic bit th_occurs(input int s);
        for (int j = 0; j < NL; j++) if (STEP_SH[step_idx(j)] == s) return 1'b1;
        return 1'b0;
    endfunction
    function automatic int th_rank(input int s);   // rank among distinct nonzero shifts < s
        int n; n = 0;
        for (int v = 1; v < s; v++) if (th_occurs(v)) n++;
        return n;
    endfunction
    localparam int NTH = th_rank(64);
    // Find the range of shifts of the previous picture size needed for the start QP.
    function automatic int ladder_max(input bit left);
        int m; m = 0;
        for (int j = 0; j < NS; j++) begin
            int k; k = start_idx(j);
            if (!left) begin
                if (START_F[k] < 0 && START_C[k] > 0 && START_B[k] > m) m = START_B[k];
                if (START_F[k] >= 0 && START_C[k] > 0 && START_B[k] > m) m = START_B[k];
                if (START_F[k] >= 0 && START_F[k] > m) m = START_F[k];
            end else begin
                if (START_C[k] < 0 && START_B[k] > m) m = START_B[k];
            end
        end
        return m;
    endfunction
    localparam int MAXR = ladder_max(1'b0);
    localparam int MAXL = ladder_max(1'b1);
    if (NL > 3 || NS > 8 || NTH > 2 || MAXR + MAXL > 7) begin : g_err_tab
        $fatal(1, "rate_ctrl: table shape outside the register-file layout");
    end

    // ---- Register file layout ----
    // Words 0..31 hold state and temporaries. The rest supply constants. F is buffer
    // fullness, D the signed byte balance, TT the nominal target, T the adjusted byte
    // budget and TP the budget in reported bits. History pairs use even addresses for
    // P pictures and odd addresses for IDR pictures. EP is the error of the last row decision,
    // written but not read.
    localparam int R_F = 0, R_D = 1, R_MEAN = 2, R_BUF = 3, R_DMIN = 4, R_DMAXW = 5,
                   R_TT = 6, R_T = 7, R_TP = 8, R_HWM = 9, R_S = 10, R_EP = 11,
                   R_NG = 12, R_ROWQP = 13, R_QMIN = 14, R_QMAX = 15, R_SUM = 16,
                   R_LO = 17, R_HI = 18, R_X = 19, R_Y = 20, R_Z = 21, R_TLO = 22,
                   R_THI = 23,
                   R_HB = 24,      // picture bytes
                   R_HQ = 26,      // rounded average row QP
                   R_HU = 28,      // unreported bytes, with defaults at 60 and 61
                   R_CORR = 32,    // code NS gives zero when no entry matches
                   R_C0 = 41,      // = R_HWM | 32 (RM_HWMZ)
                   R_CSMAX = 42, R_BM = 43,
                   R_NMB = 44,     // 45 = 2 H_MBS (RM_AVG)
                   R_CH = 46, R_C20 = 47,
                   R_STEP = 48,    // indexed by guard flag and step code
                   R_C51 = 56, R_IDR_OFFSET = 57,
                   R_TH = 30;      // half and quarter bit budgets
    localparam int R_HR   = R_LO;     // Headroom and target floor expire before row accounting.
    localparam int R_TF   = R_HI;
    localparam int R_DMAX = (D_MAX_SHIFT == 0) ? R_BUF : R_DMAXW;
    function automatic int th_addr(input int s);
        return (s == 0) ? R_TP : R_TH + th_rank(s);
    endfunction

    // ---- Microinstruction format ----
    // The ROM stores a control code, an arithmetic code and two addresses. The
    // codes expand through separate tables into the fields below before execution.
    typedef struct packed {
        // control fields
        logic [7:0] tgt;
        logic [2:0] seq;
        logic [3:0] ev;
        logic [3:0] out;
        logic       finv;
        logic [4:0] fset;
        logic [3:0] cnd;
        logic       cinv;
        logic       cx;      // the condition gates the RF write and the output load
        logic       ca;      // the condition gates the ACC write
        logic       wadj;    // write address | picture type
        logic [2:0] radj;
        // ALU fields
        logic [3:0] asel;
        logic       we;
        logic       awe;
        logic [1:0] cin;
        logic       sub;
        logic       bsh;     // B operand is RF[ra] >>> 1
        // addresses
        logic [5:0] ra;
        logic [4:0] wa;      // writable words are 0..31
    } uw_t;
    localparam int UW   = $bits(uw_t);
    localparam int SPW  = 36;                // control fields
    localparam int ALW  = 10;                // ALU fields
    localparam int NSPM = 64, SPCW = 6;      // control table entries / code width
    localparam int NALM = 32, ALCW = 5;      // ALU table entries / code width
    localparam int VW   = SPCW + ALCW + 11;  // two codes and both addresses
    localparam int ROMN = 256;
    localparam int NLBL = 24;
    localparam int LBW  = 16;                // Wide enough to detect a program exceeding ROM capacity.
    typedef logic [UW-1:0] w_t;

    // A sources
    localparam int A_ACC = 0, A_SEG = 1, A_PLAN = 2, A_AU = 3,
                   A_MEAN = 4, A_BUF = 5, A_TT = 6, A_IT = 7,
                   A_QMINP = 8, A_QMAXP = 9, A_INITQP = 10, A_QSR = 11, A_ZERO = 12;
    // read-address modifiers (OR-ed into ra)
    localparam int RM_NONE = 0, RM_TYPE = 1, RM_OTHER = 2, RM_UNC = 3, RM_STEP = 4,
                   RM_CORR = 5, RM_AVG = 6, RM_HWMZ = 7;
    // carry in
    localparam int CI_0 = 0, CI_1 = 1, CI_B = 2;
    // Conditions for branches, waits and conditional loads.
    localparam int C_PSTART = 0, C_L = 1, C_H = 2, C_O = 3, C_POS = 4, C_DECRDY = 5,
                   C_ROWGO = 6, C_HWM = 7, C_ENDP = 8, C_SEGW = 9, C_SEGL = 10,
                   C_HVT = 11, C_HVO = 12, C_FLEN = 13, C_GAPEN = 14, C_DVAVG = 15;
    // Table comparisons carry the entry number in the unused write address.
    // A successful comparison replaces the default code for no match.
    localparam int F_NONE = 0, F_L = 1, F_H = 2, F_G = 3, F_OV = 4, F_O = 5, F_SB = 6,
                   F_B = 7, F_CLRSTEP = 10, F_TINS = 11, F_TINC = 12,
                   F_IDL = 13, F_TVS = 16, F_TVC = 17;
    // F_IDL keeps the minimum-QP test true only while every check succeeds. Events drive the
    // segment and plan accumulators, divider, counters and picture handshakes.
    localparam int E_NONE = 0, E_FOLD = 1, E_PLAN = 2, E_READY = 5,
                   E_ENDFIN = 6, E_INCG = 7, E_INCM = 8, E_INCOV = 9, E_DIVQ = 10,
                   E_DIVA = 11, E_LCT = 12, E_SETVALID = 13, E_RSTDONE = 14, E_QSH = 15;
    // Loop loads take an immediate count from ra. O_MBQP copies ACC to the pending QP.
    localparam int O_NONE = 0, O_F = 1, O_HWM = 2, O_MBQP = 4, O_PB = 5,
                   O_TGT = 6, O_LO = 7, O_HI = 8;
    // sequencing
    localparam int S_JMP = 1, S_BR = 2, S_WAIT = 3, S_DJNZ = 4, S_DISP = 5;
    // labels
    localparam int L_RST0 = 0, L_IDLE = 1, L_SETUP = 2, L_G1 = 3, L_GEND = 4, L_SUSET = 5,
                   L_DL1 = 6, L_QFPC = 7, L_OTHER = 8, L_INIT = 9, L_FLOOR = 10,
                   L_CLAMPQ = 11, L_P1 = 13, L_D1 = 14, L_D8 = 15, L_TRIV = 16,
                   L_ENDW = 17, L_EF1 = 18, L_AVGC = 19, L_END = 20, L_D9 = 21,
                   L_PLAN = 22, L_MBQP = 23;

    // ---- Instruction builders ----
    // OR independent fields to combine a calculation with a store, an event and a branch.
    function automatic w_t LD(input int a, input int r);       // ACC <- A + RF[r]
        uw_t u; u = '0; u.asel = 4'(a); u.ra = 6'(r); u.awe = 1'b1; return w_t'(u);
    endfunction
    function automatic w_t LDS(input int a, input int r);      // ACC <- A - RF[r]
        uw_t u; u = '0; u.asel = 4'(a); u.ra = 6'(r); u.awe = 1'b1; u.sub = 1'b1;
        u.cin = 2'(CI_1); return w_t'(u);
    endfunction
    function automatic w_t LDM(input int a, input int r);      // ACC <- A - RF[r] - 1
        uw_t u; u = '0; u.asel = 4'(a); u.ra = 6'(r); u.awe = 1'b1; u.sub = 1'b1;
        return w_t'(u);
    endfunction
    function automatic w_t LDR(input int r);                   // ACC <- RF[r] >>> 1
        uw_t u; u = '0; u.asel = 4'(A_ZERO); u.ra = 6'(r); u.awe = 1'b1; u.bsh = 1'b1;
        return w_t'(u);
    endfunction
    // Compare without loading ACC. CLT, CGT and CGE compare ACC with the register.
    // CANG and CAGE test whether their sum is negative or nonnegative.
    function automatic w_t CMP(input int r, input int f, input bit sub, input int cin,
                               input bit inv);
        uw_t u; u = '0; u.asel = 4'(A_ACC); u.ra = 6'(r); u.sub = sub; u.cin = 2'(cin);
        u.fset = 5'(f); u.finv = inv; return w_t'(u);
    endfunction
    function automatic w_t CLT(input int r, input int f);  return CMP(r, f, 1, CI_1, 0); endfunction
    function automatic w_t CGT(input int r, input int f);  return CMP(r, f, 1, CI_0, 1); endfunction
    function automatic w_t CGE(input int r, input int f);  return CMP(r, f, 1, CI_1, 1); endfunction
    function automatic w_t CANG(input int r, input int f); return CMP(r, f, 0, CI_0, 0); endfunction
    function automatic w_t CAGE(input int r, input int f); return CMP(r, f, 0, CI_0, 1); endfunction
    function automatic w_t ST(input int r);
        uw_t u; u = '0; u.we = 1'b1; u.wa = 5'(r); return w_t'(u);
    endfunction
    function automatic w_t WAI(input int v);                   // immediate in wa (no write)
        uw_t u; u = '0; u.wa = 5'(v); return w_t'(u);
    endfunction
    function automatic w_t RAI(input int v);                   // immediate in ra
        uw_t u; u = '0; u.ra = 6'(v); return w_t'(u);
    endfunction
    function automatic w_t RADJ(input int m);
        uw_t u; u = '0; u.radj = 3'(m); return w_t'(u);
    endfunction
    function automatic w_t WADJ();
        uw_t u; u = '0; u.wadj = 1'b1; return w_t'(u);
    endfunction
    function automatic w_t CA(input int c);
        uw_t u; u = '0; u.ca = 1'b1; u.cnd = 4'(c); return w_t'(u);
    endfunction
    function automatic w_t CX(input int c);
        uw_t u; u = '0; u.cx = 1'b1; u.cnd = 4'(c); return w_t'(u);
    endfunction
    function automatic w_t CND(input int c);
        uw_t u; u = '0; u.cnd = 4'(c); return w_t'(u);
    endfunction
    function automatic w_t CINV();
        uw_t u; u = '0; u.cinv = 1'b1; return w_t'(u);
    endfunction
    function automatic w_t FS(input int f);
        uw_t u; u = '0; u.fset = 5'(f); return w_t'(u);
    endfunction
    function automatic w_t CIN(input int c);
        uw_t u; u = '0; u.cin = 2'(c); return w_t'(u);
    endfunction
    function automatic w_t EV(input int e);
        uw_t u; u = '0; u.ev = 4'(e); return w_t'(u);
    endfunction
    function automatic w_t OUT(input int o);
        uw_t u; u = '0; u.out = 4'(o); return w_t'(u);
    endfunction
    function automatic w_t SQ(input int s, input int t);
        uw_t u; u = '0; u.seq = 3'(s); u.tgt = 8'(t); return w_t'(u);
    endfunction

    // Reuse temporary words for shifted picture sizes. Shift zero reads the history directly.
    function automatic int ladder_w(input bit left, input int s);
        if (s == 0) return R_HB;
        return left ? lpool(MAXR + s - 1) : lpool(s - 1);
    endfunction
    function automatic int ladder_a(input int s);
        return (s == 0) ? RM_TYPE : RM_NONE;
    endfunction
    function automatic int lpool(input int i);
        case (i)
            0: return R_X;   1: return R_Y;   2: return R_Z;   3: return R_TLO;
            4: return R_THI; 5: return R_LO;  default: return R_HI;
        endcase
    endfunction

    // ---- Microprogram assembly ----
    // EM emits one clock of work. The first pass records label addresses with LB,
    // and the second resolves branch targets with T. A wait can repeat a word.
    `define EM(x)  begin if (pc < ROMN) pr[pc*UW +: UW] = (x); pc = pc + 1; end
    `define LB(n)  lbl[(n)*LBW +: LBW] = LBW'(pc);
    `define T(n)   int'(lin[(n)*LBW +: LBW])
    // ACC <- RF[src] >>> k (k >= 1), through RF[Z]
    `define CHAIN(src, adj, k) begin \
        `EM(LDR(src) | RADJ(adj)) \
        for (int ci = 1; ci < (k); ci++) begin `EM(ST(R_Z)) `EM(LDR(R_Z)) end \
    end
    `define CLAMP(lo, hi) begin \
        `EM(CLT(lo, F_L)) `EM(LD(A_ZERO, lo) | CA(C_L)) \
        `EM(CGT(hi, F_H)) `EM(LD(A_ZERO, hi) | CA(C_H)) \
    end
    function automatic logic [NLBL*LBW+ROMN*UW-1:0] prog(input logic [NLBL*LBW-1:0] lin);
        logic [ROMN*UW-1:0] pr;
        logic [NLBL*LBW-1:0] lbl;
        int pc, k, prev, ps, wd, gfl;
        bit acct, first;
        w_t gsg, icq;
        /* verilator lint_off WIDTHCONCAT */
        pr = '0; lbl = '0; pc = 0;
        /* verilator lint_on WIDTHCONCAT */
        // Keep the gap floor in Z. Each QP store also tests for the minimum QP
        // to identify P pictures that cannot spend their target.
        gsg = NO_IDLE_CREDIT ? FS(F_L) : '0;
        gfl = NO_IDLE_CREDIT ? R_Z : R_DMIN;
        icq = NO_IDLE_CREDIT ? CMP(R_QMIN, F_IDL, 1, CI_0, 0) : '0;
        // ---- Reset and idle ----
        // Reset clears ACC. Two stores clear fullness and balance before update_done rises.
        `LB(L_RST0)
        `EM(ST(R_F) | OUT(O_F))
        `EM(ST(R_D) | EV(E_RSTDONE) | SQ(S_JMP, `T(L_IDLE)))
        `LB(L_IDLE)                            // waits for pic_start
        `EM(CND(C_PSTART) | SQ(S_WAIT, pc))
        // ---- Gap before the picture ----
        // Skip the loop when there is no previous rate or no omitted picture.
        `LB(L_SETUP)
        `EM(LD(A_ZERO, R_D) | CND(C_GAPEN) | CINV() | SQ(S_BR, `T(L_SUSET)) | gsg)
        if (NO_IDLE_CREDIT) begin
            `EM(LD(A_ZERO, R_C0) | CA(C_L) | CINV())
            `EM(ST(R_Z) | LD(A_ZERO, R_D))
        end
        // Each omitted picture drains one previous mean from fullness and positive
        // balance. Stop at zero and preserve any credit present before the gap.
        `LB(L_G1)
        `EM(ST(R_D) | LD(A_ZERO, R_F))
        `EM(LDS(A_ACC, R_MEAN) | FS(F_L))
        `EM(LD(A_ZERO, R_C0) | CA(C_L))
        `EM(ST(R_F) | OUT(O_F) | LD(A_ZERO, R_D))
        `EM(LDS(A_ACC, R_MEAN))
        `EM(CLT(gfl, F_L))
        `EM(LD(A_ZERO, gfl) | CA(C_L) | SQ(S_DJNZ, `T(L_G1)))
        `LB(L_GEND)
        `EM(ST(R_D))
        // ---- Picture budget ----
        // Load this picture's drain rate and capacity after accounting for the gap.
        `LB(L_SUSET)
        `EM(LD(A_MEAN, R_C0))
        `EM(ST(R_MEAN) | LD(A_BUF, R_C0) | EV(E_SETVALID))
        `EM(ST(R_BUF))
        `CHAIN(R_BUF, RM_NONE, D_MIN_SHIFT)
        `EM(ST(R_Z))
        `EM(LDS(A_ZERO, R_Z))
        `EM(ST(R_DMIN))
        if (D_MAX_SHIFT != 0) begin
            `CHAIN(R_BUF, RM_NONE, D_MAX_SHIFT)
            `EM(ST(R_DMAXW))
        end
        // Restrict both limits to 20..51, giving the minimum priority if they cross.
        `EM(LD(A_QMINP, R_C0))
        `CLAMP(R_C20, R_C51)
        `EM(ST(R_QMIN) | LD(A_QMAXP, R_C0))
        `CLAMP(R_C20, R_C51)
        `EM(CLT(R_QMIN, F_L))
        `EM(LD(A_ZERO, R_QMIN) | CA(C_L))
        `EM(ST(R_QMAX) | LD(A_TT, R_C0))
        `EM(ST(R_TT) | LD(A_ZERO, R_D))
        // Limit balance to minus half the buffer through one full buffer.
        `CLAMP(R_DMIN, R_DMAX)
        `EM(ST(R_D))
        if (K_SHIFT > 0) begin `CHAIN(R_D, RM_NONE, K_SHIFT) end
        `EM(ST(R_X))                           // D >> K_SHIFT
        // Subtracting and adding the same target gives limits of zero and twice the target.
        `EM(LDS(A_TT, R_TT))
        `EM(ST(R_TLO) | LD(A_TT, R_TT))
        `EM(ST(R_THI))
        // Reserve half a nominal target in the buffer for size fluctuations.
        if (RESERVE_SHIFT == 0) begin
            `EM(LDS(A_BUF, R_F))
            `EM(LDS(A_ACC, R_TT))
        end else begin
            `CHAIN(R_TT, RM_NONE, RESERVE_SHIFT)
            `EM(ST(R_Z))
            `EM(LDS(A_BUF, R_F))
            `EM(LDS(A_ACC, R_Z))
        end
        `EM(ST(R_HR))
        if (TARGET_FLOOR_SHIFT == 0) begin
            `EM(LD(A_ZERO, R_TT))
        end else begin
            `CHAIN(R_TT, RM_NONE, TARGET_FLOOR_SHIFT)
        end
        `EM(ST(R_TF))
        // Correct the nominal target by a quarter of the signed balance. Cap at twice
        // the target and at headroom, then allow at least one eighth of the target.
        `EM(LDS(A_TT, R_X))
        `CLAMP(R_TLO, R_THI)
        `EM(CGT(R_HR, F_H))
        `EM(LD(A_ZERO, R_HR) | CA(C_H))
        `EM(CLT(R_TF, F_L))
        `EM(LD(A_ZERO, R_TF) | CA(C_L))
        // Subtract estimated overhead before converting bytes to bits. Reserve at
        // least one bit per budgeted byte for the reported macroblock data.
        `EM(ST(R_T) | LDS(A_ACC, R_HU) | RADJ(RM_UNC))
        for (int i = 0; i < 3; i++) begin `EM(ST(R_Z)) `EM(LD(A_ACC, R_Z)) end
        if (TPF == 0) begin
            wd = R_T;
        end else begin
            wd = R_Z;
            `EM(ST(R_Y))
            if (TPF > 0) begin
                `CHAIN(R_T, RM_NONE, TPF)
            end else begin
                `EM(LD(A_ZERO, R_T))
                for (int i = 0; i < -TPF; i++) begin `EM(ST(R_Z)) `EM(LD(A_ACC, R_Z)) end
            end
            `EM(ST(R_Z) | LD(A_ZERO, R_Y))
        end
        `EM(CLT(wd, F_L))
        `EM(LD(A_ZERO, wd) | CA(C_L))
        `EM(ST(R_TP))
        `EM(ST(R_Y))                           // dividend of Q_FP
        // Store the half and quarter budget thresholds for every row of this picture.
        prev = R_TP; ps = 0;
        for (int s = 1; s < 64; s++) begin
            if (th_occurs(s)) begin
                `CHAIN(prev, RM_NONE, s - ps)
                `EM(ST(th_addr(s)))
                prev = th_addr(s); ps = s;
            end
        end
        // Precompute a signed offset so S + NG >= 0 tests whether fullness plus
        // reported whole bytes exceeds capacity minus a quarter of capacity.
        if (GUARD_SHIFT == 0) begin
            `EM(LD(A_ZERO, R_BUF))
        end else begin
            `CHAIN(R_BUF, RM_NONE, GUARD_SHIFT)
        end
        `EM(LD(A_ACC, R_F))
        `EM(LDM(A_ACC, R_BUF))
        for (int i = 0; i < 3; i++) begin `EM(ST(R_Z)) `EM(LD(A_ACC, R_Z)) end
        `EM(ST(R_NG) | LD(A_ZERO, R_C0))
        `EM(ST(R_EP))
        `EM(ST(R_S))
        `EM(ST(R_SUM) | EV(E_DIVQ) | RAI(QITER))
        // ---- Restoring division ----
        // Five clocks per quotient bit. Save the remainder in X, shift the dividend
        // in Y and bring its high bit into the doubled remainder. Keep the subtraction
        // only if nonnegative. Divide the bit budget by the number of macroblocks
        // with eight extra shifts for the fraction. Reuse this loop for average QP.
        `LB(L_DL1)
        `EM(ST(R_X) | LD(A_ZERO, R_Y) | FS(F_B))
        `EM(LD(A_ACC, R_Y))
        `EM(ST(R_Y) | LD(A_ZERO, R_X))
        `EM(LD(A_ACC, R_X) | CIN(CI_B))
        `EM(LDS(A_ACC, R_NMB) | RADJ(RM_AVG) | CA(C_POS) | EV(E_QSH) | SQ(S_DJNZ, `T(L_DL1)))
        `EM(CND(C_DVAVG) | SQ(S_BR, `T(L_AVGC)))
        // ---- Slice and first row QP ----
        // Correct the previous average QP of this type according to how its size compares
        // with the available bytes. A smaller budget calls for coarser quantisation.
        `LB(L_QFPC)
        `EM(CND(C_HVT) | CINV() | SQ(S_BR, `T(L_OTHER)))
        // Precompute shifts of the last byte count of this type for the threshold comparisons.
        for (int s = 1; s <= MAXR; s++) begin
            if (s == 1) begin `EM(LDR(R_HB) | RADJ(RM_TYPE)) end
            else        begin `EM(LDR(ladder_w(0, s - 1))) end
            `EM(ST(ladder_w(0, s)))
        end
        if (MAXL > 0) begin
            `EM(LD(A_ZERO, R_HB) | RADJ(RM_TYPE))
            for (int s = 1; s <= MAXL; s++) begin
                if (s == 1) begin `EM(LD(A_ACC, R_HB) | RADJ(RM_TYPE)) end
                else        begin `EM(LD(A_ACC, ladder_w(1, s - 1))) end
                `EM(ST(ladder_w(1, s)))
            end
        end
        // Visit entries in reverse so the first matching entry in table order wins.
        // Compare the budget directly with a shifted size, or form the fractional
        // threshold in ACC and reverse the comparison.
        acct = 0; first = 1;
        for (int j = NS - 1; j >= 0; j--) begin
            w_t w0;
            w0 = first ? FS(F_TINC) : '0;
            first = 0;
            k = start_idx(j);
            if (START_F[k] < 0) begin
                if (!acct) begin `EM(LD(A_ZERO, R_T) | w0) w0 = '0; acct = 1; end
                if (START_C[k] > 0) begin `EM(CLT(ladder_w(0, START_B[k]), F_TVC) | WAI(j) | RADJ(ladder_a(START_B[k]))) end
                else                begin `EM(CGT(ladder_w(1, START_B[k]), F_TVC) | WAI(j) | RADJ(ladder_a(START_B[k]))) end
            end else begin
                acct = 0;
                if (START_C[k] > 0) begin
                    `EM(LD(A_ZERO, ladder_w(0, START_B[k])) | RADJ(ladder_a(START_B[k])) | w0)
                    `EM(LDS(A_ACC, ladder_w(0, START_F[k])))
                    `EM(CGT(R_T, F_TVC) | WAI(j))
                end else begin
                    `EM(LD(A_ZERO, ladder_w(1, START_B[k])) | RADJ(ladder_a(START_B[k])) | w0)
                    `EM(LD(A_ACC, ladder_w(0, START_F[k])))
                    `EM(CLT(R_T, F_TVC) | WAI(j))
                end
            end
        end
        if (NS == 0) begin `EM(FS(F_TINC)) end
        `EM(LD(A_ZERO, R_HQ) | RADJ(RM_TYPE))
        `EM(LD(A_ACC, R_CORR) | RADJ(RM_CORR) | SQ(S_JMP, `T(L_FLOOR)))
        // Fall back to the other type's average, then to init_qp if both histories are empty.
        `LB(L_OTHER)
        `EM(CND(C_HVO) | CINV() | SQ(S_BR, `T(L_INIT)))
        `EM(LD(A_ZERO, R_HQ) | RADJ(RM_OTHER) | SQ(S_JMP, `T(L_FLOOR)))
        `LB(L_INIT)
        `EM(LD(A_INITQP, R_C0))
        // When P history exists, its average QP is a lower bound for the IDR estimate.
        `LB(L_FLOOR)
        `EM(CND(C_FLEN) | CINV() | SQ(S_BR, `T(L_CLAMPQ)))
        `EM(ST(R_Z) | LD(A_ZERO, R_HQ))
        `EM(LDS(A_ACC, R_IDR_OFFSET))
        `EM(CGT(R_Z, F_H))
        `EM(LD(A_ZERO, R_Z) | CA(C_H) | CINV())
        // Keep the upper comparison inclusive so the maximum-QP counter includes equality.
        `LB(L_CLAMPQ)
        `EM(CLT(R_QMIN, F_L))
        `EM(LD(A_ZERO, R_QMIN) | CA(C_L))
        `EM(CGE(R_QMAX, F_H))
        `EM(LD(A_ZERO, R_QMAX) | CA(C_H))
        `EM(ST(R_ROWQP) | OUT(O_MBQP) | icq)
        `EM(ST(R_LO))
        `EM(ST(R_HI) | EV(E_READY))
        // ---- Row accounting ----
        // Wait for the first acceptance at this QP. Count guard and maximum-QP events
        // on separate clocks, update the extremes and leave the running sum in ACC.
        `LB(L_P1)
        `EM(CLT(R_LO, F_L) | EV(E_INCG) | CND(C_ROWGO) | SQ(S_WAIT, pc))
        `EM(ST(R_LO) | CX(C_L) | CGT(R_HI, F_H) | EV(E_INCM))
        `EM(ST(R_HI) | CX(C_H) | LD(A_ACC, R_SUM) | SQ(S_DISP, 0))
        // ---- Row decision ----
        // Save the QP sum and add this segment to the cumulative report total S.
        // Saturate at 28 bits. Raise QP by two for overspending above half the bit
        // budget, by one above a quarter. Lower it by one for underspending above half.
        // The buffer guard forces a step of four. Clamp the result to the picture's limits.
        `LB(L_D1)
        `EM(ST(R_SUM) | LD(A_SEG, R_S) | FS(F_O) | EV(E_FOLD) | CND(C_DECRDY) | SQ(S_WAIT, pc))
        `EM(LD(A_ZERO, R_CSMAX) | CA(C_O))
        `EM(ST(R_S) | CAGE(R_NG, F_G))
        // Use planned minus actual bits so a negative result means overspending.
        // Reading the plan also starts accumulation for the following row.
        `LB(L_PLAN)
        `EM(LDS(A_PLAN, R_S) | FS(F_TINS) | EV(E_PLAN))
        for (int j = NL - 1; j >= 0; j--) begin      // last to first
            k = step_idx(j);
            if (STEP_ST[k] > 0) begin `EM(CANG(th_addr(STEP_SH[k]), F_TVS) | WAI(j)) end
            else                begin `EM(CGT(th_addr(STEP_SH[k]), F_TVS) | WAI(j)) end
        end
        `LB(L_D8)
        `EM(ST(R_EP) | LD(A_ZERO, R_STEP) | RADJ(RM_STEP) | SQ(S_JMP, `T(L_D9)))
        // With no reports due yet, retain the previous QP and clear the guard.
        `LB(L_TRIV)
        `EM(ST(R_SUM) | LD(A_ZERO, R_C0) | FS(F_CLRSTEP))
        `LB(L_D9)
        `EM(LD(A_ACC, R_ROWQP))
        `EM(CLT(R_QMIN, F_L))
        `EM(LD(A_ZERO, R_QMIN) | CA(C_L))
        `EM(CGE(R_QMAX, F_H))
        `EM(LD(A_ZERO, R_QMAX) | CA(C_H))
        `LB(L_MBQP)                            // into the decided slot
        `EM(ST(R_ROWQP) | OUT(O_MBQP) | icq | SQ(S_JMP, `T(L_P1)))
        // ---- Picture update ----
        // Wait for the end of the access unit and sum all reports left after the last decision.
        `LB(L_ENDW)
        `EM(ST(R_SUM) | EV(E_LCT) | RAI(E_NW) | CND(C_ENDP) | SQ(S_WAIT, pc))
        `LB(L_EF1)
        `EM(LD(A_SEG, R_S) | FS(F_O) | EV(E_FOLD) | CND(C_SEGW) | SQ(S_WAIT, pc))
        `EM(LD(A_ZERO, R_CSMAX) | CA(C_O))
        `EM(ST(R_S) | SQ(S_DJNZ, `T(L_EF1)))
        `EM(LD(A_SEG, R_S) | FS(F_O) | EV(E_FOLD) | CND(C_SEGL) | SQ(S_WAIT, pc))
        `EM(LD(A_ZERO, R_CSMAX) | CA(C_O))
        `EM(ST(R_S) | LD(A_AU, R_C0) | CIN(CI_1) | FS(F_SB))   // Adding one detects a full counter.
        // Check overflow before draining one mean interval. Saturation of the byte
        // counter also counts as overflow. Store post-drain fullness in 24 bits.
        `EM(LD(A_AU, R_C0))
        `EM(ST(R_HB) | WADJ() | OUT(O_PB) | LD(A_ACC, R_F))    // FILLED = F + BYTES
        `EM(CGT(R_BUF, F_OV))
        `EM(LDS(A_ACC, R_MEAN) | FS(F_L) | EV(E_INCOV))
        `EM(LD(A_ZERO, R_C0) | CA(C_L))
        `EM(CGT(R_BM, F_H))
        `EM(LD(A_ZERO, R_BM) | CA(C_H))
        if (NO_IDLE_CREDIT) begin
            // Add actual bytes minus the nominal target to the balance. Discard negative
            // balance if a P picture undershoots even at minimum QP on every row.
            `EM(ST(R_F) | OUT(O_F) | LDS(A_AU, R_TT) | FS(F_IDL))
            `EM(LD(A_ACC, R_D) | FS(F_IDL))
            `EM(LD(A_ZERO, R_C0) | CA(C_L))
        end else begin
            `EM(ST(R_F) | OUT(O_F) | LD(A_AU, R_D))
            `EM(LDS(A_ACC, R_TT))
        end
        `CLAMP(R_DMIN, R_DMAX)
        `EM(ST(R_D) | LDR(R_S))
        for (int i = 1; i < 3; i++) begin `EM(ST(R_X)) `EM(LDR(R_X)) end
        `EM(ST(R_X))
        `EM(LDS(A_AU, R_X) | FS(F_L))          // UNCOUNTED = BYTES - (S >> 3), floor 0
        `EM(LD(A_ZERO, R_C0) | CA(C_L))
        `EM(ST(R_HU) | WADJ() | LD(A_ZERO, R_T))
        `EM(OUT(O_TGT) | LD(A_ZERO, R_LO))
        `EM(OUT(O_LO) | LD(A_ZERO, R_HI))
        `EM(OUT(O_HI) | LD(A_ZERO, R_SUM))
        // Round the average row QP to nearest by dividing twice the sum plus H_MBS
        // by twice H_MBS. Save it with the byte count and overhead for this type.
        `EM(LD(A_ACC, R_SUM))
        `EM(LD(A_ACC, R_CH))                   // 2 sum + H_MBS
        `EM(ST(R_Y) | EV(E_DIVA) | RAI(SQW))
        `EM(LD(A_ZERO, R_C0) | SQ(S_JMP, `T(L_DL1)))
        `LB(L_AVGC)
        `EM(LD(A_QSR, R_C0))
        `EM(ST(R_HQ) | WADJ() | LD(A_ZERO, R_F))
        // Update the peak last so a clear during the update includes this picture's fullness.
        `EM(CGT(R_HWM, F_H) | RADJ(RM_HWMZ))
        `EM(ST(R_HWM) | OUT(O_HWM) | CX(C_HWM) | EV(E_ENDFIN) | SQ(S_JMP, `T(L_IDLE)))
        `LB(L_END)
        return {lbl, pr};
    endfunction
    `undef EM
    `undef LB
    `undef T
    `undef CHAIN
    `undef CLAMP
    localparam logic [NLBL*LBW+ROMN*UW-1:0] PASS1 = prog('0);
    localparam logic [NLBL*LBW-1:0]         LBL   = PASS1[ROMN*UW +: NLBL*LBW];
    localparam logic [NLBL*LBW+ROMN*UW-1:0] PASS2 = prog(LBL);
    localparam int A_RST0  = int'(LBL[L_RST0*LBW +: LBW]);
    localparam int A_D1    = int'(LBL[L_D1*LBW +: LBW]);
    localparam int A_TRIV  = int'(LBL[L_TRIV*LBW +: LBW]);
    localparam int A_ENDW  = int'(LBL[L_ENDW*LBW +: LBW]);
    localparam int A_END   = int'(LBL[L_END*LBW +: LBW]);
    localparam int A_D8    = int'(LBL[L_D8*LBW +: LBW]);
    localparam int A_D9    = int'(LBL[L_D9*LBW +: LBW]);
    localparam int A_PLANW = int'(LBL[L_PLAN*LBW +: LBW]);
    localparam int A_MBQP  = int'(LBL[L_MBQP*LBW +: LBW]);
    if (A_END > ROMN || A_END == 0) begin : g_err_rom
        $fatal(1, "rate_ctrl: microprogram does not fit the ROM (%0d words)", A_END);
    end
    // Count the normal decision path, skipping the early-row branch. Allow one clock
    // for the last report to enter memory and one to transfer the pending QP.
    localparam int DEC_W     = (A_D8 - A_D1 + 1) + (A_MBQP - A_D9 + 1);
    localparam int DEC_LAT   = DEC_W + 2;
    if (DEC_LAT > 3 + 8 * (LAG - 2)) begin : g_err_lat
        $fatal(1, "rate_ctrl: LAG %0d allows %0d clocks for a row decision, the program needs %0d",
               LAG, 3 + 8 * (LAG - 2), DEC_LAT);
    end

    // ---- ROM compression ----
    // Clear unused fields so instructions that perform the same operation share a table entry.
    function automatic logic [UW-1:0] canon(input logic [UW-1:0] w);
        uw_t u;
        bit alu_used, cnd_used;
        u = uw_t'(w);
        cnd_used = u.cx || u.ca || u.seq == 3'(S_BR) || u.seq == 3'(S_WAIT);
        if (!cnd_used) begin u.cnd = '0; u.cinv = 1'b0; end
        if (!(u.seq == 3'(S_JMP) || u.seq == 3'(S_BR) || u.seq == 3'(S_WAIT) ||
              u.seq == 3'(S_DJNZ))) u.tgt = '0;
        if (u.fset == 5'(F_NONE) || u.fset == 5'(F_O) || u.fset == 5'(F_SB) ||
            u.fset == 5'(F_B) || u.fset == 5'(F_CLRSTEP) || u.fset == 5'(F_TINS) ||
            u.fset == 5'(F_TINC)) u.finv = 1'b0;
        if (!u.we) u.wadj = 1'b0;
        alu_used = u.awe || u.fset != 5'(F_NONE) || (u.ca && u.cnd == 4'(C_POS)) ||
                   u.ev == 4'(E_QSH);
        if (!alu_used) begin
            u.asel = '0; u.sub = 1'b0; u.cin = '0; u.bsh = 1'b0; u.radj = '0;
        end
        return w_t'(u);
    endfunction
    // Assign each distinct control pattern and ALU pattern its own short code.
    function automatic logic [16+NALM*ALW+NSPM*SPW+ROMN*VW-1:0] venc(input logic [ROMN*UW-1:0] h);
        logic [NSPM*SPW-1:0] st;
        logic [NALM*ALW-1:0] at;
        logic [ROMN*VW-1:0]  vr;
        int nsp, nal;
        st = '0; at = '0; vr = '0; nsp = 1; nal = 1;   // Reserve code zero for all-zero fields.
        for (int i = 0; i < ROMN; i++) begin
            logic [UW-1:0]  w;
            logic [SPW-1:0] sp;
            logic [ALW-1:0] al;
            int si, ai;
            w  = canon(h[i*UW +: UW]);
            sp = w[UW-1 -: SPW];
            al = w[UW-SPW-1 -: ALW];
            si = -1; ai = -1;
            for (int k = 0; k < NSPM; k++) if (si < 0 && k < nsp && st[k*SPW +: SPW] == sp) si = k;
            if (si < 0 && nsp < NSPM) begin si = nsp; st[nsp*SPW +: SPW] = sp; nsp++; end
            else if (si < 0) nsp = NSPM + 1;
            for (int k = 0; k < NALM; k++) if (ai < 0 && k < nal && at[k*ALW +: ALW] == al) ai = k;
            if (ai < 0 && nal < NALM) begin ai = nal; at[nal*ALW +: ALW] = al; nal++; end
            else if (ai < 0) nal = NALM + 1;
            vr[i*VW +: VW] = {SPCW'(si), ALCW'(ai), w[10:0]};
        end
        return {8'(nsp), 8'(nal), at, st, vr};
    endfunction
    localparam logic [16+NALM*ALW+NSPM*SPW+ROMN*VW-1:0] VENC = venc(PASS2[ROMN*UW-1:0]);
    localparam int N_SP = int'(VENC[ROMN*VW+NSPM*SPW+NALM*ALW+8 +: 8]);
    localparam int N_AL = int'(VENC[ROMN*VW+NSPM*SPW+NALM*ALW +: 8]);
    localparam uw_t UW_RST0 = uw_t'(canon(PASS2[A_RST0*UW +: UW]));   // word after a reset
    if (N_SP > NSPM || N_AL > NALM) begin : g_err_venc
        $fatal(1, "rate_ctrl: too many distinct microword field combinations");
    end
    // tables and ROM as unpacked arrays (constant slices only)
    logic [VW-1:0]  vrom [ROMN];
    logic [SPW-1:0] stab [NSPM];
    logic [ALW-1:0] atab [NALM];
    for (genvar gi = 0; gi < ROMN; gi++) begin : g_rom
        assign vrom[gi] = VENC[gi*VW +: VW];
    end
    for (genvar gi = 0; gi < NSPM; gi++) begin : g_stab
        assign stab[gi] = VENC[ROMN*VW + gi*SPW +: SPW];
    end
    for (genvar gi = 0; gi < NALM; gi++) begin : g_atab
        assign atab[gi] = VENC[ROMN*VW + NSPM*SPW + gi*ALW +: ALW];
    end

    // ---- Register file initial contents ----
    // Store both normal and guarded steps so one address bit can select the guard.
    logic [AW-1:0] rf [64];
    initial begin
        for (int i = 0; i < 64; i++) rf[i] = '0;
        rf[R_HU + 32] = AW'(UNCOUNTED_P);
        rf[R_HU + 33] = AW'(UNCOUNTED_IDR);
        for (int j = 0; j < NS; j++) rf[R_CORR + j] = AW'(START_C[start_idx(j)]);
        rf[R_CSMAX]  = AW'(S_MAX);
        rf[R_BM]     = AW'(BYTES_MAX);
        rf[R_NMB]    = AW'(NMB);
        rf[R_NMB+1]  = AW'(2 * H_MBS);
        rf[R_CH]     = AW'(H_MBS);
        rf[R_C20]    = AW'(QP_LOWEST);
        rf[R_C51]    = AW'(QP_HIGHEST);
        rf[R_IDR_OFFSET] = AW'(IDR_FLOOR_OFFSET);
        for (int j = 0; j <= NL; j++) begin
            int st;
            st = (j < NL) ? STEP_ST[step_idx(j)] : 0;
            rf[R_STEP + j]           = AW'(st);
            rf[R_STEP + (1 << CB) + j] = AW'((st > GUARD_STEP) ? st : GUARD_STEP);
        end
    end

    // ---- Sequencer state ----
    // The next program address selects one compressed word for expansion into uw.
    logic [7:0] pc;
    (* keep = "true" *) logic [7:0] npc;
    (* keep = "true" *) logic [VW-1:0] vw; // stored word, decoded through the tables
    assign vw = vrom[npc];
    uw_t        uw;

    // controller registers
    logic        s_is_idr, set_valid, pic_active, end_pend;
    logic        hv_i, hv_p, dv_avg, hz;
    // Hold one pending QP while the core finishes the current row.
    logic        nxt_ok, rgo;
    logic [5:0]  nxt_qp;
    logic [RDW-1:0]  dcnt;                   // rows counted so far
    logic [COLW-1:0] col;
    logic [7:0]  lc;
    logic [QSW-1:0] qsr;
    logic [AW-1:0]  acc;
    // flags
    logic        fl_l, fl_h, fl_g, fl_ov, fl_o, fl_sb, fl_b;
    logic        idl;                        // Eligible to discard credit for a small P picture.
    logic [3:0]  tcode;                      // first matching table entry (or none)
    // status / outputs
    logic [5:0]  start_qp, row_qp, last_sqp, last_lo, last_hi;
    logic [23:0] f_q, fhwm, last_bytes, last_t;
    logic [15:0] cnt_ov, cnt_g, cnt_m;
    logic        qp_ok;
    // plan, byte count, statistics store
    logic [PW-1:0]   plan_acc;
    localparam int PNW = $clog2(W_MBS + 1);
    logic [PNW-1:0]  pown;                   // additions remaining before the next comparison
    logic [23:0]     au_cnt;
    localparam int SAW = (NSEG > 1) ? $clog2(NSEG) : 1;
    localparam int SDW = SEGW + CW;          // {segment bit sum, count}
    logic [SDW-1:0]  seg_rd;                 // oldest segment
    logic [SAW-1:0]  scur;
    logic [NSEG-1:0] sclr;
    logic            sfirst;                 // The oldest segment starts at macroblock zero.
    logic [BW-1:0]   bnd;

    wire hv_t = s_is_idr ? hv_i : hv_p;
    wire hv_o = s_is_idr ? hv_p : hv_i;
    wire [QW-1:0] q_fp = qsr[QW-1:0];

    // ---- Table selection ----
    wire [CB-1:0] step_code = tcode[CB-1:0];
    wire [3:0]    corr_code = tcode;

    // ---- Register addresses ----
    // OR in a picture type, table index or divisor selection. For a missing history
    // RM_UNC selects a constant overhead estimate. A cleared peak selects constant zero.
    logic [5:0] ra_eff, wa_eff;
    always_comb begin
        logic [5:0] m;
        unique case (uw.radj)
            3'(RM_TYPE):  m = {5'b0, s_is_idr};
            3'(RM_OTHER): m = {5'b0, !s_is_idr};
            3'(RM_UNC):   m = {!hv_t, 4'b0, s_is_idr};
            3'(RM_STEP):  m = 6'({fl_g, step_code});
            3'(RM_CORR):  m = {2'b0, corr_code};
            3'(RM_AVG):   m = {5'b0, dv_avg};
            3'(RM_HWMZ):  m = {hz, 5'b0};
            default:      m = '0;
        endcase
        ra_eff = uw.ra | m;
        wa_eff = {1'b0, uw.wa | {4'b0, uw.wadj & s_is_idr}};
    end
    wire [AW-1:0] rf_b = rf[ra_eff];

    // The high selector bits choose a group of four inputs or zero.
    localparam int A_GRP = 4;
    logic [AW-1:0] a_val;
    always_comb begin
        logic [1:0] sl;
        sl = uw.asel[1:0];
        // The target selector reads pic_is_idr directly during setup.
        if (uw.asel == 4'(A_TT) && pic_is_idr) sl = 2'(A_IT % A_GRP);
        unique case (uw.asel[3:2])
            2'd0: unique case (sl)
                      2'd0:    a_val = acc;
                      2'd1:    a_val = AW'(seg_rd[SDW-1:CW]);
                      2'd2:    a_val = AW'(plan_acc[PW-1:PLAN_FRAC]);
                      default: a_val = AW'(au_cnt);
                  endcase
            2'd1: unique case (sl)
                      2'd0:    a_val = AW'(set_mean);
                      2'd1:    a_val = AW'(set_buf);
                      2'd2:    a_val = AW'(set_p_target);
                      default: a_val = AW'(set_idr_target);
                  endcase
            2'd2: unique case (sl)
                      2'd0:    a_val = AW'(set_qp_min);
                      2'd1:    a_val = AW'(set_qp_max);
                      2'd2:    a_val = AW'(init_qp);
                      default: a_val = AW'(qsr[5:0]);
                  endcase
            default: a_val = '0;                 // A_ZERO
        endcase
    end

    // ---- Arithmetic and comparison ----
    // Appending 1 to A and the carry input to B feeds that carry into bit zero of
    // the result after dropping the extra low bit. Invert B and supply 1 to subtract.
    wire [AW-1:0] b_sh  = uw.bsh ? {rf_b[AW-1], rf_b[AW-1:1]} : rf_b;
    wire [AW-1:0] b_val = uw.sub ? ~b_sh : b_sh;
    wire          cin_v = (uw.cin == 2'(CI_1)) || (uw.cin == 2'(CI_B) && fl_b);
    wire [AW:0]   alu_s = {a_val, 1'b1} + {b_val, cin_v};
    wire [AW-1:0] alu_r = alu_s[AW:1];
    wire          alu_n = alu_r[AW-1];
    wire          fl_nx = alu_n ^ uw.finv;
    wire          dbit  = dv_avg ? alu_r[SQW-1] : alu_r[TPW-1];

    // The first and last segments may be shorter than a macroblock row.
    wire seg_w = !sclr[scur] && (seg_rd[CW-1:0] == (sfirst ? CW'(SEG0) : CW'(W_MBS)));
    wire seg_l = !sclr[scur] && (seg_rd[CW-1:0] == CW'(LASTSZ));

    // ---- Execution conditions ----
    // A failed wait suppresses every effect of that word. Other conditions can gate
    // the store and accumulator separately. Only the latter uses the current ALU sign.
    logic cnd_r;
    always_comb begin
        unique case (uw.cnd)
            4'(C_L):      cnd_r = fl_l;
            4'(C_H):      cnd_r = fl_h;
            4'(C_O):      cnd_r = fl_o;
            4'(C_DECRDY): cnd_r = seg_w && (pown == '0);
            4'(C_ROWGO):  cnd_r = rgo && !nxt_ok;
            4'(C_HWM):    cnd_r = fl_h || hz || st_clear;
            4'(C_ENDP):   cnd_r = end_pend;
            4'(C_SEGW):   cnd_r = seg_w;
            4'(C_SEGL):   cnd_r = seg_l;
            4'(C_HVT):    cnd_r = hv_t;
            4'(C_HVO):    cnd_r = hv_o;
            4'(C_FLEN):   cnd_r = IDR_FLOOR_EN && s_is_idr && hv_p;
            4'(C_GAPEN):  cnd_r = set_valid && (lc != 8'd0);
            4'(C_DVAVG):  cnd_r = dv_avg;
            4'(C_PSTART): cnd_r = pic_start;
            default:      cnd_r = 1'b0;          // C_POS gates the accumulator only.
        endcase
    end
    wire cond_br = uw.cinv ^ cnd_r;                          // branches, waits, RF writes
    wire cond_ex = uw.cinv ^ ((uw.cnd == 4'(C_POS)) ? !alu_n : cnd_r);   // ACC write
    wire exec_all = !rst && !rc_reset && (uw.seq != 3'(S_WAIT) || cond_br);
    wire exec_w   = exec_all && (!uw.cx || cond_br);
    wire exec_a   = exec_all && (!uw.ca || cond_ex);
    wire [3:0] evx = exec_all ? uw.ev : 4'(E_NONE);
    wire [3:0] ol = exec_w ? uw.out : 4'(O_NONE);

    // ---- Next instruction ----
    // Fetch and expand the next word in parallel with execution. Row dispatch uses
    // the count including the row whose QP enters the running sum on this edge.
    always_comb begin
        unique case (uw.seq)
            3'(S_JMP):  npc = uw.tgt;
            3'(S_BR):   npc = cond_br ? uw.tgt : pc + 8'd1;
            3'(S_WAIT): npc = cond_br ? pc + 8'd1 : uw.tgt;     // Repeat the wait until true.
            3'(S_DJNZ): npc = (lc != 8'd1) ? uw.tgt : pc + 8'd1;
            3'(S_DISP): npc = (dcnt == RDW'(H_MBS)) ? 8'(A_ENDW) :
                              (dcnt < RDW'(R0)) ? 8'(A_TRIV) : 8'(A_D1);
            default:    npc = pc + 8'd1;
        endcase
    end
    always_ff @(posedge clk) begin
        if (rst || rc_reset) begin
            pc <= 8'(A_RST0);
            uw <= UW_RST0;
        end else begin
            pc <= npc;
            uw <= uw_t'({stab[vw[VW-1 -: SPCW]], atab[vw[VW-SPCW-1 -: ALCW]], vw[10:0]});
        end
    end

    // Both destinations sample on the same edge, so a store always sees the old accumulator.
    always_ff @(posedge clk) begin
        if (rst || rc_reset) acc <= '0;
        else if (uw.awe && exec_a) acc <= alu_r;
    end
    always @(posedge clk)
        if (uw.we && exec_w) rf[wa_eff] <= acc;

    // ---- Comparison results ----
    // Most flags take the sign or its inverse. Saturation tests take the first excess
    // bit. Each successful table comparison replaces the code from lower priority entries.
    always_ff @(posedge clk) begin
        if (rst || pic_start) fl_g <= 1'b0;
        if (pic_start) idl <= NO_IDLE_CREDIT && !pic_is_idr;
        if (exec_all) begin
            unique case (uw.fset)
                5'(F_L):  fl_l  <= fl_nx;
                5'(F_IDL): begin
                    fl_l <= fl_nx & idl;
                    idl  <= fl_nx & idl;
                end
                5'(F_H):  fl_h  <= fl_nx;
                5'(F_G):  fl_g  <= fl_nx;
                5'(F_OV): fl_ov <= fl_nx;
                5'(F_O):  fl_o  <= alu_r[S_BITS];
                5'(F_SB): fl_sb <= alu_r[24];
                5'(F_B):  fl_b  <= dbit;
                5'(F_CLRSTEP): begin
                    tcode <= 4'(NL);
                    fl_g <= 1'b0;
                end
                5'(F_TINS): tcode <= 4'(NL);
                5'(F_TINC): tcode <= 4'(NS);
                default:
                    if ((uw.fset == 5'(F_TVS) || uw.fset == 5'(F_TVC)) && fl_nx)
                        tcode <= uw.wa[3:0];
            endcase
        end
    end

    // ---- Loop counter and divider ----
    // Gap, division and segment loops share lc. A successful subtraction appends a one.
    always_ff @(posedge clk) begin
        if (pic_start) lc <= pic_gap;
        else begin
            if (!rst && !rc_reset && uw.seq == 3'(S_DJNZ)) lc <= lc - 8'd1;
            if (evx == 4'(E_DIVQ) || evx == 4'(E_DIVA) || evx == 4'(E_LCT)) lc <= 8'(uw.ra);
        end
        if (evx == 4'(E_DIVQ)) dv_avg <= 1'b0;
        if (evx == 4'(E_DIVA)) dv_avg <= 1'b1;
        if (evx == 4'(E_QSH))  qsr <= {qsr[QSW-2:0], !alu_n};
    end

    // ---- Picture and row handshakes ----
    // The last acceptance retires a row and the next needs a fresh QP.
    // rgo records the first acceptance at that QP.
    wire acc_ok   = pic_active && start_ready && mb_accept;
    wire last_acc = acc_ok && (col == COLW'(W_MBS - 1));
    // Switch on the last acceptance or, if the decision arrives later, while qp_ok is low.
    wire xfer     = nxt_ok && (!qp_ok || last_acc);

    always_ff @(posedge clk) begin
        if (rst) begin
            s_is_idr <= 1'b0;
        end
        if (rst || rc_reset) begin
            set_valid   <= 1'b0;
            pic_active  <= 1'b0;
            end_pend    <= 1'b0;
            start_ready <= 1'b0;
            qp_ok       <= 1'b0;
            nxt_ok      <= 1'b0;
            rgo         <= 1'b0;
            update_done <= 1'b0;
            hv_i <= 1'b0; hv_p <= 1'b0;
            dcnt <= '0; col <= '0;
        end else begin
            if (pic_start) begin
                s_is_idr    <= pic_is_idr;
                pic_active  <= 1'b1;
                update_done <= 1'b0;
                end_pend    <= 1'b0;
                nxt_ok      <= 1'b0;
                rgo         <= 1'b0;
                dcnt <= '0; col <= '0;
                start_ready <= 1'b0;
                qp_ok       <= 1'b0;
            end
            if (acc_ok) begin
                rgo <= 1'b1;
                col <= last_acc ? '0 : col + 1'b1;
                if (last_acc) qp_ok <= 1'b0;
            end
            if (ol == 4'(O_MBQP)) nxt_ok <= 1'b1;
            if (xfer) begin
                nxt_ok <= 1'b0;
                rgo    <= 1'b0;                  // Any concurrent acceptance finishes the preceding row.
                qp_ok  <= 1'b1;
            end
            if (au_done && pic_active) end_pend <= 1'b1;
            unique case (evx)
                4'(E_READY): start_ready <= 1'b1;
                4'(E_INCG):  dcnt <= dcnt + 1'b1;
                4'(E_SETVALID): set_valid <= 1'b1;
                4'(E_RSTDONE):  update_done <= 1'b1;
                4'(E_ENDFIN): begin
                    if (s_is_idr) hv_i <= 1'b1; else hv_p <= 1'b1;
                    pic_active  <= 1'b0;
                    update_done <= 1'b1;
                end
                default: ;
            endcase
        end
    end

    // ---- QP outputs ----
    // Only the first transfer precedes start_ready, so it sets the slice QP as well.
    always_ff @(posedge clk) begin
        if (rst) begin
            start_qp <= '0; row_qp <= '0; nxt_qp <= '0;
        end else begin
            if (ol == 4'(O_MBQP)) nxt_qp <= acc[5:0];
            if (xfer) row_qp <= nxt_qp;
            if (xfer && !start_ready) start_qp <= nxt_qp;
        end
    end

    // ---- Status ----
    // The microprogram publishes results over several clocks at the end of a picture.
    always_ff @(posedge clk) begin
        if (rst || rc_reset) f_q <= '0;
        else if (ol == 4'(O_F)) f_q <= acc[23:0];
        // A simultaneous end-of-picture write sets the peak even when st_clear is high.
        if (rst || (st_clear && ol != 4'(O_HWM))) begin
            fhwm <= '0;
            hz   <= 1'b1;                       // RF[HWM] reads as 0 until written
        end else if (ol == 4'(O_HWM)) begin
            fhwm <= acc[23:0];
            hz   <= 1'b0;
        end
        if (ol == 4'(O_PB))  last_bytes <= au_cnt;
        if (ol == 4'(O_TGT)) begin last_t <= acc[23:0]; last_sqp <= start_qp; end
        if (ol == 4'(O_LO))  last_lo <= acc[5:0];
        if (ol == 4'(O_HI))  last_hi <= acc[5:0];
    end

    // A single saturating incrementer serves events on separate microinstructions.
    logic [1:0]  cinc;                       // 0 none, 1 overflow, 2 guard, 3 rows at max
    logic [15:0] cnt_sel;
    always_comb begin
        cinc = 2'd0;
        if (evx == 4'(E_INCOV) && (fl_ov || fl_sb)) cinc = 2'd1;
        if (evx == 4'(E_INCG) && fl_g)              cinc = 2'd2;
        if (evx == 4'(E_INCM) && fl_h)              cinc = 2'd3;
        unique case (cinc)
            2'd1:    cnt_sel = cnt_ov;
            2'd2:    cnt_sel = cnt_g;
            default: cnt_sel = cnt_m;
        endcase
    end
    wire [16:0] cnt_inc = {1'b0, cnt_sel} + 17'd1;
    always_ff @(posedge clk) begin
        if (rst || st_clear) begin
            // st_clear wins over an increment of the same cycle
            cnt_ov <= '0; cnt_g <= '0; cnt_m <= '0;
        end else if (!cnt_inc[16]) begin
            if (cinc == 2'd1) cnt_ov <= cnt_inc[15:0];
            if (cinc == 2'd2) cnt_g  <= cnt_inc[15:0];
            if (cinc == 2'd3) cnt_m  <= cnt_inc[15:0];
        end
    end

    // ---- Macroblock reports ----
    // Each segment holds a bit sum and a count. Count the boundaries at or below the
    // incoming raster index to locate its segment relative to scur. The adder updates
    // both fields at once because a legal count never carries into the sum.
    // A second port reads the oldest segment. Mark it empty when consumed so the
    // first report on reuse starts at zero without taking a write cycle to clear RAM.
    wire [16:0] st_bits = {1'b0, stats_bits_header} + {1'b0, stats_bits_texture};
    wire        st_take = stats_valid && pic_active;
    wire        fold    = (evx == 4'(E_FOLD));
    localparam int JW = $clog2(NSEG + 1);
    logic [JW-1:0] st_j;                     // segment of the arriving statistic, from cur
    always_comb begin
        st_j = '0;
        for (int k = 0; k < NSEG - 1; k++) begin
            logic [BW-1:0] d;                    // idx - (first index of segment k + 1), mod 2^BW
            d = BW'(stats_mb_idx) - bnd - BW'(k * W_MBS);
            if (!d[BW-1]) st_j = st_j + 1'b1;
        end
    end
    logic [SAW-1:0] st_a;                    // its ring address
    always_comb begin
        int a;
        a = int'(scur) + int'(st_j);
        st_a = SAW'((a >= NSEG) ? a - NSEG : a);
    end
    wire [SDW-1:0] st_old;                   // segment st_a (read-modify-write)
    wire [SDW-1:0] st_new = (sclr[st_a] ? '0 : st_old) + {SEGW'(st_bits), CW'(1)};
    rate_ctrl_segram #(.DW(SDW), .AWD(SAW)) u_segram (
        .clk(clk), .we(st_take), .waddr(st_a), .wdata(st_new), .raddr(scur),
        .rdata_w(st_old), .rdata_r(seg_rd));
    always_ff @(posedge clk) begin
        if (rst || rc_reset || pic_start) begin
            sclr   <= '1;
            scur   <= '0;
            sfirst <= 1'b1;
            bnd    <= BW'(SEG0);                 // first index of segment 1
        end else begin
            if (st_take) sclr[st_a] <= 1'b0;
            if (fold) begin
                sclr[scur] <= 1'b1;
                scur   <= (scur == SAW'(NSEG - 1)) ? '0 : scur + 1'b1;
                sfirst <= 1'b0;
                bnd    <= bnd + BW'(W_MBS);
            end
        end
    end

    // ---- Actual bytes and planned bits ----
    // Count the entire access unit with saturation, including bytes outside the reports.
    always_ff @(posedge clk) begin
        if (rst || rc_reset || pic_start)
            au_cnt <= '0;
        else if (au_byte && au_cnt != 24'(BYTES_MAX))
            au_cnt <= au_cnt + 1'b1;
    end
    // Build the expected cumulative bit count one macroblock per clock independently
    // of acceptance. Start with SEG0 terms, then add a row after each comparison.
    // Keep eight fractional bits through the additions and truncate only at the ALU input.
    wire pdrain = start_ready && (pown != '0);
    always_ff @(posedge clk) begin
        if (rst || rc_reset || pic_start) begin
            plan_acc <= '0;
            pown     <= PNW'(SEG0);
        end else begin
            if (pdrain) plan_acc <= plan_acc + PW'(q_fp);
            if (evx == 4'(E_PLAN)) pown <= PNW'(W_MBS);
            else if (pdrain)       pown <= pown - 1'b1;
        end
    end

    // ---- Outputs ----
    // Read picture results together at update_done.
    // st_target gives its adjusted byte budget. Fullness can also fall during a gap.
    assign slice_qp       = start_qp;
    assign mb_qp          = row_qp;
    assign mb_qp_valid    = qp_ok;
    assign st_f           = f_q;
    assign st_f_hwm       = fhwm;
    assign st_pic_bytes   = last_bytes;
    assign st_target      = last_t;
    assign st_start_qp    = last_sqp;
    assign st_qp_lo       = last_lo;
    assign st_qp_hi       = last_hi;
    assign st_rows_at_max = cnt_m;
    assign st_guard       = cnt_g;
    assign st_overflow    = cnt_ov;

`ifndef SYNTHESIS
    // Check picture timing, segment bounds, QP availability and microprogram execution.
    always_ff @(posedge clk)
        if (!rst && !rc_reset) begin
            if (mb_accept && !mb_qp_valid)
                $fatal(1, "rate_ctrl: macroblock accepted without a valid QP");
            if (mb_accept && (!pic_active || !start_ready))
                $fatal(1, "rate_ctrl: mb_accept outside a started picture");
            if (pic_start && (pic_active || !update_done))
                $fatal(1, "rate_ctrl: picture started before the preceding update finished");
            if (au_done && !pic_active)
                $fatal(1, "rate_ctrl: au_done outside a picture");
            if (au_done && mb_accept)
                $fatal(1, "rate_ctrl: access unit ended on a macroblock acceptance");
            if (stats_valid && !pic_active)
                $fatal(1, "rate_ctrl: macroblock report outside a picture");
            if (st_take && 32'(stats_mb_idx) >= NMB)
                $fatal(1, "rate_ctrl: report index %0d outside the picture", stats_mb_idx);
            if (st_take && !sclr[st_a] && int'(st_old[CW-1:0]) >= W_MBS)
                $fatal(1, "rate_ctrl: segment %0d received too many macroblock reports", st_a);
            if (st_take && fold && st_j == '0)
                $fatal(1, "rate_ctrl: report %0d arrived as its segment was being summed", stats_mb_idx);
            if (ol == 4'(O_MBQP) && nxt_ok)
                $fatal(1, "rate_ctrl: decided QP slot overwritten");
            if (exec_all && int'(pc) == A_PLANW && pown != '0)
                $fatal(1, "rate_ctrl: plan read with %0d additions pending", pown);
            if (int'(pc) >= A_END)
                $fatal(1, "rate_ctrl: program counter outside the program");
        end
`endif
endmodule

`default_nettype wire
