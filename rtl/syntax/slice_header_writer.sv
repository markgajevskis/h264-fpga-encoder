// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// slice_header_writer emits the H.264 header for one IDR or P slice.
// The header selects the first macroblock, slice type and picture parameter set zero.
// IDR sends frame number zero and an unsigned Exp-Golomb picture ID. P sends the supplied
// frame number and uses the default reference list. Both signal the signed slice QP delta
// and use zero deblocking offsets. unfiltered_top selects idc 2 below the refresh band.
// Macroblock bits follow without byte alignment.
//
// Pulse start while idle or on done. The writer samples all inputs on that edge. Take the
// low wr_n bits of wr_data on every wr_valid clock, most significant of those bits first.
// There is no ready input. Counting start as clock zero, the first write is at clock 3.
// done pulses one clock after the final write. A nonzero macroblock address adds a
// separate code group before the slice type.

`default_nettype none

module slice_header_writer #(
    // Width of the macroblock address, at most 13. The chunker takes codes of up to 28 bits.
    parameter int ADDR_W = 12
) (
    // Rising-edge clock, synchronous reset and one-clock request.
    input  wire        clk,
    input  wire        rst,
    input  wire        start,

    // Picture identifiers and the difference between the slice QP and the PPS initial QP.
    input  wire [ADDR_W-1:0] first_mb_in_slice,
    input  wire             unfiltered_top,
    input  wire             frame_is_p,
    input  wire  [3:0]      frame_num,
    input  wire  [3:0]      idr_pic_id,
    input  wire  signed [6:0] slice_qp_delta,  // -51..51, with resulting QP in 0..51.

    // Completion pulse and right-aligned writes of one to eight bits.
    output logic       done,
    output logic       wr_valid,
    output logic [3:0] wr_n,
    output logic [7:0] wr_data
);

    if (ADDR_W < 1 || ADDR_W > 13) begin : g_address
        $fatal(1, "slice_header_writer: ADDR_W is %0d, not a number from 1 to 13", ADDR_W);
    end

    // ---- Header fields ----
    // Keep the accepted picture settings while the fields pass through the bit writer.
    logic             first_slice_q;
    logic [4:0]       addr_n_q;
    logic [ADDR_W:0]  addr_code_q;
    logic             unfiltered_q;
    logic             frame_is_p_q;
    logic [3:0]       frame_num_q;
    logic [3:0]       idr_id_q;
    logic signed [6:0] qpd_q;

    // Register the address code and length before the chunker's variable shift.
    logic [5:0] addr_n;
    logic [2*ADDR_W:0] addr_code;
    expgolomb_ue #(.VAL_W(ADDR_W), .CODE_W(2 * ADDR_W + 1)) u_address (
        .value(first_mb_in_slice), .n_bits(addr_n), .code(addr_code)
    );

    // Picture ID 15 has the longest code at nine bits.
    logic [5:0] ue_id_n;
    logic [8:0] ue_id_code;
    expgolomb_ue #(.VAL_W(4), .CODE_W(9)) u_ue_id (
        .value (idr_id_q),
        .n_bits(ue_id_n),
        .code  (ue_id_code)
    );

    // The signed delta uses one or two writes for the allowed QP range.
    logic [5:0]  se_qp_n;
    logic [16:0] se_qp_code;
    expgolomb_se #(.VAL_W(7), .CODE_W(17)) u_se_qp (
        .value (qpd_q),
        .n_bits(se_qp_n),
        .code  (se_qp_code)
    );

    // For address zero include its one-bit code in the prefix. For other addresses
    // omit the leading one. The remaining fields are slice type 7 (I) or 5 (P), PPS zero
    // and a four-bit frame number. IDR then has two zero reference marking flags after
    // the ID. P has three zeros for reference count override, list modification and
    // adaptive marking. The suffix 111 enables deblocking with both offsets zero.
    localparam logic [12:0] IDR_PREFIX_CODE = 13'h1110;
    localparam logic [4:0]  IDR_PREFIX_N    = 5'd13;
    wire [10:0] p_prefix_code = {7'b1001101, frame_num_q};
    localparam logic [4:0]  P_PREFIX_N      = 5'd11;
    localparam logic [2:0]  FIXED_MID_CODE  = 3'b000;

    // Each group goes to the same converter, which marks its last write with ck_done.
    logic        ck_start;
    logic [4:0]  ck_n;
    logic [27:0] ck_code;
    logic        ck_done;
    bit_chunker u_ck (
        .clk      (clk),
        .rst      (rst),
        .start    (ck_start),
        .n        (ck_n),
        .code     (ck_code),
        .done     (ck_done),
        .wr_valid (wr_valid),
        .wr_n     (wr_n),
        .wr_data  (wr_data)
    );

    // ---- Field sequence ----
    // Each group takes a start clock, a setup clock and one clock per eight bits or fraction.
    // Skip the picture ID group in P slices.
    typedef enum logic [3:0] {
        S_IDLE,
        S_KICK_ADDR,   S_WAIT_ADDR,
        S_KICK_PREFIX, S_WAIT_PREFIX,
        S_KICK_IDR_ID, S_WAIT_IDR_ID,
        S_KICK_MID,    S_WAIT_MID,
        S_KICK_QPD,    S_WAIT_QPD,
        S_KICK_SUFFIX, S_WAIT_SUFFIX,
        S_DONE
    } state_t;

    state_t state, next_state;

    always_comb begin
        ck_start = (state == S_KICK_ADDR)
                || (state == S_KICK_PREFIX)
                || (state == S_KICK_IDR_ID)
                || (state == S_KICK_MID)
                || (state == S_KICK_QPD)
                || (state == S_KICK_SUFFIX);
        ck_n     = 5'd0;
        ck_code  = 28'd0;
        case (state)
            S_KICK_ADDR: begin
                ck_n = addr_n_q;
                ck_code = 28'(addr_code_q);
            end
            S_KICK_PREFIX: begin
                ck_n    = (frame_is_p_q ? P_PREFIX_N : IDR_PREFIX_N) - 5'(!first_slice_q);
                ck_code = frame_is_p_q
                    ? 28'(p_prefix_code) : 28'(IDR_PREFIX_CODE);
            end
            S_KICK_IDR_ID: begin
                ck_n    = ue_id_n[4:0];
                ck_code = 28'(ue_id_code);
            end
            S_KICK_MID: begin
                ck_n    = frame_is_p_q ? 5'd3 : 5'd2;
                ck_code = 28'(FIXED_MID_CODE);
            end
            S_KICK_QPD: begin
                ck_n    = se_qp_n[4:0];
                ck_code = 28'(se_qp_code);
            end
            S_KICK_SUFFIX: begin
                ck_n    = unfiltered_q ? 5'd5 : 5'd3;
                ck_code = unfiltered_q ? 28'b01111 : 28'b111;
            end
            default: ;
        endcase
    end

    always_comb begin
        next_state = state;
        case (state)
            S_IDLE, S_DONE: next_state = !start ? S_IDLE :
                (first_mb_in_slice == 0 ? S_KICK_PREFIX : S_KICK_ADDR);
            S_KICK_ADDR:    next_state = S_WAIT_ADDR;
            S_WAIT_ADDR:    next_state = ck_done ? S_KICK_PREFIX : S_WAIT_ADDR;
            S_KICK_PREFIX:  next_state = S_WAIT_PREFIX;
            S_WAIT_PREFIX:  next_state = ck_done
                ? (frame_is_p_q ? S_KICK_MID : S_KICK_IDR_ID)
                : S_WAIT_PREFIX;
            S_KICK_IDR_ID:  next_state = S_WAIT_IDR_ID;
            S_WAIT_IDR_ID:  next_state = ck_done ? S_KICK_MID : S_WAIT_IDR_ID;
            S_KICK_MID:     next_state = S_WAIT_MID;
            S_WAIT_MID:     next_state = ck_done ? S_KICK_QPD : S_WAIT_MID;
            S_KICK_QPD:     next_state = S_WAIT_QPD;
            S_WAIT_QPD:     next_state = ck_done ? S_KICK_SUFFIX : S_WAIT_QPD;
            S_KICK_SUFFIX:  next_state = S_WAIT_SUFFIX;
            S_WAIT_SUFFIX:  next_state = ck_done ? S_DONE : S_WAIT_SUFFIX;
            default:        next_state = S_IDLE;
        endcase
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            state    <= S_IDLE;
            done     <= 1'b0;
            frame_is_p_q <= 1'b0;
            frame_num_q <= 4'd0;
            idr_id_q <= 4'd0;
            qpd_q    <= 7'sd0;
        end else begin
            state <= next_state;
            done  <= (next_state == S_DONE);
            if ((state == S_IDLE || state == S_DONE) && start) begin
                first_slice_q <= first_mb_in_slice == 0;
                addr_n_q <= addr_n[4:0];
                addr_code_q <= addr_code[ADDR_W:0];
                unfiltered_q <= unfiltered_top;
                frame_is_p_q <= frame_is_p;
                frame_num_q <= frame_num;
                idr_id_q  <= idr_pic_id;
                qpd_q     <= slice_qp_delta;
            end
        end
    end
endmodule

`default_nettype wire
