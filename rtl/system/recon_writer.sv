// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Write filtered samples to alternating reference pictures in planar Y, Cb, Cr order.
// Pulse frame_start before the first word and wait for commit_pulse before starting again.
// Hold valid, coordinates, flags and samples until ready. Send the first sample in bits
// 31:24 with keep 1111 for four samples or 1100 for a chroma pair. Mark the final four
// samples of the last Cr line with final_frame_last and stop after that transfer.
//
// The address register feeds a packer that can accept one word per clock. A FIFO absorbs
// partial and full 16-byte beats while the memory port issues a command then data, at
// best one write per two clocks. Commit requires the exact picture byte count and all
// write responses. On the commit pulse ref_base identifies the completed picture.
`default_nettype none
(* use_dsp = "no" *)
module recon_writer #(
    parameter int W = 1280,
    parameter int H = 720,
    parameter logic [27:0] PIC0_BASE = 28'h0000000,
    parameter logic [27:0] PIC1_BASE = 28'h0200000,
    localparam int X_W = ($clog2(W)>1)?$clog2(W):1,
    localparam int Y_W = ($clog2(H)>1)?$clog2(H):1
)(
    input wire clk, rst, frame_start,
    // Filter output in plane coordinates. Plane numbers 0, 1 and 2 denote Y, Cb and Cr.
    input wire final_valid,
    output wire final_ready,
    input wire [1:0] final_plane,
    input wire [X_W-1:0] final_x,
    input wire [Y_W-1:0] final_y,
    input wire [31:0] final_pixels,
    input wire [3:0] final_keep,
    input wire final_frame_last,
    // Completed reference picture and sticky error indication.
    output logic commit_pulse,
    output logic [27:0] ref_base,
    output logic reference_valid,
    output logic [15:0] commit_count,
    output logic fault,
    // Single-beat writes with byte strobes and one response pulse per command.
    output wire m_cmd_valid,
    input wire m_cmd_ready,
    output wire m_cmd_we,
    output wire [27:0] m_cmd_addr,
    output wire [7:0] m_cmd_len,
    output wire m_wdata_valid,
    input wire m_wdata_ready,
    output wire [127:0] m_wdata,
    output wire [15:0] m_wstrb,
    output wire m_wlast,
    input wire m_wresp_valid,
    output wire m_rdata_ready
);

    localparam int FRAME_BYTES = W*H*3/2;
    localparam int FD = 16;                       // beat FIFO depth

    logic active, bank, ended;
    int unsigned byte_count, outstanding;

    // ---- Planar byte address ----
    // A four-sample word starts on a four-byte boundary. Chroma also permits a single
    // pair at either half of the word. No legal input spans two memory beats.
    int width_c, height_c, base_c, addr_c, nbytes_c;
    logic coord_ok, true_last;
    always_comb begin
        width_c = (final_plane == 0) ? W : W/2;
        height_c = (final_plane == 0) ? H : H/2;
        base_c = (final_plane == 0) ? 0 : W*H + ((final_plane == 2) ? W*H/4 : 0);
        addr_c = base_c + int'(final_y)*width_c + int'(final_x);
        nbytes_c = (final_keep == 4'b1100) ? 2 : 4;
        coord_ok = final_plane <= 2 && int'(final_x)<width_c && int'(final_y)<height_c &&
            !final_x[0] && ((final_plane == 0) ?
                (final_x[1:0] == 0 && final_keep == 15) :
                ((final_x[1] && final_keep == 12) ||
                 (!final_x[1] && (final_keep == 12 || final_keep == 15))));
        true_last = final_plane == 2 && int'(final_x) == W/2-4 &&
                    int'(final_y) == H/2-1 && final_keep == 15;
    end
    logic        s1_v, s1_ok, s1_true_last, s1_last;
    logic [27:0] s1_addr;
    logic [2:0]  s1_nbytes;
    logic [31:0] s1_pixels;

    // ---- Pair placement and byte enables ----
    logic [127:0] packed_data;
    logic [15:0]  packed_keep;
    logic [27:0]  packed_addr;
    wire  pk_empty  = packed_keep == 0;
    wire  same_beat = pk_empty || packed_addr == {s1_addr[27:4], 4'b0000};
    // Reverse the bytes within each pair so the first sample goes to the lower address.
    wire [15:0] first_pair = {s1_pixels[23:16], s1_pixels[31:24]};
    wire [15:0] last_pair  = {s1_pixels[7:0], s1_pixels[15:8]};
    wire [15:0] pair_data [2];
    assign pair_data[0] = s1_addr[1] ? last_pair : first_pair;
    assign pair_data[1] = s1_addr[1] ? first_pair : last_pair;
    logic [15:0]  word_keep, merge_keep;
    always_comb begin
        word_keep = '0;
        for (int i = 0; i < 4; i++)
            if (i < int'(s1_nbytes))
                word_keep[int'(s1_addr[3:0])+i] = 1'b1;
        merge_keep = (same_beat ? packed_keep : '0) | word_keep;
    end
    wire merge_full = &merge_keep;

    // ---- Beat FIFO ----
    // One extra slot lets the packer start another beat while filling the last free entry.
    // Only a push makes a slot visible to the issuer.
    localparam int IW = $clog2(FD+1);
    (* ram_style = "distributed" *) logic [127:0] f_data [FD+1];
    (* ram_style = "distributed" *) logic [15:0]  f_keep [FD+1];
    (* ram_style = "distributed" *) logic [27:0]  f_addr [FD+1];
    logic [IW-1:0] f_wp, f_rp;
    wire [IW-1:0] next_wp = f_wp == IW'(FD) ? '0 : f_wp + 1'b1;
    wire [IW-1:0] data_wp = same_beat ? f_wp : next_wp;
    logic [$clog2(FD):0]   f_n;
    wire f_room = int'(f_n) < FD;

    // Close a beat when full, when the address leaves it or at picture end. A last word
    // in a different beat needs a second push, so keep that word in the input register.
    logic        push;
    logic [15:0]  push_keep;
    logic [27:0]  push_addr;
    logic        s1_take;
    always_comb begin
        push = 1'b0; push_keep = merge_keep;
        push_addr = {s1_addr[27:4], 4'b0000};
        s1_take = 1'b0;
        if (s1_v && active && !ended && f_room) begin
            if (same_beat) begin
                s1_take = 1'b1;
                push = merge_full || s1_last;
            end else begin
                push = 1'b1;
                push_keep = packed_keep; push_addr = packed_addr;
                s1_take = !s1_last;
            end
        end
    end
    assign final_ready = !rst && active && !ended && (!s1_v || s1_take);

    // ---- Memory issue ----
    // The head stays in the queue until both its command and its data have transferred.
    typedef enum logic [1:0] {I_IDLE, I_CMD, I_DATA} istate_t;
    istate_t istate;
    assign m_cmd_valid   = !rst && istate == I_CMD;
    assign m_cmd_we      = 1'b1;
    assign m_cmd_addr    = (bank ? PIC1_BASE : PIC0_BASE) + f_addr[f_rp];
    assign m_cmd_len     = '0;
    assign m_wdata_valid = !rst && istate == I_DATA;
    assign m_wdata       = f_data[f_rp];
    assign m_wstrb       = f_keep[f_rp];
    assign m_wlast       = 1'b1;
    assign m_rdata_ready = 1'b0;
    wire cmd_accept = m_cmd_valid && m_cmd_ready;
    wire pop = m_wdata_valid && m_wdata_ready;

    // ---- FIFO writes ----
    // Clear unused pairs when opening a beat. Data reaches its slot one clock after the merge.
    // Even on simultaneous push and pop the issuer must send a command before reading that data.
    logic data_we_q;
    logic [IW-1:0] data_wp_q;
    for (genvar i = 0; i < 8; i++) begin : g_pair
        always_ff @(posedge clk) begin
            if (rst || (s1_take && (!same_beat || pk_empty) && !word_keep[2*i]))
                packed_data[16*i +: 16] <= 16'd0;
            else if (s1_take && word_keep[2*i])
                packed_data[16*i +: 16] <= pair_data[i%2];
        end
    end
    always_ff @(posedge clk) begin
        data_we_q <= !rst && s1_take;
        if (s1_take) data_wp_q <= data_wp;
        if (data_we_q) f_data[data_wp_q] <= packed_data;
        if (push) begin
            f_keep[f_wp] <= push_keep; f_addr[f_wp] <= push_addr;
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            active <= 0; bank <= 0; ended <= 0;
            byte_count <= 0; outstanding <= 0;
            commit_pulse <= 0; ref_base <= 0; reference_valid <= 0;
            commit_count <= 0; fault <= 0;
            s1_v <= 0; s1_ok <= 0; s1_true_last <= 0; s1_last <= 0;
            s1_addr <= 0; s1_nbytes <= 0; s1_pixels <= 0;
            packed_keep <= 0; packed_addr <= 0;
            f_wp <= 0; f_rp <= 0; f_n <= 0; istate <= I_IDLE;
        end else begin
            commit_pulse <= 0;

            // Plane bases, strides and legal x coordinates are even. An odd x sets fault
            // at the packer but does not suppress the write at the rounded-down address.
            if (final_valid && final_ready) begin
                s1_v <= 1; s1_ok <= coord_ok; s1_true_last <= true_last;
                s1_last <= final_frame_last; s1_addr <= {addr_c[27:1], 1'b0};
                s1_nbytes <= 3'(nbytes_c); s1_pixels <= final_pixels;
            end else if (s1_take) begin
                s1_v <= 0;
            end

            // Count samples at the packer so a stalled final word counts exactly once.
            if (push) f_wp <= next_wp;
            if (s1_take) begin
                if (!s1_ok || byte_count + 32'(s1_nbytes) > FRAME_BYTES) fault <= 1;
                byte_count <= byte_count + 32'(s1_nbytes);
                if (s1_last) begin
                    if (s1_true_last && byte_count + 32'(s1_nbytes) == FRAME_BYTES) ended <= 1;
                    else fault <= 1;
                end
            end
            if (s1_v && active && !ended && f_room) begin
                if (same_beat) begin
                    if (merge_full || s1_last) begin
                        packed_keep <= '0;
                    end else begin
                        packed_keep <= merge_keep;
                        packed_addr <= {s1_addr[27:4], 4'b0000};
                    end
                end else if (!s1_last) begin
                    packed_keep <= merge_keep;
                    packed_addr <= {s1_addr[27:4], 4'b0000};
                end else begin
                    packed_keep <= '0;      // Keep the last word for a separate beat.
                end
            end

            // Return to command issue directly when another beat is waiting or arrives on this pop.
            unique case (istate)
                I_IDLE: if (f_n != 0) istate <= I_CMD;
                I_CMD:  if (m_cmd_ready) istate <= I_DATA;
                I_DATA: if (m_wdata_ready) begin
                    f_rp <= f_rp == IW'(FD) ? '0 : f_rp + 1'b1;
                    istate <= (f_n > 1 || push) ? I_CMD : I_IDLE;
                end
                default: istate <= I_IDLE;
            endcase
            f_n <= f_n + ($clog2(FD)+1)'(push) - ($clog2(FD)+1)'(pop);

            case ({cmd_accept, m_wresp_valid})
                2'b10: outstanding <= outstanding + 1;
                2'b01: outstanding <= outstanding - 1;
                default: ;
            endcase
            if (m_wresp_valid) begin
                assert (outstanding != 0) else $fatal(1, "recon_writer: unsolicited write response");
                if (outstanding == 0) fault <= 1;
            end

            if (frame_start) begin
                if (active || outstanding != 0 || f_n != 0 || !pk_empty) fault <= 1;
                else begin active <= 1; byte_count <= 0; ended <= 0; end
            end

            // ---- Reference handover ----
            // Switch banks only after all responses arrive and every local stage drains without fault.
            if (active && ended && f_n == 0 && istate == I_IDLE && pk_empty && !s1_v
                && outstanding == 0 && !fault) begin
                commit_pulse <= 1;
                ref_base <= bank ? PIC1_BASE : PIC0_BASE;
                bank <= ~bank;
                reference_valid <= 1;
                commit_count <= commit_count + 1;
                active <= 0;
            end
        end
    end
endmodule
`default_nettype wire
