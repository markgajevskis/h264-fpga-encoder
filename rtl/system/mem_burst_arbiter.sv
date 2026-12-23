// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Share one memory burst port among clients in round-robin order.
// Commands pass combinationally when the selected tag queue has space. Hold each valid
// command or beat until ready. A write blocks all commands from the clock after acceptance
// through the last data transfer. The next command need not wait for the write response.
// Return reads and write responses in order within each direction, after command acceptance.
// A reader may stall its burst. Each write response takes one clock and cannot be stalled.
`default_nettype none
module mem_burst_arbiter #(
    parameter int N_CLIENTS = 2,
    parameter int TAG_DEPTH = 8
) (
    input wire clk,
    input wire rst,
    // One command port per client. Length is beats minus one.
    input wire [N_CLIENTS-1:0] c_cmd_valid,
    output logic [N_CLIENTS-1:0] c_cmd_ready,
    input wire [N_CLIENTS-1:0] c_cmd_we,
    input wire [N_CLIENTS-1:0][mem_burst_pkg::ADDR_W-1:0] c_cmd_addr,
    input wire [N_CLIENTS-1:0][7:0] c_cmd_len,
    // Write data, byte enables and response pulses.
    input wire [N_CLIENTS-1:0] c_wdata_valid,
    output logic [N_CLIENTS-1:0] c_wdata_ready,
    input wire [N_CLIENTS-1:0][mem_burst_pkg::DATA_W-1:0] c_wdata,
    input wire [N_CLIENTS-1:0][mem_burst_pkg::DATA_BYTES-1:0] c_wstrb,
    input wire [N_CLIENTS-1:0] c_wlast,
    output logic [N_CLIENTS-1:0] c_wresp_valid,
    // Read data and end of burst for the selected reader.
    output logic [N_CLIENTS-1:0] c_rdata_valid,
    input wire [N_CLIENTS-1:0] c_rdata_ready,
    output logic [N_CLIENTS-1:0][mem_burst_pkg::DATA_W-1:0] c_rdata,
    output logic [N_CLIENTS-1:0] c_rlast,
    // Shared memory port with independent read and write returns.
    output logic m_cmd_valid,
    input wire m_cmd_ready,
    output logic m_cmd_we,
    output logic [mem_burst_pkg::ADDR_W-1:0] m_cmd_addr,
    output logic [7:0] m_cmd_len,
    output logic m_wdata_valid,
    input wire m_wdata_ready,
    output logic [mem_burst_pkg::DATA_W-1:0] m_wdata,
    output logic [mem_burst_pkg::DATA_BYTES-1:0] m_wstrb,
    output logic m_wlast,
    input wire m_wresp_valid,
    input wire m_rdata_valid,
    output logic m_rdata_ready,
    input wire [mem_burst_pkg::DATA_W-1:0] m_rdata,
    input wire m_rlast
);
    import mem_burst_pkg::*;
    localparam int CW = (N_CLIENTS > 1) ? $clog2(N_CLIENTS) : 1;
    localparam int QW = (TAG_DEPTH > 1) ? $clog2(TAG_DEPTH) : 1;
    logic [CW-1:0] read_client [TAG_DEPTH], write_tag_client [TAG_DEPTH];
    logic [7:0] read_len [TAG_DEPTH];
    logic [QW-1:0] read_head, read_tail, write_head, write_tail;
    logic [QW:0] read_count, write_count;
    logic [CW-1:0] rr, selected, locked_client, write_client;
    logic locked, found, write_active;
    logic [7:0] write_left, read_index;
    wire push = m_cmd_valid && m_cmd_ready;
    wire read_push = push && !m_cmd_we;
    wire write_push = push && m_cmd_we;
    wire read_pop = (read_count != 0) && m_rdata_valid && m_rdata_ready && m_rlast;
    wire write_pop = (write_count != 0) && m_wresp_valid;

    initial begin
        assert (N_CLIENTS > 0 && TAG_DEPTH > 0)
            else $fatal(1, "mem_burst_arbiter: N_CLIENTS and TAG_DEPTH must be positive");
    end

    // ---- Selection and routing ----
    // A stalled command keeps its client even if a higher priority request arrives.
    always_comb begin
        selected = locked_client;
        found = locked;
        for (int offset = 0; offset < N_CLIENTS; offset++) begin
            if (!found && c_cmd_valid[(int'(rr) + offset) % N_CLIENTS]) begin
                selected = CW'((int'(rr) + offset) % N_CLIENTS);
                found = 1;
            end
        end
        m_cmd_we = c_cmd_we[selected];
        m_cmd_valid = !rst && found && !write_active &&
            (m_cmd_we ? (int'(write_count) < TAG_DEPTH) : (int'(read_count) < TAG_DEPTH));
        m_cmd_addr = c_cmd_addr[selected];
        m_cmd_len = c_cmd_len[selected];

        c_wdata_ready = '0;
        m_wdata_valid = !rst && write_active && c_wdata_valid[write_client];
        m_wdata = c_wdata[write_client];
        m_wstrb = c_wstrb[write_client];
        m_wlast = c_wlast[write_client];
        if (!rst && write_active) c_wdata_ready[write_client] = m_wdata_ready;

        c_wresp_valid = '0;
        c_rdata_valid = '0;
        // All clients see the data. Only the reader at the head can accept it.
        c_rdata = {N_CLIENTS{m_rdata}};
        c_rlast = '0;
        m_rdata_ready = 0;
        if (!rst && write_count != 0)
            c_wresp_valid[write_tag_client[write_head]] = m_wresp_valid;
        if (!rst && read_count != 0) begin
            c_rdata_valid[read_client[read_head]] = m_rdata_valid;
            c_rlast[read_client[read_head]] = m_rlast;
            m_rdata_ready = c_rdata_ready[read_client[read_head]];
        end
    end
    // Keep this path separate because the memory port can derive ready from the command direction.
    always_comb begin
        c_cmd_ready = '0;
        if (m_cmd_valid) c_cmd_ready[selected] = m_cmd_ready;
    end

    // ---- Outstanding bursts ----
    // Queue one tag per accepted command. Retire a read on its final transfer and a write on response.
    always_ff @(posedge clk) begin
        if (rst) begin
            read_head <= '0;
            read_tail <= '0;
            read_count <= '0;
            write_head <= '0;
            write_tail <= '0;
            write_count <= '0;
            rr <= '0;
            locked <= 0;
            locked_client <= '0;
            write_client <= '0;
            write_active <= 0;
            write_left <= '0;
            read_index <= '0;
        end else begin
            if (m_cmd_valid && !m_cmd_ready) begin
                locked <= 1;
                locked_client <= selected;
            end
            if (push) begin
                assert (int'(m_cmd_addr) % DATA_BYTES == 0) else $fatal(1, "mem_burst_arbiter: unaligned burst address");
                assert (int'(m_cmd_len) < MAX_BEATS) else $fatal(1, "mem_burst_arbiter: burst exceeds MAX_BEATS");
                assert (int'(m_cmd_addr[11:0]) + (int'(m_cmd_len)+1)*DATA_BYTES <= 4096)
                    else $fatal(1, "mem_burst_arbiter: burst crosses a 4 KiB boundary");
                if (m_cmd_we) begin
                    write_tag_client[write_tail] <= selected;
                    write_tail <= (int'(write_tail) == TAG_DEPTH-1) ? '0 : write_tail + 1'b1;
                end else begin
                    read_client[read_tail] <= selected;
                    read_len[read_tail] <= m_cmd_len;
                    read_tail <= (int'(read_tail) == TAG_DEPTH-1) ? '0 : read_tail + 1'b1;
                end
                rr <= (int'(selected) == N_CLIENTS-1) ? '0 : selected + 1'b1;
                locked <= 0;
                if (m_cmd_we) begin
                    write_active <= 1;
                    write_client <= selected;
                    write_left <= m_cmd_len;
                end
            end
            if (m_wdata_valid && m_wdata_ready) begin
                assert (m_wlast == (write_left == 0))
                    else $fatal(1, "mem_burst_arbiter: write last flag disagrees with command length");
                if (write_left == 0) write_active <= 0;
                else write_left <= write_left - 1'b1;
            end
            if (m_wresp_valid) begin
                assert (write_count != 0) else $fatal(1, "mem_burst_arbiter: response without a pending write");
            end
            if (m_rdata_valid) begin
                assert (read_count != 0) else $fatal(1, "mem_burst_arbiter: read data without a pending read");
                assert (m_rlast == (read_index == read_len[read_head]))
                    else $fatal(1, "mem_burst_arbiter: read last flag disagrees with command length");
                if (m_rdata_ready) read_index <= m_rlast ? 8'd0 : read_index + 1'b1;
            end
            if (read_pop) read_head <= (int'(read_head) == TAG_DEPTH-1) ? '0 : read_head + 1'b1;
            if (write_pop) write_head <= (int'(write_head) == TAG_DEPTH-1) ? '0 : write_head + 1'b1;
            case ({read_push, read_pop})
                2'b10: read_count <= read_count + 1'b1;
                2'b01: read_count <= read_count - 1'b1;
                default: ;
            endcase
            case ({write_push, write_pop})
                2'b10: write_count <= write_count + 1'b1;
                2'b01: write_count <= write_count - 1'b1;
                default: ;
            endcase
        end
    end

`ifndef SYNTHESIS
    // Check that a write response does not come before the last data transfer of its burst.
    int unsigned unanswered_q;       // bursts with all data transferred and no response yet
    wire data_end = m_wdata_valid && m_wdata_ready && m_wlast;
    always_ff @(posedge clk) begin
        if (rst) unanswered_q <= 0;
        else begin
            if (m_wresp_valid && unanswered_q == 0 && !data_end)
                $fatal(1, "mem_burst_arbiter: write response before the end of the data");
            unanswered_q <= unanswered_q + 32'(data_end) - 32'(m_wresp_valid);
        end
    end
`endif
endmodule
`default_nettype wire
