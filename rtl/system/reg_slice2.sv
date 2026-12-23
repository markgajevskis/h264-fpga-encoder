// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Two registers isolate the ready, valid and data paths between producer and consumer.
// Hold each valid word until ready. An empty slice presents it one clock after acceptance.
// Both ends can transfer every clock. After a full slice drains one word, s_ready returns next clock.
`default_nettype none
module reg_slice2 #(
    parameter int WIDTH = 32
) (
    input  wire             clk,
    input  wire             rst,
    // Input from the producer.
    input  wire             s_valid,
    output wire             s_ready,
    input  wire [WIDTH-1:0] s_data,
    // Output to the consumer.
    output wire             m_valid,
    input  wire             m_ready,
    output wire [WIDTH-1:0] m_data
);
    logic [WIDTH-1:0] buf_q [2];
    logic             rd_q, wr_q;
    logic [1:0]       count_q;

    assign s_ready = !rst && count_q != 2'd2;
    assign m_valid = count_q != 2'd0;
    assign m_data  = buf_q[rd_q];

    wire push = s_valid && s_ready;
    wire pop  = m_valid && m_ready;

    always_ff @(posedge clk) begin
        if (push) buf_q[wr_q] <= s_data;
        if (rst) begin
            rd_q <= 1'b0; wr_q <= 1'b0; count_q <= '0;
        end else begin
            if (push) wr_q <= ~wr_q;
            if (pop)  rd_q <= ~rd_q;
            count_q <= count_q + 2'(push) - 2'(pop);
        end
    end
endmodule
`default_nettype wire
