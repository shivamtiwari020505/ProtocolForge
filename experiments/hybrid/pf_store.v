// SPDX-License-Identifier: Apache-2.0
`timescale 1ns/1ps
`default_nettype none

// Four striped single-port SRAMs. Issue the next PC before the edge
// which retires the current instruction. Lane zero follows lane three
// in the next row. The engine checks the full, unwrapped end address.
module pf_store (
    input wire clk, start, running, append,
    input wire [7:0] fetch, index, tail,
    input wire [15:0] data,
    output reg [63:0] bundle
);
    wire [7:0] addr = start ? 8'd0 : running ? fetch : index;
    reg [1:0] lane;
    always @(posedge clk) lane <= addr[1:0];
    wire [63:0] q;
    genvar n;
    generate for (n=0; n<4; n=n+1) begin : stripe
        wire write_lane = append && tail[1:0] == n;
        wire [5:0] row = addr[7:2] + {5'd0,addr[1:0] > n};
        RM_IHPSG13_1P_64x16_c2 ram (
            .A_CLK(clk), .A_MEN(1'b1), .A_DLY(1'b1),
            .A_WEN(write_lane), .A_REN(!write_lane),
            .A_ADDR(write_lane ? tail[7:2] : row),
            .A_DIN(data), .A_DOUT(q[n*16+:16])
        );
    end endgenerate
    always @* begin
        case (lane)
            0: bundle = q;
            1: bundle = {q[15:0],q[63:16]};
            2: bundle = {q[31:0],q[63:32]};
            default: bundle = {q[47:0],q[63:48]};
        endcase
    end
endmodule
`default_nettype wire
