// SPDX-License-Identifier: Apache-2.0
`timescale 1ns/1ps
`default_nettype none

// Each request transfers a single nibble or selects a register. The host
// holds the bundle stable until ACK, with two clocks of setup before REQ.
module pf_link (
    input  wire       clk, resetn,
    input  wire [7:0] ui,
    input  wire       running, irq,
    output wire [7:0] uo,
    output reg  [4:0] addr,
    output wire [7:0] wdata,
    output wire       write_byte, read_byte,
    input  wire       writable, write_ok, read_ok,
    input  wire [7:0] rdata
);
    (* ASYNC_REG = "TRUE" *) reg req_meta, req_sync;
    reg [6:0] payload;
    reg ack, pending, error;
    reg [3:0] response;
    reg [3:0] low_latch, high_snapshot;
    localparam IDLE = 2'd0, HAVE_LOW = 2'd1, HAVE_READ = 2'd2;
    reg [1:0] phase;
    wire [4:0] arg = payload[4:0];
    wire commit = !pending && (req_sync != ack);
    wire sel = payload[6:5] == 2'b00;
    wire wlo = payload[6:5] == 2'b01 && !arg[4] && phase == IDLE && writable;
    wire whi = payload[6:5] == 2'b10 && !arg[4] && phase == HAVE_LOW && write_ok;
    wire rlo = payload[6:5] == 2'b11 && arg == 0 && phase == IDLE && read_ok;
    wire rhi = payload[6:5] == 2'b11 && arg == 1 && phase == HAVE_READ;

    assign uo = {ack, error, running, irq, response};
    assign wdata = {arg[3:0], low_latch};
    assign write_byte = commit && whi;
    assign read_byte = commit && rlo;

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            req_meta <= 0;
            req_sync <= 0;
            payload <= 0;
            ack <= 0;
            pending <= 0;
            phase <= IDLE;
            addr <= 0;
            low_latch <= 0;
            high_snapshot <= 0;
            error <= 0;
            response <= 0;
        end else begin
            req_meta <= ui[7];
            req_sync <= req_meta;
            payload <= ui[6:0];
            pending <= commit;
            if (pending)
                ack <= ~ack;
            if (commit) begin
                phase <= IDLE;
                error <= !(sel || wlo || whi || rlo || rhi);
                response <= 0;
                if (sel)
                    addr <= arg;
                if (wlo) begin
                    low_latch <= arg[3:0];
                    phase <= HAVE_LOW;
                end
                if (rlo) begin
                    response <= rdata[3:0];
                    high_snapshot <= rdata[7:4];
                    phase <= HAVE_READ;
                end
                if (rhi)
                    response <= high_snapshot;
            end
        end
    end
endmodule

`default_nettype wire
