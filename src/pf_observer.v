// SPDX-License-Identifier: Apache-2.0
`timescale 1ns/1ps
`default_nettype none

// Classify the first qualified edge even while the issuer is stalled.
// No FIFO-ready or trace signal ever feeds the issue path.
module pf_observer (
    input  wire        clk, resetn, init, flush, clear_flags,
    input  wire        observe, stopping,
    input  wire [15:0] word, win_min, win_max, win_end,
    input  wire [23:0] stamp,
    input  wire [7:0]  pins, prev,
    output reg  [2:0]  result,
    output reg  [15:0] dt,
    output reg  [7:0]  sample,
    input  wire        read_trace,
    output reg  [7:0]  trace_byte,
    output wire [7:0]  trace_level,
    output reg         overflow
);
    localparam IDLE = 3'd0, BUSY = 3'd1, EARLY = 3'd2, PASS = 3'd3,
               LATE = 3'd4, MISS = 3'd5, CANCEL = 3'd6;
    reg [2:0] sense_pin, qualifier_pin;
    reg falling, qualified, qualifier_level;
    reg [15:0] age;

    wire [7:0] changed = pins ^ prev;
    wire hit = changed[sense_pin] && pins[sense_pin] != falling &&
               (!qualified || pins[qualifier_pin] == qualifier_level);
    wire arm = observe && word[15:12] == 4'hf;

    // age is the number for the NEXT potential match. On the final clock
    // a match wins over expiry, and both take precedence over normal HALT.
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            result <= IDLE;
            dt <= 0;
            sample <= 0;
            age <= 0;
            sense_pin <= 0;
            falling <= 0;
            qualified <= 0;
            qualifier_level <= 0;
            qualifier_pin <= 0;
        end else if (init) begin
            result <= IDLE;
            dt <= 0;
            sample <= 0;
            age <= 0;
        end else if (arm) begin
            {falling, sense_pin, qualified, qualifier_level, qualifier_pin} <= word[11:3];
            result <= BUSY;
            age <= 16'd1;
            dt <= 0;
            sample <= 0;
        end else if (result == BUSY) begin
            if (observe && (hit || age == win_end)) begin
                dt <= age;
                sample <= pins;
                if (!hit)                result <= MISS;
                else if (age < win_min)  result <= EARLY;
                else if (age <= win_max) result <= PASS;
                else                     result <= LATE;
            end else if (stopping) begin
                result <= CANCEL;
                dt <= 0;
                sample <= 0;
            end else if (observe) begin
                age <= age + 16'd1;
            end
        end
    end

    reg [7:0] watch_mask;
    reg [2:0] byte_index;
    wire capture = word[15:12] == 4'hb;
    wire push = observe && (capture || |(watch_mask & changed));
    wire [7:0] tag = capture ? word[7:0] : 8'd0;
    wire full, empty;
    wire [3:0] count;
    wire [39:0] head;
    wire pop = read_trace && byte_index == 4;
    assign trace_level = {1'b0,byte_index,count};

    sync_fifo #(.DATA_WIDTH(40)) records (
        .clk(clk), .resetn(resetn), .clear(init || flush),
        .wr_en(push), .wr_data({tag,pins,stamp}),
        .rd_en(pop), .rd_data(head),
        .empty(empty), .full(full), .count(count)
    );

    always @* begin
        case (byte_index)
            0: trace_byte = head[7:0];
            1: trace_byte = head[15:8];
            2: trace_byte = head[23:16];
            3: trace_byte = head[31:24];
            default: trace_byte = head[39:32];
        endcase
    end

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            byte_index <= 0;
            overflow <= 0;
            watch_mask <= 0;
        end else begin
            if (init || flush) byte_index <= 0;
            else if (read_trace && !empty)
                byte_index <= pop ? 3'd0 : byte_index + 3'd1;
            if (init || clear_flags) overflow <= 0;
            if (push && full) overflow <= 1;
            if (init) watch_mask <= 0;
            else if (observe && word[15:12] == 4'he)
                watch_mask <= word[7:0];
        end
    end
endmodule

`default_nettype wire
