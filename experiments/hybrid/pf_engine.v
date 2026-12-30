// SPDX-License-Identifier: Apache-2.0
`timescale 1ns/1ps
`default_nettype none

// Single issue execution. A synchronous SRAM window supplies up to four words.
// A held PC gives DELAY and WAIT exactly one probe per clock.
module pf_engine (
    input  wire        clk, resetn,
    input  wire        new_image, start, abort_run, clear_flags,
    input  wire [8:0]  length,
    input  wire        hybrid,
    input  wire [47:0] ext,
    output wire [7:0]  fetch,
    input  wire [15:0] word, wait_limit,
    input  wire [7:0]  pins, prev, allow_mask, od_mask,
    input  wire [7:0]  tx_head,
    input  wire        tx_empty, rx_full,
    output wire        tx_pop, rx_push,
    output wire [7:0]  rx_data,
    input  wire [2:0]  result,
    output wire        observe, stopping,
    output reg         running, user_irq,
    output reg  [3:0]  cause,
    output reg  [8:0]  pc,
    output reg  [23:0] stamp,
    output wire [7:0]  pin_out, pin_oe
);
    localparam HALT = 4'd1, ABORTED = 4'd2, FETCH_OOB = 4'd3,
               ILLEGAL = 4'd4, WAIT_TIMEOUT = 4'd5, TX_EMPTY = 4'd6,
               RX_FULL = 4'd7, LINK_ERR = 4'd8, ARM_BUSY = 4'd9;

    reg [7:0] o, i, x, y;
    reg [8:0] link;
    reg [7:0] p, d, oe;
    reg       z, link_valid;
    reg [15:0] held;
    wire [3:0] op = word[15:12];
    wire [7:0] imm = word[7:0];
    // These headers were illegal in legacy mode. Extension words never
    // retire independently or drive the observer as instructions.
    wire drive_for = hybrid && word[15:8] == 8'h11;
    wire pulse_in = hybrid && word[15:8] == 8'h12;
    wire jump_far = hybrid && word[15:8] == 8'h13;
    wire [8:0] target = jump_far ? {1'b0,ext[7:0]} : {2'b0,word[6:0]};
    wire [2:0] pin = word[10:8];
    wire [2:0] wait_pin = word[9:7];
    wire [4:0] cond = jump_far ? word[4:0] : word[11:7];
    wire [8:0] pc_inc = pc + (pulse_in ? 9'd4 : drive_for || jump_far ? 9'd2 : 9'd1);
    wire [8:0] phase2 = {1'b0,ext[23:16]} + 9'd1;
    wire [8:0] last_tick = phase2 + {1'b0,ext[31:24]};
    wire [8:0] sample_tick = ext[40:32];
    wire valid_pulse = pulse_in && ext[47:44] == 0 && sample_tick <= last_tick;
    wire valid_jump = jump_far && !word[7:5] && cond != 7 && cond <= 28 && !ext[15:8];
    wire [7:0] counter = word[11] ? y : x;
    wire legal;
    pf_decode decode (.word(word), .legal(legal));

    reg wait_match, take_branch;
    always @* begin
        case (word[11:10])
            2'd0: wait_match = !pins[wait_pin];
            2'd1: wait_match =  pins[wait_pin];
            2'd2: wait_match =  pins[wait_pin] && !prev[wait_pin];
            default: wait_match = !pins[wait_pin] && prev[wait_pin];
        endcase
        case (cond)
            0: take_branch = 1;
            1: take_branch = z;
            2: take_branch = !z;
            3: take_branch = !tx_empty;
            4: take_branch = tx_empty;
            5: take_branch = !rx_full;
            6: take_branch = rx_full;
            24: take_branch = result == 1;
            25: take_branch = result == 3;
            26: take_branch = result == 2;
            27: take_branch = result == 4;
            28: take_branch = result == 5;
            default: take_branch = pins[cond[2:0]] == cond[4];
        endcase
    end

    wire [15:0] next_held = held + 16'd1;
    wire stall = (drive_for && held[7:0] != ext[15:8]) ||
                 (pulse_in && held[8:0] != last_tick) ||
                 (op == 4'h5 && held[11:0] != word[11:0]) ||
                 (op == 4'h6 && !wait_match);
    wire redirect = ((op == 7 || jump_far) && take_branch) ||
                    (op == 9 && counter != 1) || op == 12;
    wire [8:0] next_pc = stall ? pc : word == 4 ? link : redirect ? target : pc_inc;
    assign fetch = next_pc[7:0];

    reg [3:0] reason;
    always @* begin
        reason = 0;
        if (abort_run)                         reason = ABORTED;
        else if (pc >= length || pc_inc > length) reason = FETCH_OOB;
        else if (!(legal || drive_for || valid_pulse || valid_jump))
            reason = ILLEGAL;
        else if (word == 0)                    reason = HALT;
        else if (word == 1 && tx_empty)        reason = TX_EMPTY;
        else if (word == 2 && rx_full)         reason = RX_FULL;
        else if (word == 4 && !link_valid)     reason = LINK_ERR;
        else if (op == 4'hc && link_valid)     reason = LINK_ERR;
        else if (op == 4'hf && result == 1)    reason = ARM_BUSY;
        else if (op == 4'h6 && !wait_match && next_held == wait_limit)
            reason = WAIT_TIMEOUT;
    end

    assign stopping = running && reason != 0;
    assign observe = running && (reason == 0 || reason == HALT);
    assign tx_pop = running && !stopping && word == 1;
    assign rx_push = running && !stopping && word == 2;
    assign rx_data = i;
    assign pin_out = p & ~od_mask;
    assign pin_oe = oe;

    reg [7:0] next_p, next_d;
    always @* begin
        next_p = p;
        next_d = d;
        case (op)
            // WRITE selects the matching bit of O for each enabled lane.
            // SET broadcasts its immediate level. Both use the same OE path.
            4'h1: next_p = (p & ~imm) |
                           (imm & (drive_for ? ext[7:0] :
                                   pulse_in ? (held[8:0] < phase2 ? ext[7:0] : ext[15:8]) :
                                   word[10] ? o : {8{word[11]}}));
            4'h2: next_d = word[11] ? d | imm : d & ~imm;
            4'h3: next_p[pin] = word[11] ? o[0] : o[7];
            default: begin end
        endcase
    end

    reg [7:0] cmp_data, mov_data;
    always @* begin
        case (word[11:10])
            0: cmp_data = o;
            1: cmp_data = i;
            2: cmp_data = x;
            default: cmp_data = y;
        endcase
        case (word[9:8])
            0: mov_data = o;
            1: mov_data = i;
            2: mov_data = x;
            default: mov_data = y;
        endcase
    end
    wire [7:0] load_data = op == 4'h8 ? imm : mov_data;

    // Stop retains the faulting PC and T. Updating OE from the next pin
    // state prevents stale enables on RUN and glitches on open-drain pins.
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            running <= 0;
            user_irq <= 0;
            cause <= 0;
            pc <= 0;
            stamp <= 0;
            held <= 0;
            link <= 0;
            link_valid <= 0;
            z <= 0;
            o <= 0;
            i <= 0;
            x <= 0;
            y <= 0;
            p <= 0;
            d <= 0;
            oe <= 0;
        end else if (new_image || start) begin
            running <= start;
            user_irq <= 0;
            cause <= 0;
            pc <= 0;
            stamp <= 0;
            held <= 0;
            link <= 0;
            link_valid <= 0;
            z <= 0;
            o <= 0;
            i <= 0;
            x <= 0;
            y <= 0;
            p <= 0;
            d <= 0;
            oe <= 0;
        end else begin
            if (clear_flags) begin
                user_irq <= 0;
                cause <= 0;
            end
            if (stopping) begin
                cause <= reason;
                running <= 0;
                oe <= 0;
            end else if (running) begin
                stamp <= stamp + 24'd1;
                held <= stall ? next_held : 16'd0;
                pc <= next_pc;
                p <= next_p;
                d <= next_d;
                oe <= allow_mask & next_d & ~(od_mask & next_p);
                case (op)
                    4'h0: case (word[2:0])
                        1: o <= tx_head;
                        2: i <= 0;
                        3: user_irq <= 1;
                        4: begin
                            link_valid <= 0;
                        end
                        default: begin end
                    endcase
                    4'h1: if (pulse_in && held[8:0] == sample_tick)
                        i <= {i[6:0],pins[ext[43:41]]};
                    4'h3: o <= word[11] ? {1'b0,o[7:1]} : {o[6:0],1'b0};
                    4'h4: i <= word[0] ? pins : // SAMPLE uses the same synchronized bus as IN
                               word[11] ? {pins[pin],i[7:1]} : {i[6:0],pins[pin]};
                    4'h8, 4'hd: case (word[11:10])
                        0: o <= load_data;
                        1: i <= load_data;
                        2: x <= load_data;
                        3: y <= load_data;
                    endcase
                    4'h9: begin
                        if (word[11]) y <= counter - 8'd1;
                        else          x <= counter - 8'd1;
                    end
                    4'ha: z <= cmp_data == imm;
                    4'hc: begin
                        link <= pc_inc;
                        link_valid <= 1;
                    end
                    default: begin end
                endcase
            end
        end
    end
`ifdef PF_ENGINE_PROOF
    `include "formal/parallel_assertions.svh"
`endif
endmodule

`default_nettype wire
