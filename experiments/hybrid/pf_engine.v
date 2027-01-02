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
    input  wire [1:0]  arg_write,
    input  wire [7:0]  arg_data,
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
               RX_FULL = 4'd7, LINK_ERR = 4'd8, ARM_BUSY = 4'd9,
               STUFF_ERROR = 4'd10, ECHO_ERROR = 4'd11;

    reg [7:0] o, i, x, y;
    reg [1:0] arg_valid;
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
    wire shift_o = hybrid && word == 16'h0300;
    wire cap_i = hybrid && word == 16'h0301;
    wire echo_check = hybrid && word[15:6] == 10'h00d;
    // One serial LFSR per engine. Align all feedback taps to bit 15.
    localparam CRC_CAN = 2'd0, CRC_USB5 = 2'd1, CRC_USB16 = 2'd2, CRC_OFF = 2'd3;
    reg [1:0] crc_mode;
    reg [15:0] crc;
    wire crc_op = hybrid && word[15:5] == 11'h008;
    wire crc_init = crc_op && word[4:0] < 3;
    wire crc_read = crc_op && word[4:1] == 2;
    wire crc_byte = crc_op && word[4:1] == 3;
    wire crc_bit = crc_op && word[4];
    wire valid_crc = crc_init || (crc_mode != CRC_OFF && (crc_read || crc_byte || crc_bit));
    wire [7:0] crc_source = (crc_bit ? word[3] : word[0]) ? i : o;
    wire [2:0] crc_index = crc_bit ? word[2:0] :
                           crc_mode == CRC_CAN ? ~held[2:0] : held[2:0];
    wire feedback = crc[15] ^ crc_source[crc_index];
    wire [15:0] taps = crc_mode == CRC_CAN ? {15'h4599, 1'b0} :
                       crc_mode == CRC_USB5 ? {5'h05, 11'd0} : 16'h8005;
    wire [15:0] usb_crc;
    genvar k;
    generate
        for (k = 0; k < 16; k = k + 1) begin : reflect_usb
            assign usb_crc[k] = ~crc[15-k];
        end
    endgenerate
    wire [15:0] crc_result = crc_mode == CRC_CAN ? {1'b0, crc[15:1]} :
                             crc_mode == CRC_USB5 ? {11'd0, usb_crc[4:0]} : usb_crc;

    // One logical wire bit per slot. A stuff slot never shifts a data register.
    reg stuff_active, stuff_usb, stuff_last;
    reg [2:0] stuff_count;
    wire stuff_op = hybrid && word[15:5] == 11'h010;
    wire stuff_init = stuff_op && word[4:1] == 0;
    wire stuff_query = stuff_op && word[4:0] == 2;
    wire stuff_end = stuff_op && word[4:0] == 3;
    wire stuff_slot = stuff_op && word[4];
    wire stuff_rx = stuff_slot && word[3];
    wire stuff_tx = stuff_slot && !word[3];
    wire valid_stuff = stuff_init || (stuff_active && (stuff_query || stuff_end || stuff_slot));
    wire stuff_due = stuff_active && stuff_count == (stuff_usb ? 3'd6 : 3'd5);
    wire stuff_data = stuff_usb ? o[0] : o[7];
    wire stuff_wire = stuff_rx ? pins[word[2:0]] : stuff_due ? !stuff_last : stuff_data;
    wire stuff_fault = stuff_due && ((stuff_rx && stuff_wire == stuff_last) ||
                                    stuff_end || stuff_init || word == 0);
    // CALL and LOOP have a spare bit above the legacy address. For JMP
    // that same bit belongs to the condition and must never reach the PC.
    wire wide_target = hybrid && (word[15:8] == 8'hc0 ||
                                  word[15:8] == 8'h90 || word[15:8] == 8'h98);
    wire [8:0] target = jump_far ? {1'b0,ext[7:0]} :
                        {1'b0,wide_target && word[7],word[6:0]};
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
                 (crc_byte && held[2:0] != 3'd7) ||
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
        else if (!(legal || wide_target || drive_for || valid_pulse || valid_jump || valid_crc ||
                   valid_stuff || shift_o || cap_i || echo_check))
            reason = ILLEGAL;
        else if (echo_check && p[word[5:3]] != pins[word[2:0]]) reason = ECHO_ERROR;
        else if (stuff_fault)                   reason = STUFF_ERROR;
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
            4'h0: if (stuff_tx) next_p[word[2:0]] = stuff_wire;
            // Only SET, WRITE, DRIVE and PULSE_IN own this write path.
            // In particular, JMPF shares the opcode but has no pin mask.
            4'h1: if (legal || drive_for || pulse_in)
                next_p = (p & ~imm) |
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

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            stuff_active <= 0;
            stuff_usb <= 0;
            stuff_last <= 0;
            stuff_count <= 0;
        end else if (new_image || start) begin
            stuff_active <= 0;
            stuff_usb <= 0;
            stuff_last <= 0;
            stuff_count <= 0;
        end else if (running && !stopping) begin
            if (stuff_init || stuff_end) begin
                stuff_active <= stuff_init;
                stuff_usb <= word[0];
                stuff_last <= 0;
                stuff_count <= 0;
            end else if (stuff_slot) begin
                // CAN counts the inserted complement as the next run's first bit.
                // USB counts only ones, including the one ending SYNC.
                stuff_last <= stuff_wire;
                if (stuff_usb && !stuff_wire) stuff_count <= 0;
                else if (stuff_wire != stuff_last) stuff_count <= 1;
                else stuff_count <= stuff_count + 3'd1;
            end
        end
    end

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            crc_mode <= CRC_OFF;
            crc <= 0;
        end else if (new_image || start) begin
            crc_mode <= CRC_OFF;
            crc <= 0;
        end else if (running && !stopping) begin
            if (crc_init) begin
                crc_mode <= word[1:0];
                crc <= word[1:0] == CRC_CAN ? 16'd0 :
                       word[1:0] == CRC_USB5 ? 16'hf800 : 16'hffff;
            end else if (crc_byte || crc_bit) begin
                crc <= {crc[14:0], 1'b0} ^ (taps & {16{feedback}});
            end
        end
    end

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
            arg_valid <= 0;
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
            // One-shot arguments reuse the stopped shift registers. A new
            // image or a subsequent run without arguments starts at zero.
            arg_valid <= 0;
            o <= start && arg_valid[0] ? o : 8'd0;
            i <= start && arg_valid[1] ? i : 8'd0;
            x <= 0;
            y <= 0;
            p <= 0;
            d <= 0;
            oe <= 0;
        end else begin
            if (arg_write[0]) begin
                o <= arg_data;
                arg_valid[0] <= 1;
            end
            if (arg_write[1]) begin
                i <= arg_data;
                arg_valid[1] <= 1;
            end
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
                    4'h0: if (shift_o || cap_i || echo_check) begin
                        if (shift_o) o <= {o[6:0],1'b0};
                    end else if (crc_op) begin
                        if (crc_read) i <= word[0] ? crc_result[15:8] : crc_result[7:0];
                    end else if (stuff_op) begin
                        if (stuff_slot || stuff_query) z <= stuff_due;
                        if (stuff_tx && !stuff_due)
                            o <= stuff_usb ? {1'b0,o[7:1]} : {o[6:0],1'b0};
                        if (stuff_rx && !stuff_due)
                            i <= stuff_usb ? {stuff_wire,i[7:1]} : {i[6:0],stuff_wire};
                    end else case (word[2:0])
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
`ifdef PF_HYBRID_CONTROL
    // Decode the inputs independently of the execution enables under test.
    // The one-step proof leaves the current architectural state unconstrained.
    (* keep *) wire far_jump_ok = !(hybrid && word[15:8] == 8'h13) ||
        (next_p == p && next_d == d && !tx_pop && !rx_push && !stall &&
         next_pc == (take_branch ? {1'b0,ext[7:0]} : pc + 9'd2));
    (* keep *) wire target_ok =
        (!(hybrid && ((op == 4'hc && word[11:8] == 0) ||
                      (op == 4'h9 && word[10:8] == 0))) || target == {1'b0,word[7:0]}) &&
        (op != 4'h7 || target == {2'b0,word[6:0]});
`endif
`ifdef PF_ENGINE_PROOF
    `include "formal/parallel_assertions.svh"
`endif
endmodule

`default_nettype wire
