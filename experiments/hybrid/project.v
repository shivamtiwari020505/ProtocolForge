// SPDX-License-Identifier: Apache-2.0
`timescale 1ns/1ps
`default_nettype none

// Legacy 128 or 2x64 words. Command 9 enables two 256-word images.
module tt_um_protocolforge (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena, clk, rst_n
);
    wire selected = rst_n && ena;
    (* ASYNC_REG = "TRUE" *) reg release_meta, resetn;
    always @(posedge clk or negedge selected) begin
        if (!selected) begin
            release_meta <= 0;
            resetn <= 0;
        end else begin
            release_meta <= 1;
            resetn <= release_meta;
        end
    end

    // Release B one clock after the common synchronizer. Its local reset
    // drives only B. Both engines are ready before the first host commit.
    reg resetn_b;
    always @(posedge clk or negedge resetn) begin
        if (!resetn) resetn_b <= 0;
        else resetn_b <= 1;
    end

    (* ASYNC_REG = "TRUE" *) reg [7:0] meta, pins;
    reg [7:0] prev;
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            meta <= 0;
            pins <= 0;
            prev <= 0;
        end else begin
            meta <= uio_in;
            pins <= meta;
            prev <= pins;
        end
    end

    wire [4:0] addr;
    wire [7:0] wdata;
    wire write_byte, read_byte;
    reg writable, write_ok, read_ok;
    reg [7:0] rdata;
    reg hybrid, split, bank, low_valid;
    reg [7:0] low_byte, index;
    reg [8:0] length_a, length_b;
    wire [8:0] pc_a, pc_b;
    wire [7:0] data_a, data_b, out_a, out_b, oe_a, oe_b, mask_a, mask_b;
    wire run_a, run_b, irq_a, irq_b, valid_a, valid_b, full_a, full_b, ok_a, ok_b;
    wire running = run_a || run_b;
    wire irq = irq_a || irq_b;
    wire [8:0] length = bank ? length_b : length_a;
    wire space = hybrid ? length < 256 : split ? length < 64 : length < 128;
    wire config_valid = valid_a && (!split ||
        (valid_b && length_b != 0 && !(|(mask_a & mask_b))));
    wire cmd = write_byte && addr == 1;
    wire new_image = cmd && wdata == 1;
    wire start = cmd && wdata == 2;
    wire abort_run = cmd && wdata == 3;
    wire flush = cmd && wdata == 4;
    wire clear_flags = cmd && wdata == 5;
    wire abort_bank = cmd && wdata == 8;

    pf_link host (
        .clk(clk), .resetn(resetn), .ui(ui_in), .uo(uo_out),
        .running(running), .irq(irq), .addr(addr), .wdata(wdata),
        .write_byte(write_byte), .read_byte(read_byte), .rdata(rdata),
        .writable(writable), .write_ok(write_ok), .read_ok(read_ok)
    );

    wire [7:0] fetch_a, fetch_b;
    wire [63:0] bundle_a, bundle_b;
    wire [15:0] word_a = bundle_a[15:0];
    wire [15:0] word_b = bundle_b[15:0];
    wire [15:0] word = bank ? word_b : word_a;
    wire append = write_byte && addr == 7;
    pf_store store_a (
        .clk(clk), .start(start), .running(run_a), .fetch(fetch_a),
        .append(append && !bank), .index(index), .tail(length_a[7:0]),
        .data({wdata,low_byte}), .bundle(bundle_a)
    );
    pf_store store_b (
        .clk(clk), .start(start && split), .running(run_b), .fetch(fetch_b),
        .append(append && bank), .index(index), .tail(length_b[7:0]),
        .data({wdata,low_byte}), .bundle(bundle_b)
    );
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            length_a <= 0;
            length_b <= 0;
            low_valid <= 0;
            low_byte <= 0;
            index <= 0;
            bank <= 0;
            split <= 0;
            hybrid <= 0;
        end else if (new_image) begin
            length_a <= 0;
            length_b <= 0;
            low_valid <= 0;
            low_byte <= 0;
            index <= 0;
            bank <= 0;
            split <= 0;
            hybrid <= 0;
        end else if (write_byte) begin
            case (addr)
                1: if (wdata == 9) hybrid <= 1;
                   else if (wdata == 6 || wdata == 7) begin
                    bank <= wdata[0];
                    split <= split || wdata[0];
                    index <= 0;
                end
                6: begin low_valid <= 1; low_byte <= wdata; end
                7: begin
                    low_valid <= 0;
                    if (bank) length_b <= length_b + 1'b1;
                    else length_a <= length_a + 1'b1;
                end
                8: index <= wdata;
                default: begin end
            endcase
        end
    end

    always @* begin
        writable = 1;
        write_ok = !running;
        case (addr)
            1: case (wdata)
                1, 4: write_ok = !running;
                2: write_ok = !running && !low_valid && length_a != 0 && config_valid;
                3: write_ok = running;
                5: write_ok = 1;
                6: write_ok = !low_valid;
                7: write_ok = !low_valid && (split || (!running && length_a > 0 && (hybrid || length_a <= 64)));
                8: write_ok = bank ? run_b : run_a;
                9: write_ok = !running && !low_valid && length_a == 0 && !split;
                default: write_ok = 0;
            endcase
            2, 3: begin writable = hybrid; write_ok = hybrid && !running; end
            6: write_ok = !running && !low_valid && space;
            7: write_ok = !running && low_valid && space;
            8: write_ok = !running && (hybrid || !wdata[7]);
            9, 10, 11, 12, 18, 19, 20, 21, 22, 23: write_ok = !running;
            13: write_ok = bank ? !full_b : !full_a;
            default: begin writable = 0; write_ok = 0; end
        endcase
    end
    wire valid_index = !running && {1'b0,index} < length;
    always @* begin
        read_ok = 1;
        case (addr)
            0: rdata = 8'h10;
            1: rdata = {hybrid ? 4'he : 4'hd,run_b,run_a,split,bank};
            5: rdata = length[7:0];
            13: begin rdata = {6'd0,bank ? pc_b[8] : pc_a[8],length[8]}; read_ok = hybrid; end
            6: begin rdata = word[7:0]; read_ok = valid_index; end
            7: begin rdata = word[15:8]; read_ok = valid_index; end
            8: begin rdata = index; read_ok = !running; end
            default: begin rdata = bank ? data_b : data_a; read_ok = bank ? ok_b : ok_a; end
        endcase
    end
    assign uio_oe = (oe_a | oe_b) & {8{selected && resetn}};
    assign uio_out = split ? ((out_a & mask_a) | (out_b & mask_b)) : out_a;

`ifdef PF_PAIR_PROOF
    initial assume(!rst_n);
    always @* begin
        if (!selected || !resetn) assert(uio_oe == 0);
        if (resetn) begin
            assert(!run_b || split);
            assert(split || (!bank && length_b == 0));
            assert(length_a <= (hybrid ? 256 : 128) && length_b <= (hybrid ? 256 : 64));
            assert(!running || !low_valid);
            assert(hybrid || !split || (length_a <= 64 && length_b <= 64));
            assert(!running || !split || !(|(mask_a & mask_b)));
            assert((oe_a & oe_b) == 0);
            assert((oe_a & ~mask_a) == 0);
            assert((oe_b & ~mask_b) == 0);
            assert(run_a || !oe_a);
            assert(run_b || !oe_b);
            assert(((uio_out ^ out_a) & oe_a) == 0);
            assert(((uio_out ^ out_b) & oe_b) == 0);
            assert(!running || !write_byte || addr == 1 || addr == 13);
            assert(!running || (!new_image && !start && !flush));
        end
    end
`endif

    pf_context slot_a (
        .clk(clk), .resetn(resetn), .pins(pins), .prev(prev),
        .addr(addr), .wdata(wdata), .write_byte(write_byte && !bank),
        .read_byte(read_byte && !bank), .rdata(data_a), .read_ok(ok_a),
        .new_image(new_image), .start(start), .flush(flush),
        .abort_run(abort_run || (abort_bank && !bank)), .clear_flags(clear_flags && !bank),
        .hybrid(hybrid), .ext(bundle_a[63:16]), .fetch(fetch_a),
        .length(length_a), .word(word_a), .pc(pc_a),
        .running(run_a), .irq(irq_a), .tx_full(full_a), .config_valid(valid_a),
        .allow_mask(mask_a), .uio_out(out_a), .drive(oe_a)
    );
    pf_context slot_b (
        .clk(clk), .resetn(resetn_b), .pins(pins), .prev(prev),
        .addr(addr), .wdata(wdata), .write_byte(write_byte && bank),
        .read_byte(read_byte && bank), .rdata(data_b), .read_ok(ok_b),
        .new_image(new_image), .start(start && split), .flush(flush),
        .abort_run(abort_run || (abort_bank && bank)), .clear_flags(clear_flags && bank),
        .hybrid(hybrid), .ext(bundle_b[63:16]), .fetch(fetch_b),
        .length(length_b), .word(word_b), .pc(pc_b),
        .running(run_b), .irq(irq_b), .tx_full(full_b), .config_valid(valid_b),
        .allow_mask(mask_b), .uio_out(out_b), .drive(oe_b)
    );
endmodule

module pf_context (
    input wire clk, resetn, new_image, start, abort_run, flush, clear_flags,
    input wire [7:0] pins, prev, wdata,
    input wire [8:0] length,
    input wire hybrid,
    input wire [47:0] ext,
    output wire [7:0] fetch,
    input wire [15:0] word,
    input wire [4:0] addr,
    input wire write_byte, read_byte,
    output reg read_ok,
    output reg [7:0] rdata, allow_mask,
    output wire [8:0] pc,
    output wire [7:0] uio_out, drive,
    output wire running, irq, config_valid, tx_full
);
    wire user_irq, overflow;
    wire [3:0] cause;
    wire [23:0] stamp;
    wire [2:0] result;
    wire [15:0] dt;
    wire [7:0] sample, trace_byte, trace_level;
    wire [3:0] tx_count, rx_count;
    wire tx_empty, rx_full, rx_empty;
    wire tx_pop, rx_push;
    wire [7:0] tx_head, rx_data, rx_head;
    wire observe, stopping;
    wire trace_ready = |trace_level[3:0];
    assign irq = user_irq || overflow || |cause;
    wire [7:0] status = {overflow, cause >= 2, cause == 1, running,
                         user_irq, !tx_full, !rx_empty, trace_ready};

    wire tx_push = write_byte && addr == 5'h0d;
    wire rx_pop = read_byte && addr == 5'h0e;
    wire read_trace = read_byte && addr == 5'h11;

    reg [7:0] od_mask;
    reg [15:0] wait_limit, win_min, win_max, win_end;
    assign config_valid = wait_limit != 0 &&
        (win_min != 0 && win_min <= win_max && win_max <= win_end);

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            allow_mask <= 0;
            od_mask <= 8'hff;
            wait_limit <= 16'hffff;
            win_min <= 1;
            win_max <= 16'hffff;
            win_end <= 16'hffff;
        end else if (new_image) begin
            allow_mask <= 0;
            od_mask <= 8'hff;
            wait_limit <= 16'hffff;
            win_min <= 1;
            win_max <= 16'hffff;
            win_end <= 16'hffff;
        end else if (write_byte) begin
            case (addr)
                5'h09: allow_mask <= wdata;
                5'h0a: od_mask <= wdata;
                5'h0b: wait_limit[7:0] <= wdata;
                5'h0c: wait_limit[15:8] <= wdata;
                5'h12: win_min[7:0] <= wdata;
                5'h13: win_min[15:8] <= wdata;
                5'h14: win_max[7:0] <= wdata;
                5'h15: win_max[15:8] <= wdata;
                5'h16: win_end[7:0] <= wdata;
                5'h17: win_end[15:8] <= wdata;
                default: begin end
            endcase
        end
    end

    always @* begin
        read_ok = 1;
        rdata = 0;
        case (addr)
            5'h02: rdata = status;
            5'h03: rdata = {4'd0,cause};
            5'h04: rdata = pc[7:0];
            5'h09: rdata = allow_mask;
            5'h0a: rdata = od_mask;
            5'h0b: rdata = wait_limit[7:0];
            5'h0c: rdata = wait_limit[15:8];
            5'h0e: begin rdata = rx_head; read_ok = !rx_empty; end
            5'h0f: rdata = {tx_count,rx_count};
            5'h10: rdata = trace_level;
            5'h11: begin rdata = trace_byte; read_ok = trace_ready; end
            5'h12: rdata = win_min[7:0];
            5'h13: rdata = win_min[15:8];
            5'h14: rdata = win_max[7:0];
            5'h15: rdata = win_max[15:8];
            5'h16: rdata = win_end[7:0];
            5'h17: rdata = win_end[15:8];
            5'h18: rdata = {5'd0,result};
            5'h19: begin rdata = dt[7:0]; read_ok = !running; end
            5'h1a: begin rdata = dt[15:8]; read_ok = !running; end
            5'h1b: begin rdata = sample; read_ok = !running; end
            5'h1c: begin rdata = stamp[7:0]; read_ok = !running; end
            5'h1d: begin rdata = stamp[15:8]; read_ok = !running; end
            5'h1e: begin rdata = stamp[23:16]; read_ok = !running; end
            5'h1f: rdata = pins;
            default: read_ok = 0;
        endcase
    end

    sync_fifo tx (
        .clk(clk), .resetn(resetn), .clear(new_image || flush),
        .wr_en(tx_push), .wr_data(wdata), .rd_en(tx_pop), .rd_data(tx_head),
        .empty(tx_empty), .full(tx_full), .count(tx_count)
    );
    sync_fifo rx (
        .clk(clk), .resetn(resetn), .clear(new_image || flush || start),
        .wr_en(rx_push), .wr_data(rx_data), .rd_en(rx_pop), .rd_data(rx_head),
        .empty(rx_empty), .full(rx_full), .count(rx_count)
    );

    pf_engine engine (
        .clk(clk), .resetn(resetn), .new_image(new_image), .start(start),
        .arg_write({write_byte && addr == 3, write_byte && addr == 2}), .arg_data(wdata),
        .abort_run(abort_run), .clear_flags(clear_flags),
        .hybrid(hybrid), .ext(ext), .fetch(fetch),
        .length(length), .word(word), .wait_limit(wait_limit),
        .pins(pins), .prev(prev), .allow_mask(allow_mask), .od_mask(od_mask),
        .tx_head(tx_head), .tx_empty(tx_empty), .tx_pop(tx_pop),
        .rx_full(rx_full), .rx_data(rx_data), .rx_push(rx_push),
        .result(result), .observe(observe), .stopping(stopping),
        .running(running), .user_irq(user_irq), .cause(cause), .pc(pc),
        .stamp(stamp), .pin_out(uio_out), .pin_oe(drive)
    );

    // CAPREG I records the live input register as the trace tag, including zero.
    wire [15:0] observer_word = hybrid && word == 16'h0301 ? {8'hb0,rx_data} : word;
    pf_observer observer (
        .clk(clk), .resetn(resetn), .init(new_image || start),
        .flush(flush), .clear_flags(clear_flags),
        .observe(observe), .stopping(stopping), .word(observer_word),
        .win_min(win_min), .win_max(win_max), .win_end(win_end),
        .stamp(stamp), .pins(pins), .prev(prev), .result(result),
        .dt(dt), .sample(sample), .read_trace(read_trace),
        .trace_byte(trace_byte), .trace_level(trace_level), .overflow(overflow)
    );
endmodule

`default_nettype wire
