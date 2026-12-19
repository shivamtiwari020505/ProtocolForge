// SPDX-License-Identifier: Apache-2.0
`timescale 1ns/1ps
`default_nettype none

// ProtocolForge v1.0. Host transfers use ui_in/uo_out, protocol pins use uio.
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
    wire write_byte, read_byte, running, user_irq, overflow;
    reg writable, write_ok, read_ok;
    reg [7:0] rdata;
    wire [3:0] cause;
    wire [7:0] pc;
    wire [23:0] stamp;
    wire [2:0] result;
    wire [15:0] dt;
    wire [7:0] sample, trace_byte, trace_level;
    wire [3:0] tx_count, rx_count;
    wire tx_full, tx_empty, rx_full, rx_empty;
    wire tx_pop, rx_push;
    wire [7:0] tx_head, rx_data, rx_head;
    wire observe, stopping;
    wire [7:0] drive;
    wire trace_ready = |trace_level[3:0];
    wire irq = user_irq || overflow || |cause;
    wire [7:0] status = {overflow, cause >= 2, cause == 1, running,
                         user_irq, !tx_full, !rx_empty, trace_ready};

    pf_link host (
        .clk(clk), .resetn(resetn), .ui(ui_in), .uo(uo_out),
        .running(running), .irq(irq), .addr(addr), .wdata(wdata),
        .write_byte(write_byte), .read_byte(read_byte), .rdata(rdata),
        .writable(writable), .write_ok(write_ok), .read_ok(read_ok)
    );

    wire cmd = write_byte && addr == 5'h01;
    wire new_image = cmd && wdata == 1;
    wire start = cmd && wdata == 2;
    wire abort_run = cmd && wdata == 3;
    wire flush = cmd && wdata == 4;
    wire clear_flags = cmd && wdata == 5;
    wire tx_push = write_byte && addr == 5'h0d;
    wire rx_pop = read_byte && addr == 5'h0e;
    wire read_trace = read_byte && addr == 5'h11;

    reg [7:0] length, low_byte, allow_mask, od_mask;
    reg [6:0] index;
    reg low_valid;
    reg [15:0] wait_limit, win_min, win_max, win_end;
    // One read mux shared by fetch and readback. Only committed addresses
    // are visible. Reset invalidates LEN instead of clearing 2048 flops.
    reg [15:0] imem [0:127];
    wire [6:0] read_index = running ? pc[6:0] : index;
    wire [15:0] word = imem[read_index];
    wire append = write_byte && addr == 5'h07;
    always @(posedge clk) begin
        if (append) imem[length[6:0]] <= {wdata,low_byte};
    end

    wire config_valid = wait_limit != 0 && win_min != 0 &&
                        win_min <= win_max && win_max <= win_end;
    // WLO checks direction. WHI rechecks access against the state at the
    // actual transfer. Invalid commands never reach the datapath.
    always @* begin
        writable = 1;
        write_ok = !running;
        case (addr)
            5'h01: case (wdata)
                1, 4: write_ok = !running;
                2: write_ok = !running && !low_valid && length != 0 && config_valid;
                3: write_ok = running;
                5: write_ok = 1;
                default: write_ok = 0;
            endcase
            5'h06: write_ok = !running && !low_valid && !length[7];
            5'h07: write_ok = !running && low_valid && !length[7];
            5'h08: write_ok = !running && !wdata[7];
            5'h09, 5'h0a, 5'h0b, 5'h0c,
            5'h12, 5'h13, 5'h14, 5'h15, 5'h16, 5'h17: write_ok = !running;
            5'h0d: write_ok = !tx_full;
            default: begin
                writable = 0;
                write_ok = 0;
            end
        endcase
    end

    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            length <= 0;
            low_byte <= 0;
            low_valid <= 0;
            index <= 0;
            allow_mask <= 0;
            od_mask <= 8'hff;
            wait_limit <= 16'hffff;
            win_min <= 1;
            win_max <= 16'hffff;
            win_end <= 16'hffff;
        end else if (new_image) begin
            length <= 0;
            low_byte <= 0;
            low_valid <= 0;
            index <= 0;
            allow_mask <= 0;
            od_mask <= 8'hff;
            wait_limit <= 16'hffff;
            win_min <= 1;
            win_max <= 16'hffff;
            win_end <= 16'hffff;
        end else if (write_byte) begin
            case (addr)
                5'h06: begin
                    low_byte <= wdata;
                    low_valid <= 1;
                end
                5'h07: begin
                    length <= length + 8'd1;
                    low_valid <= 0;
                end
                5'h08: index <= wdata[6:0];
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

    wire valid_index = !running && {1'b0,index} < length;
    always @* begin
        read_ok = 1;
        rdata = 0;
        case (addr)
            5'h00: rdata = 8'h10;
            5'h02: rdata = status;
            5'h03: rdata = {4'd0,cause};
            5'h04: rdata = pc;
            5'h05: rdata = length;
            5'h06: begin rdata = word[7:0]; read_ok = valid_index; end
            5'h07: begin rdata = word[15:8]; read_ok = valid_index; end
            5'h08: begin rdata = {1'b0,index}; read_ok = !running; end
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
        .abort_run(abort_run), .clear_flags(clear_flags),
        .length(length), .word(word), .wait_limit(wait_limit),
        .pins(pins), .prev(prev), .allow_mask(allow_mask), .od_mask(od_mask),
        .tx_head(tx_head), .tx_empty(tx_empty), .tx_pop(tx_pop),
        .rx_full(rx_full), .rx_data(rx_data), .rx_push(rx_push),
        .result(result), .observe(observe), .stopping(stopping),
        .running(running), .user_irq(user_irq), .cause(cause), .pc(pc),
        .stamp(stamp), .pin_out(uio_out), .pin_oe(drive)
    );
    assign uio_oe = drive & {8{selected && resetn}};

    pf_observer observer (
        .clk(clk), .resetn(resetn), .init(new_image || start),
        .flush(flush), .clear_flags(clear_flags),
        .observe(observe), .stopping(stopping), .word(word),
        .win_min(win_min), .win_max(win_max), .win_end(win_end),
        .stamp(stamp), .pins(pins), .prev(prev), .result(result),
        .dt(dt), .sample(sample), .read_trace(read_trace),
        .trace_byte(trace_byte), .trace_level(trace_level), .overflow(overflow)
    );
endmodule

`default_nettype wire
