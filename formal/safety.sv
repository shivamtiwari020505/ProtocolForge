// SPDX-License-Identifier: Apache-2.0
// Over-approximation of fetch: each cycle can supply any instruction,
// even a different word at a held PC. Host masks are fixed during a run.
module engine_safety (
    input wire clk, request_start, abort_run, clear_flags, tx_empty, rx_full,
    input wire [7:0] pins, prev, tx_head, length, allow_mask, od_mask,
    input wire [15:0] word, wait_limit,
    input wire [2:0] result
);
    reg initialized = 0;
    wire running, stopping, observe, tx_pop, rx_push;
    wire [7:0] pin_out, pin_oe, pc;
    wire start = request_start && !running;
    // The host can choose any masks for each run. Model the configuration
    // flops explicitly so the applicable masks are stable at each assertion.
    reg [7:0] active_allow, active_od;
    always @(posedge clk) if (!running) begin
        active_allow <= allow_mask;
        active_od <= od_mask;
    end
    pf_engine core (
        .clk(clk), .resetn(initialized), .new_image(1'b0), .start(start),
        .abort_run(abort_run), .clear_flags(clear_flags), .length(length),
        .word(word), .wait_limit(wait_limit), .pins(pins), .prev(prev),
        .allow_mask(active_allow), .od_mask(active_od), .tx_head(tx_head),
        .tx_empty(tx_empty), .rx_full(rx_full), .tx_pop(tx_pop), .rx_push(rx_push),
        .result(result), .observe(observe), .stopping(stopping),
        .running(running), .pc(pc), .pin_out(pin_out), .pin_oe(pin_oe)
    );
    reg must_release = 0;
    always @(posedge clk) begin
        initialized <= 1;
        must_release <= stopping;
    end
    always @* if (initialized) begin
        assert((pin_oe & ~active_allow) == 0);
        assert((pin_oe & active_od & pin_out) == 0);
        assert(running || !pin_oe);
        if (must_release) assert(!running && pin_oe == 0);
        if (running && (pc >= length || abort_run)) assert(stopping && !observe);
        if (stopping || !running) assert(!tx_pop && !rx_push);
        assert(!(tx_pop && tx_empty));
        assert(!(rx_push && rx_full));
    end
endmodule

// An independent short-window scoreboard. Arbitrary SDA and SCL streams
// cover multiple falling edges, invalid qualifiers and exact END hits.
module response_window(input wire clk, input wire [7:0] pins);
    reg [3:0] step = 0;
    reg [7:0] previous;
    reg [2:0] expected;
    reg [15:0] expected_dt;
    reg [7:0] snapshot;
    wire [2:0] result;
    wire [15:0] dt;
    wire [7:0] sample;
    pf_observer observer (
        .clk(clk), .resetn(step != 0), .init(1'b0), .flush(1'b0),
        .clear_flags(1'b0), .observe(step != 0), .stopping(1'b0),
        .word(step == 1 ? 16'hf8c8 : 16'h5fff),
        .win_min(16'd2), .win_max(16'd4), .win_end(16'd6),
        .stamp({20'd0,step}), .pins(pins), .prev(previous),
        .result(result), .dt(dt), .sample(sample), .read_trace(1'b0)
    );
    always @(posedge clk) begin
        step <= step + 1;
        previous <= pins;
        if (step == 1) begin
            expected <= 1;
            expected_dt <= 0;
            snapshot <= 0;
        end else if (step >= 2 && expected == 1) begin
            if (previous[0] && !pins[0] && pins[1]) begin
                case (step)
                    2: expected <= 2;
                    3,4,5: expected <= 3;
                    default: expected <= 4;
                endcase
                expected_dt <= {12'b0,step} - 16'd1;
                snapshot <= pins;
            end else if (step == 7) begin
                expected <= 5;
                expected_dt <= 6;
                snapshot <= pins;
            end
        end
    end
    always @* if (step >= 2) begin
        assert(result == expected);
        assert(dt == expected_dt);
        assert(sample == snapshot);
    end
endmodule
