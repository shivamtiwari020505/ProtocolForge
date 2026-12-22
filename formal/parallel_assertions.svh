// SPDX-License-Identifier: Apache-2.0
// Included in the engine for formal runs only. Decode the complete
// words independently of the datapath and check the actual committed state.
wire f_write = word[15:8] == 8'h14;
wire f_sample = word == 16'h4001;
wire f_issue = resetn && running && !abort_run && !start && !new_image && pc < length;
reg f_valid = 0;
always @(posedge clk) begin
    f_valid <= 1;
    if (f_issue && (f_write || f_sample)) begin
        assert(legal && observe && !stopping);
        assert(!tx_pop && !rx_push);
    end
    if (f_valid && resetn && $past(f_issue && (f_write || f_sample))) begin
        assert(running && pc == $past(pc) + 8'd1 && stamp == $past(stamp) + 24'd1);
        assert({o,x,y,z,d,link,link_valid} == $past({o,x,y,z,d,link,link_valid}));
        assert(oe == ($past(allow_mask) & d & ~($past(od_mask) & p)));
        if ($past(f_write)) begin
            assert(((p ^ $past(o)) & $past(word[7:0])) == 0);
            assert(((p ^ $past(p)) & ~$past(word[7:0])) == 0);
            assert(i == $past(i));
        end else begin
            assert(i == $past(pins));
            assert(p == $past(p));
        end
    end
end
