// Matched controller stimuli for tools/characterize.py. Observe only package
// pins and host registers. Never access the host between RUN and HALT.
integer cycle_number=0, marker_start, drive_start, drive_end;
always @(posedge clk) if (monitoring) cycle_number=cycle_number+1;
always @(negedge clk) if (monitoring) begin
    if (oe[2] && pin_out[2] && marker_start < 0) marker_start=cycle_number;
    if (oe[0]) begin
        if (drive_start < 0) drive_start=cycle_number;
        drive_end=cycle_number;
    end
end

task automatic read_event(output reg [23:0] stamp, output reg [7:0] tag);
    reg [7:0] unused_sample;
    begin
        rd('h11,stamp[7:0]); rd('h11,stamp[15:8]); rd('h11,stamp[23:16]);
        rd('h11,unused_sample); rd('h11,tag);
    end
endtask

task automatic measure_responses;
    integer inputs, outputs, n, id, age, phase, width, address;
    integer stopped_at, retry_at, measured, verdict, ack_delay;
    reg polling, ack;
    reg [7:0] status, result, lo, hi, tag;
    reg [23:0] stamp, origin;
    begin
        polling=$test$plusargs("poll");
        if (polling) load_image("retry_poll.hex",5,3);
        else load_image("retry.hex",5,3);
        wr16('h12,200); wr16('h14,800); wr16('h16,1200);
        inputs=$fopen("response.in","r");
        outputs=$fopen("response.out","w");
        if (!inputs || !outputs) $fatal(1,"cannot open response files");
        while (!$feof(inputs)) begin
            n=$fscanf(inputs,"%d %d %d %d %d\n",id,age,phase,width,address);
            if (n!=5) $fatal(1,"bad stimulus row");
            marker_width=0; marker_count=0; active_clocks=0; last_marker=0;
            marker_start=-1; drive_start=-1; drive_end=-1;
            peer=8'hff; monitoring=1;
            wr(1,2);
            ticks(17); probe(8'ha6,0);
            stopped_at=cycle_number;
            // All ages refer to the clock immediately after sampled STOP.
            // Positive width injects a brief qualified SDA low before retry.
            // Negative width exercises the SCL-low rejection control.
            if (width>0) begin
                ticks(phase+1); peer[0]=0; ticks(width); peer[0]=1;
                ticks(age-phase-width);
            end else if (width<0) begin
                ticks(21); peer[1]=0; ticks(10); peer[0]=0;
                ticks(10); peer[0]=1; ticks(10); peer[1]=1; ticks(age-50);
            end else if (age>=0) ticks(age+1);
            ack=0; retry_at=cycle_number;
            if (age>=0) sample_probe(address[7:0],ack);
            finish_run(1);
            monitoring=0;
            if (marker_count!=1 || marker_width!=240 || marker_start-stopped_at!=5)
                $fatal(1,"trial %0d marker count=%0d width=%0d offset=%0d",
                       id,marker_count,marker_width,marker_start-stopped_at);
            ack_delay=ack ? drive_start-retry_at : -1;
            // One uninterrupted low interval covering the ninth high phase.
            if (ack ? (ack_delay<3400 || ack_delay>3600 || drive_end-retry_at<3799 ||
                       drive_end-retry_at>3810 || drive_end-drive_start+1!=active_clocks)
                    : (active_clocks!=0)) $fatal(1,"trial %0d stray or short ACK",id);
            rd(2,status);
            if (status !== (ack ? 8'h27 : 8'h2f)) $fatal(1,"trial %0d status %h",id,status);
            check_reg('hf,ack ? 2 : 1); check_reg('he,'ha6);
            if (ack) check_reg('he,'ha6);
            check_reg('h10,polling ? 4 : 2);
            read_event(stamp,tag);
            if (tag!==8'h11) $fatal(1,"first address trace missing");
            rd('h18,result); rd('h19,lo); rd('h1a,hi);
            if (polling) begin
                if ({result,hi,lo}!==0) $fatal(1,"polling used the checker");
                read_event(origin,tag);
                if (tag!==8'h20) $fatal(1,"missing polling origin");
                read_event(stamp,tag);
                if (tag<8'h32 || tag>8'h35) $fatal(1,"invalid poll tag");
                verdict=tag-8'h30;
                // CAP executes two clocks after the SDA test. MISS has no hit.
                measured=(verdict==5) ? -1 : stamp-origin-2;
            end else begin
                verdict=result;
                if (result==5 && {hi,lo}!==16'd1200) $fatal(1,"bad checker expiry");
                measured=(result==5) ? -1 : {hi,lo};
            end
            read_event(stamp,tag);
            if (tag!==(ack ? 8'h13 : 8'he2)) $fatal(1,"wrong final trace");
            check_reg('h10,0);
            $fdisplay(outputs,"%0d %0d %0d %0d %0d %0d",id,verdict,measured,ack,
                      ack_delay,marker_width);
        end
        $fclose(inputs); $fclose(outputs);
    end
endtask
