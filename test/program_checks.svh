// SPDX-License-Identifier: Apache-2.0
// RTL-only sampling for tools/check_programs.py. Keep the real host link,
// input synchronizers and resolved pin bus in the loop.
task automatic snapshot(input integer fd);
    integer j;
    reg [63:0] tx, rx;
    reg [319:0] trace;
    begin
        // Only occupied slots are defined. Pack the head into the low bits.
        tx=0; rx=0; trace=0;
        for (j=0;j<8;j=j+1) begin
            if (j<dut.slot_a.tx_count) tx[8*j+:8]=dut.slot_a.tx.mem[(dut.slot_a.tx.rd_ptr+j)%8];
            if (j<dut.slot_a.rx_count) rx[8*j+:8]=dut.slot_a.rx.mem[(dut.slot_a.rx.rd_ptr+j)%8];
            if (j<dut.slot_a.trace_level[3:0])
                trace[40*j+:40]=dut.slot_a.observer.records.mem[(dut.slot_a.observer.records.rd_ptr+j)%8];
        end
        $fwrite(fd,"%h %h %h %h %h %h %h %h ",dut.prev,pins,pin_out,oe,
                dut.slot_a.running,dut.slot_a.cause,dut.slot_a.pc,dut.slot_a.stamp);
        $fwrite(fd,"%h %h %h %h %h %h %h %h %h %h %h ",dut.slot_a.engine.o,dut.slot_a.engine.i,
                dut.slot_a.engine.x,dut.slot_a.engine.y,dut.slot_a.engine.z,dut.slot_a.user_irq,dut.slot_a.engine.p,
                dut.slot_a.engine.d,dut.slot_a.engine.link_valid,dut.slot_a.engine.link_valid ? dut.slot_a.engine.link : 8'd0,
                dut.slot_a.engine.held);
        $fwrite(fd,"%h %h %h %h ",dut.slot_a.tx_count,tx,dut.slot_a.rx_count,rx);
        $fdisplay(fd,"%h %h %h %h %h %h %h %h",dut.slot_a.result,
                  dut.slot_a.result==1 ? dut.slot_a.observer.age : 16'd0,dut.slot_a.dt,dut.slot_a.sample,
                  dut.slot_a.observer.watch_mask,dut.slot_a.overflow,dut.slot_a.trace_level,trace);
    end
endtask

task automatic program_checks;
    integer src, dst, cases, n, words, bytes_tx, cycles, k;
    reg [7:0] allow, od, initial_pins, b;
    reg [15:0] limit, lo, hi, expiry, w;
    begin
        src=$fopen("programs.in","r");
        dst=$fopen("programs.out","w");
        if (!src || !dst || $fscanf(src,"%d",cases)!=1) $fatal(1,"program files");
        for (n=0;n<cases;n=n+1) begin
            if ($fscanf(src,"%d %d %d %h %h %h %h %h %h %h",words,bytes_tx,cycles,
                        allow,od,limit,lo,hi,expiry,initial_pins)!=10)
                $fatal(1,"program header %0d",n);
            reset_chip();
            peer=initial_pins;
            wr(9,allow); wr(10,od); wr16(11,limit);
            wr16(18,lo); wr16(20,hi); wr16(22,expiry);
            for (k=0;k<words;k=k+1) begin
                if ($fscanf(src,"%h",w)!=1) $fatal(1,"program word %0d",k);
                append_word(w);
            end
            for (k=0;k<bytes_tx;k=k+1) begin
                if ($fscanf(src,"%h",b)!=1) $fatal(1,"TX byte %0d",k);
                wr(13,b);
            end
            // The RUN acknowledgement includes the first execution edge.
            wr(1,2);
            snapshot(dst);
            for (k=1;k<cycles;k=k+1) begin
                if ($fscanf(src,"%h",b)!=1) $fatal(1,"peer sample %0d",k);
                // Vary input phase without racing a rising clock edge.
                #(1+(7*k)%(1000/MHZ-2));
                peer=b;
                ticks(1);
                snapshot(dst);
            end
        end
        $fclose(src); $fclose(dst);
    end
endtask
