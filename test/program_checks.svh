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
            if (j<dut.tx_count) tx[8*j+:8]=dut.tx.mem[(dut.tx.rd_ptr+j)%8];
            if (j<dut.rx_count) rx[8*j+:8]=dut.rx.mem[(dut.rx.rd_ptr+j)%8];
            if (j<dut.trace_level[3:0])
                trace[40*j+:40]=dut.observer.records.mem[(dut.observer.records.rd_ptr+j)%8];
        end
        $fwrite(fd,"%h %h %h %h %h %h %h %h ",dut.prev,pins,pin_out,oe,
                dut.running,dut.cause,dut.pc,dut.stamp);
        $fwrite(fd,"%h %h %h %h %h %h %h %h %h %h %h ",dut.engine.o,dut.engine.i,
                dut.engine.x,dut.engine.y,dut.engine.z,dut.user_irq,dut.engine.p,
                dut.engine.d,dut.engine.link_valid,dut.engine.link_valid ? dut.engine.link : 8'd0,
                dut.engine.held);
        $fwrite(fd,"%h %h %h %h ",dut.tx_count,tx,dut.rx_count,rx);
        $fdisplay(fd,"%h %h %h %h %h %h %h %h",dut.result,
                  dut.result==1 ? dut.observer.age : 16'd0,dut.dt,dut.sample,
                  dut.observer.watch_mask,dut.overflow,dut.trace_level,trace);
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
