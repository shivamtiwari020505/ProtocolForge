// SPDX-License-Identifier: Apache-2.0
// Included in pf_pin_tb. The peers only see the external bus and clock.

// TAP states used by a single-device IDCODE scan. Drive TDO after the
// falling edge and advance the TAP on the rising edge.
localparam TAP_RESET=0, TAP_IDLE=1, TAP_SELECT=2, TAP_CAPTURE=3,
           TAP_SHIFT=4, TAP_EXIT=5, TAP_UPDATE=6;
task automatic scan_id(input [31:0] id);
    integer state, count, clocks, n, high_at, last_fall, resets;
    reg tck, tms;
    begin
        state=TAP_RESET; count=0; resets=0; clocks=0; peer='hff;
        tck=0; tms=1; high_at=0; last_fall=0;
        wr(1,2);
        while (uo[5] && clocks<200*MHZ) begin
            ticks(1); clocks=clocks+1;
            if (uo[5]) begin
                if (oe!==7 || pins[2]!==0 || (pins[1]!==tms && (pins[0] || tck)))
                    $fatal(1,"bad JTAG directions, TDI or TMS setup");
                tms=pins[1];
                if (!tck && pins[0]) begin
                    if (clocks-last_fall<MHZ) $fatal(1,"short TCK low");
                    high_at=clocks;
                    case (state)
                        TAP_RESET: if (tms) resets=resets+1;
                                   else if (resets>=5) state=TAP_IDLE;
                                   else $fatal(1,"TAP left reset early");
                        TAP_IDLE: if (tms) state=TAP_SELECT;
                        TAP_SELECT: if (!tms) state=TAP_CAPTURE;
                                    else $fatal(1,"unexpected IR scan");
                        TAP_CAPTURE: if (!tms) state=TAP_SHIFT;
                                     else $fatal(1,"skipped shift");
                        TAP_SHIFT: begin
                            count=count+1;
                            if (tms) state=TAP_EXIT;
                        end
                        TAP_EXIT: if (tms) state=TAP_UPDATE;
                                  else $fatal(1,"unexpected pause");
                        TAP_UPDATE: if (!tms) state=TAP_IDLE;
                                    else $fatal(1,"expected idle");
                    endcase
                end
                if (tck && !pins[0]) begin
                    if (clocks-high_at!=MHZ) $fatal(1,"TCK high width");
                    last_fall=clocks;
                    if (state==TAP_SHIFT) peer[3]=id[count];
                end
                tck=pins[0];
            end
        end
        if (uo[5] || state!=TAP_IDLE || count!=32 || tck)
            $fatal(1,"incomplete TAP scan, shifted %0d bits",count);
        finish_run(1); check_reg('hf,4);
        for (n=0;n<4;n=n+1) check_reg(14,id>>(8*n));
    end
endtask

task automatic jtag_checks;
    begin
        load_image("jtag_idcode.hex",7,0);
        scan_id(32'h4ba00477);
        scan_id(32'h89abcdef);
        $display("PASS JTAG reset, Capture-DR, 32 shifts, Update-DR and idle at %0d MHz",MHZ);
    end
endtask

reg ow_active=0;
always @(negedge clk) begin
    if (ow_active && ((oe & 'hfe)!==0 || (oe & pin_out)!==0))
        $fatal(1,"1-Wire open-drain violation");
end

task automatic ps2_frame(input [7:0] data, input integer half_us, input integer flip);
    reg [10:0] frame;
    integer k;
    begin
        frame={1'b1,~^data,data,1'b0};
        if (flip>=0) frame[flip]=!frame[flip];
        for (k=0;k<11;k=k+1) begin
            peer[0]=frame[k]; ticks(half_us*MHZ);
            peer[1]=0; ticks(half_us*MHZ); peer[1]=1;
        end
        peer='hff; finish_run(1);
        if (flip<0) begin
            check_reg(2,'h26); check_reg('hf,1); check_reg(14,data);
        end else begin
            check_reg(2,'h2d); check_reg('hf,0); check_reg('h10,1);
        end
    end
endtask

task automatic ps2_checks;
    begin
        rx_active=1;
        load_image("ps2_rx.hex",0,255);
        start_rx(1,0,0); ps2_frame(8'h5a,50,-1);
        start_rx(1,0,3000*MHZ); ps2_frame(8'h1c,30,-1);
        start_rx(1,0,0); ps2_frame(8'h00,32,0);
        start_rx(1,0,0); ps2_frame(8'hf0,35,9);
        start_rx(1,0,0); ps2_frame(8'ha7,40,10);
        start_rx(1,1,10); ps2_frame(8'h81,30,-1);
        // Send the start bit and one data bit, then stop clocking.
        wr16('hb,80*MHZ);
        start_rx(1,0,100*MHZ);
        peer[0]=0; ticks(30*MHZ); peer[1]=0; ticks(30*MHZ);
        peer='hff; ticks(30*MHZ); peer[1]=0; ticks(30*MHZ);
        peer='hff;
        if (uo[5]!==1) $fatal(1,"PS/2 stopped before the missing clock");
        finish_run(5); check_reg('hf,0);
        start_rx(1,0,0); ps2_frame(8'h33,30,-1);
        abort_rx(1);
        start_rx(1,0,0); ps2_frame(8'hcc,30,-1);
        rx_active=0;
        $display("PASS PS/2 idle, low at start, parity, framing, mid-frame timeout and abort recovery at %0d MHz",MHZ);
    end
endtask

// A low output enable releases the line. Bound every wait so stalled
// firmware fails the regression instead of hanging it.
task automatic ow_wait(input bit drive, input integer max_us);
    integer remaining;
    begin
        remaining=max_us*MHZ;
        while (oe[0]!==drive && remaining>0) begin
            ticks(1); remaining=remaining-1;
        end
        if (oe[0]!==drive) $fatal(1,"1-Wire drive=%b timeout",drive);
    end
endtask

task automatic ow_transaction(input integer presence_us, input integer verdict,
                              input bit stuck, input [63:0] rom);
    integer k, age;
    realtime start_ns, release_ns, slot_ns, width_ns;
    reg [7:0] command;
    begin
        peer='hff;
        wr(1,2);
        ow_wait(1,5); start_ns=$realtime;
        ow_wait(0,550); release_ns=$realtime;
        if (release_ns-start_ns<480000 || release_ns-start_ns>510000)
            $fatal(1,"1-Wire reset width");
        if (presence_us>=0) begin
            ticks(presence_us*MHZ); peer[0]=0;
            ticks(120*MHZ); if (!stuck) peer[0]=1;
        end
        if (verdict==3 && !stuck) begin
            command=0; slot_ns=0;
            for (k=0;k<72;k=k+1) begin
                ow_wait(1,550);
                if (k==0 && $realtime-release_ns<480000) $fatal(1,"short reset recovery");
                if (k>0 && ($realtime-slot_ns<69000 || $realtime-slot_ns>72000))
                    $fatal(1,"bad 1-Wire slot spacing");
                slot_ns=$realtime;
                ow_wait(0,65); width_ns=$realtime-slot_ns;
                if (width_ns>=5900 && width_ns<=6100) begin
                    if (k<8) command[k]=1;
                end else if (k>=8 || width_ns<59900 || width_ns>60100)
                    $fatal(1,"invalid slot %0d low duration %f",k,width_ns);
                if (k==7 && command!==8'h33) $fatal(1,"expected Read ROM, got %h",command);
                if (k>=8) begin
                    // Return data from 8 to 45 us, leaving time for recovery.
                    ticks(2*MHZ); peer[0]=rom[k-8];
                    ticks(37*MHZ); peer[0]=1;
                end
            end
            finish_run(1); check_reg(2,'h26); check_reg('hf,8);
            for (k=0;k<8;k=k+1) check_reg(14,rom>>(8*k));
        end else begin
            // The rejected transaction must emit no command slots.
            for (k=0;k<550*MHZ && uo[5];k=k+1) begin
                ticks(1);
                if (oe!==0) $fatal(1,"drove 1-Wire after invalid presence");
            end
            finish_run(1); check_reg(2,'h2d); check_reg('hf,0);
        end
        age=(verdict==5 ? 100 : presence_us)*MHZ-1;
        check_reg('h18,verdict); check_reg('h19,age); check_reg('h1a,age>>8);
        peer='hff; ticks(5);
    end
endtask

task automatic onewire_checks;
    begin
        ow_active=1;
        load_image("onewire_rom.hex",1,1);
        wr16('h12,15*MHZ-1); wr16('h14,60*MHZ-1); wr16('h16,100*MHZ-1);
        ow_transaction(14,2,0,0);
        ow_transaction(15,3,0,64'h9e_06_05_04_03_02_01_28);
        ow_transaction(60,3,0,64'hc8_00_ff_81_7e_a5_5a_01);
        ow_transaction(61,4,0,0);
        ow_transaction(-1,5,0,0);
        ow_transaction(30,3,1,0);
        ow_active=0;
        $display("PASS 1-Wire Read ROM, presence boundaries, absent and stuck peer at %0d MHz",MHZ);
    end
endtask

// Differential tests generated by the independent Python instruction model.
task automatic window_checks;
    integer fd, n, k, fields;
    reg [15:0] w0,w1,w2,w3,w4,lo,hi,last,age;
    reg [511:0] samples;
    reg [7:0] verdict, snapshot, records;
    reg overflow;
    begin
        fd=$fopen("windows.txt","r");
        if (!fd) $fatal(1,"missing windows.txt");
        for (n=0;n<256;n=n+1) begin
            fields=$fscanf(fd,"%h %h %h %h %h %h %h %h %h %h %h %h %h %h",
                           w0,w1,w2,w3,w4,lo,hi,last,samples,verdict,age,snapshot,records,overflow);
            if (fields!=14) $fatal(1,"invalid window vector %0d",n);
            peer=0; wr(1,1);
            append_word(w0); append_word(w1); append_word(w2);
            append_word(w3); append_word(w4);
            wr16('h12,lo); wr16('h14,hi); wr16('h16,last);
            wr(1,2);
            for (k=0;k<64;k=k+1) begin
                peer=samples[k*8+:8]; ticks(1);
                if (oe!==0) $fatal(1,"unexpected output in vector %0d",n);
            end
            finish_run(1);
            check_reg('h18,verdict); check_reg('h19,age); check_reg('h1a,age>>8);
            check_reg('h1b,snapshot); check_reg('h10,records);
            check_reg(2,8'h24 | (overflow ? 8'h80 : 0) | (records!=0));
        end
        $fclose(fd);
        peer='hff;
        $display("PASS 256 differential response windows, sampled pins and trace overflow");
    end
endtask
