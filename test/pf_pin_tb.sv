// SPDX-License-Identifier: Apache-2.0
// All stimulus uses external pins. The +programs mode also reads internal
// state at RTL. The pin regression works on mapped netlists.
`timescale 1ns/1ps
`default_nettype none
module pf_pin_tb #(parameter integer MHZ = 40);
    reg clk = 0, rst_n = 0, ena = 0;
    always #(500.0/MHZ) clk = ~clk;
    reg [7:0] ui = 0, peer = 8'hff;
    wire [7:0] uo, pin_out, oe;
    reg sensor_en = 0;
    tri1 sda, scl;
    wire drdy;
    assign sda = sensor_en && oe[0] ? pin_out[0] : 1'bz;
    assign scl = sensor_en && oe[1] ? pin_out[1] : 1'bz;
    adxl345_i2c_model sensor (.scl(scl), .sda(sda), .drdy(drdy));
    wire [7:0] pins = sensor_en ? {6'h3f,scl,sda} : ((peer & ~oe) | (pin_out & oe));
    tt_um_protocolforge dut (.clk(clk), .rst_n(rst_n), .ena(ena), .ui_in(ui),
        .uo_out(uo), .uio_in(pins), .uio_out(pin_out), .uio_oe(oe));

    reg [15:0] image [0:128];
    integer reads = 0, writes = 0;
    task automatic ticks(input integer n);
        begin repeat(n) @(posedge clk); #1; end
    endtask
    task automatic reset_chip;
        begin
            rst_n = 0; ui = 0; ena = 1; peer = 8'hff;
            ticks(4);
            if (oe !== 0 || uo !== 0) $fatal(1,"reset did not release pins");
            rst_n = 1;
            ticks(8);
        end
    endtask

    // Hold the argument across the request toggle until ACK. The RUN
    // high-nibble ACK coincides with completion of instruction zero.
    task automatic xfer(input [6:0] bundle, input bit want_err, output [3:0] nib);
        integer guard;
        begin
            @(posedge clk); @(negedge clk); ui[6:0] = bundle;
            repeat (2) @(negedge clk);
            ui[7] = !ui[7];
            guard = 0;
            while (uo[7] !== ui[7] && guard < 12) begin
                ticks(1);
                guard = guard + 1;
            end
            if (guard != 4 || uo[6] !== want_err)
                $fatal(1,"host ui=%h uo=%h want_err=%b latency=%0d",ui,uo,want_err,guard);
            nib = uo[3:0];
            if (want_err && nib !== 0) $fatal(1,"error leaked data");
        end
    endtask
    task automatic sel(input [4:0] a);
        reg [3:0] tmp;
        begin xfer({2'b00,a},0,tmp); end
    endtask
    task automatic put(input [4:0] a, input [7:0] b, input bit err);
        reg [3:0] tmp;
        begin
            sel(a);
            xfer({3'b010,b[3:0]},0,tmp);
            xfer({3'b100,b[7:4]},err,tmp);
            writes = writes + 1;
        end
    endtask
    task automatic wr(input [4:0] a, input [7:0] b);
        begin put(a,b,0); end
    endtask
    task automatic wr16(input [4:0] a, input [15:0] b);
        begin wr(a,b[7:0]); wr(a+1,b[15:8]); end
    endtask
    task automatic rd(input [4:0] a, output [7:0] b);
        begin
            sel(a);
            xfer(7'h60,0,b[3:0]);
            xfer(7'h61,0,b[7:4]);
            reads = reads + 1;
        end
    endtask
    task automatic check_reg(input [4:0] a, input [7:0] expected);
        reg [7:0] b;
        begin
            rd(a,b);
            if (b !== expected) $fatal(1,"reg[%h]=%h expected %h at %t",a,b,expected,$time);
        end
    endtask
    task automatic read_error(input [4:0] a);
        reg [3:0] tmp;
        begin sel(a); xfer(7'h60,1,tmp); end
    endtask
    task automatic append_word(input [15:0] w);
        begin wr(6,w[7:0]); wr(7,w[15:8]); end
    endtask
    task automatic load_image(input string file_name, input [7:0] allow, input [7:0] od);
        integer n;
        begin
            $readmemh(file_name,image);
            wr(1,1);
            wr(9,allow);
            wr(10,od);
            for (n=1; n<=image[0]; n=n+1) append_word(image[n]);
            check_reg(5,image[0][7:0]);
            for (n=1; n<=image[0]; n=n+1) begin
                wr(8,n-1);
                check_reg(6,image[n][7:0]);
                check_reg(7,image[n][15:8]);
            end
        end
    endtask
    task automatic finish_run(input [7:0] why);
        integer left;
        begin
            left = 80000;
            while (uo[5] && left>0) begin ticks(1); left = left-1; end
            if (uo[5:4] !== 2'b01 || oe !== 0)
                $fatal(1,"run did not stop safely at %t, uo=%h oe=%h",$time,uo,oe);
            check_reg(3,why);
        end
    endtask
    task automatic check_time(input [23:0] t);
        begin
            check_reg('h1c,t[7:0]); check_reg('h1d,t[15:8]); check_reg('h1e,t[23:16]);
        end
    endtask
    task automatic check_fault(input [15:0] w, input [7:0] why);
        begin
            wr(1,1); append_word(w); wr(1,2); finish_run(why); check_reg(4,0); check_time(0);
        end
    endtask

    task automatic host_checks;
        integer n;
        reg [3:0] tmp;
        begin
            check_reg(0,'h10); check_reg(2,4);
            read_error(6); read_error('h0e); read_error('h11);
            sel(0); xfer('h61,1,tmp); xfer('h20,1,tmp);
            sel(6); xfer('h40,1,tmp); xfer('h30,1,tmp);
            xfer('h21,0,tmp); xfer('h21,1,tmp); xfer('h40,1,tmp);
            put(1,2,1); put(1,3,1); put(7,1,1);
            wr(6,0); put(6,5,1); put(1,2,1); check_reg(5,0);
            wr(7,0); check_reg(5,1); check_reg(6,0); check_reg(7,0);
            put(8,128,1); wr(8,1); read_error(6);
            wr16('h0b,0); put(1,2,1); wr16('h0b,1);
            wr16('h12,3); wr16('h14,2); put(1,2,1);
            wr16('h14,4); wr16('h16,3); put(1,2,1);
            for (n=0; n<8; n=n+1) wr('h0d,n);
            put('h0d,8,1); check_reg('h0f,'h80);
            wr(1,4); check_reg('h0f,0);
            check_fault(16'h0005,4);
            check_fault(16'hf008,4);
            check_fault(16'h0001,6);
            check_fault(16'h0004,8);
            wr(1,1); append_word('hc000); wr(1,2); finish_run(8); check_time(1);
            wr(1,1); append_word('hf000); append_word('hf000);
            wr(1,2); finish_run(9); check_reg('h18,6);
            wr(1,1); append_word('h6000); wr16('hb,4);
            wr(1,2); finish_run(5); check_time(3);
            wr(1,1);
            for(n=0;n<9;n=n+1) append_word(2);
            wr(1,2); finish_run(7); check_reg(4,8); check_reg('hf,8);
            wr(1,1);
            for(n=0;n<128;n=n+1) append_word(16'h5000);
            check_reg(5,128); put(6,0,1); put(7,0,1);
            wr(1,2); finish_run(3); check_reg(4,128); check_time(128);
            // All directions requested, with permission for only one pin.
            wr(1,1); wr(9,1); append_word('h28ff); append_word('h5fff);
            wr(1,2); ticks(3);
            if(oe !== 1 || pin_out !== 0) $fatal(1,"allow mask");
            put(9,255,1); put(1,1,1); read_error(6); read_error('h19);
            wr(1,3); finish_run(2); check_reg(4,1);
            wr(1,2); ticks(2);
            ena=0; #1;
            if (oe !== 0) $fatal(1,"deselect");
            ui=0; ticks(2); ena=1; ticks(8); check_reg(5,0);
            wr(1,1); wr(9,1); append_word('h2801); append_word('h7001);
            wr(1,2); ticks(2); rst_n=0; #1;
            if (oe !== 0) $fatal(1,"reset");
            reset_chip();
            load_image("control.hex",0,'hff); wr(1,2); finish_run(1);
            check_reg(2,8'h26);
            check_reg(14,3); check_reg(14,2); check_reg(14,1); check_reg(14,'h55);
            load_image("stream.hex",0,'hff); wr(1,2);
            for(n=0;n<24;n=n+1) begin
                wr('hd,n+8'h1f); check_reg('he,n+8'h1f);
            end
            wr(1,3); finish_run(2); wr(1,5); check_reg(2,4);
            $display("PASS host handshake, image bounds, FIFO streaming, reset, abort and faults");
        end
    endtask

    localparam integer UART_BIT = (MHZ*1000000+57600)/115200;
    localparam integer UART_START = UART_BIT+1, UART_END = UART_START+10*UART_BIT;
    task automatic uart_tx(input [7:0] value);
        integer t;
        reg [9:0] frame;
        reg expected;
        begin
            frame = {1'b1,value,1'b0};
            wr(13,value); wr(1,2);
            for(t=0;t<=UART_END;t=t+1) begin
                if(t>0) ticks(1);
                expected = (t<UART_START || t>=UART_END) ? 1'b1 : frame[(t-UART_START)/UART_BIT];
                if(oe !== ((t>=1 && t<UART_END) ? 8'h01 : 8'h00) ||
                   pin_out[0] !== expected || uo[5] !== (t<UART_END))
                    $fatal(1,"UART TX T=%0d expected=%b got=%b oe=%h",t,expected,pin_out[0],oe);
            end
            finish_run(1); check_time(UART_END); check_reg(4,12);
        end
    endtask
    // Both receivers must see idle high before interpreting a low sample.
    reg rx_active=0;
    always @(negedge clk)
        if (rx_active && oe!==0) $fatal(1,"receiver drove a pin");

    task automatic start_rx(input integer pin, input bit initially_low, input integer idle);
        begin
            peer='hff;
            peer[pin]=!initially_low;
            wr(1,2);
            if (initially_low) begin
                ticks(12*UART_BIT);
                peer[pin]=1;
            end
            if (idle) ticks(idle);
            if (uo[5:4]!==2'b10)
                $fatal(1,"receiver stopped or interrupted before start on P%0d, idle=%0d",pin,idle);
        end
    endtask
    task automatic abort_rx(input integer pin);
        begin
            start_rx(pin,0,12);
            wr(1,3); finish_run(2); check_reg('hf,0);
        end
    endtask
    task automatic uart_rx(input integer pin, input [7:0] value, input bit bad_stop,
                           input integer period);
        integer n;
        begin
            peer[pin] = 0; ticks(period);
            for(n=0;n<8;n=n+1) begin peer[pin]=value[n]; ticks(period); end
            peer[pin] = !bad_stop; ticks(period); peer[pin]=1;
            finish_run(1);
            if (bad_stop) begin check_reg(2,8'h2d); check_reg('hf,0); end
            else begin check_reg(2,8'h26); check_reg('hf,1); check_reg(14,value); end
        end
    endtask
    task automatic uart_rx_checks(input string file_name, input integer pin);
        begin
            rx_active=1;
            load_image(file_name,0,255);
            start_rx(pin,0,0); uart_rx(pin,8'hc3,0,UART_BIT-3*MHZ/20);
            start_rx(pin,0,3000*MHZ); uart_rx(pin,8'h35,0,UART_BIT+3*MHZ/20);
            start_rx(pin,0,12); uart_rx(pin,0,1,UART_BIT);
            start_rx(pin,1,UART_BIT); uart_rx(pin,8'ha5,0,UART_BIT);
            abort_rx(pin);
            start_rx(pin,0,0); uart_rx(pin,8'h81,0,UART_BIT);
            rx_active=0;
            $display("PASS UART RX P%0d, 3 ms idle, low at start, baud mismatch, framing and abort recovery",pin);
        end
    endtask
    task automatic spi_check(input integer mode, input integer lsb);
        integer t, n, first, clk_edge, sample_edge, idx;
        reg [7:0] tx, rx;
        reg expected_sck;
        begin
            tx=8'ha6; rx=8'h9b; peer='hff;
            load_image($sformatf("spi_%0d_%0d.hex",mode,lsb),7,0);
            wr(13,tx); wr(1,2);
            first = 5 + MHZ/2 + (mode[0] ? 0 : MHZ/4);
            sample_edge = first + (MHZ/2)*(mode%2);
            for(t=1;t<=first+8*MHZ;t=t+1) begin
                n = (t-sample_edge+MHZ/2)/MHZ;
                if (n<0) n=0;
                if (n>7) n=7;
                idx = lsb ? n : 7-n;
                peer[3]=rx[idx];
                ticks(1);
                clk_edge = (t-first)/(MHZ/2);
                expected_sck = mode[1] ^ (t>=first && clk_edge<16 && !(clk_edge%2));
                if (t>=2 && t<first+8*MHZ) begin
                    if (oe !== 7 || pin_out[0] !== expected_sck || pin_out[2] !== (t<5))
                        $fatal(1,"SPI mode %0d T=%0d pins=%h oe=%h",mode,t,pin_out,oe);
                end
                if (t>=sample_edge && (t-sample_edge)%MHZ==0 && t<sample_edge+8*MHZ &&
                    pin_out[1] !== tx[idx]) $fatal(1,"SPI MOSI bit %0d",idx);
            end
            if (!pin_out[2]) $fatal(1,"SPI CS not deasserted");
            finish_run(1); check_reg(14,rx);
        end
    endtask
    task automatic serial_checks;
        integer m;
        begin
            load_image("uart_tx.hex",1,0);
            uart_tx(8'ha6); uart_tx(0); uart_tx(255);
            $display("PASS UART TX %0d clocks/bit",UART_BIT);
            uart_rx_checks("uart_rx.hex",1);
            uart_rx_checks("uart_rx_p7.hex",7);
            for(m=0;m<4;m=m+1) begin spi_check(m,0); spi_check(m,1); end
            $display("PASS SPI modes 0-3, both bit orders, %0d clocks per half cycle",MHZ/2);
        end
    endtask

    task automatic sensor_checks;
        integer j, starts, stops;
        reg [7:0] lo, hi;
        begin
            load_image("i2c_read.hex",3,3);
            sensor_en = 1;
            for(j=0;j<3;j=j+1) begin
                starts=sensor.starts; stops=sensor.stops;
                sensor.stretch_ns = (j==1) ? 18000 : 0;
                sensor.nack_address = (j==2);
                wr(1,2);
                finish_run(1);
                if(sensor.protocol_error || sensor.stops!=stops+1 || sensor.starts!=starts+((j==2)?1:2))
                    $fatal(1,"sensor framing error in case %0d",j);
                if(j==2) begin
                    check_reg(2,'h2d); check_reg('hf,0);
                end else begin
                    check_reg(2,'h26); check_reg(14,'he5);
                    rd('h1c,lo); rd('h1d,hi);
                    if(j==0 && {hi,lo} != 398*MHZ+195) $fatal(1,"read time %0d",{hi,lo});
                    if(j==1 && {hi,lo} <= 398*MHZ+195) $fatal(1,"stretch unobserved");
                    $display("PASS ADXL345 read E5, stretch setting %0d ns, HALT at T=%0d",
                             sensor.stretch_ns,{hi,lo});
                end
            end
            sensor.nack_address=0; sensor_en=0; peer=8'hfd;
            wr16('hb,12); wr(1,2); finish_run(5); check_reg(4,2);
            peer=8'hff;
            $display("PASS I2C NACK and stuck SCL");
        end
    endtask
    always @(negedge clk) begin
        if(sensor_en && ((oe & pin_out) !== 0 || (oe & 8'hfc) !== 0))
            $fatal(1,"unsafe I2C drive");
    end

    task automatic trace_record(input [23:0] t, input [7:0] s, input [7:0] tag);
        begin
            check_reg('h11,t[7:0]); check_reg('h11,t[15:8]); check_reg('h11,t[23:16]);
            check_reg('h11,s); check_reg('h11,tag);
        end
    endtask
    task automatic pulse_checks;
        integer n, width;
        begin
            peer=0;
            load_image("pulse.hex",0,255);
            wr16('h12,19); wr16('h14,29); wr16('h16,60);
            for(n=0;n<4;n=n+1) begin
                case(n)
                    0: width=19;
                    1: width=20;
                    2: width=30;
                    default: width=31;
                endcase
                wr(1,2); ticks(7); peer[4]=1; ticks(width); peer[4]=0;
                finish_run(1);
                check_reg(14,n==1 || n==2);
                check_reg('h19,width-1);
                trace_record(10,16,0); trace_record(10+width,0,0);
                if(n==1 || n==2) trace_record(14+width,0,'h31);
                check_reg('h10,0); read_error('h11);
            end
            load_image("trace.hex",0,255);
            wr16('h12,21); wr16('h14,21); wr16('h16,40);
            wr(1,2);
            for(n=0;n<24;n=n+1) begin
                peer[0]=!peer[0]; peer[1]=(n==19);
                ticks(1);
            end
            finish_run(1); check_reg('h18,3); check_reg('h19,21);
            check_reg(2,'ha5); check_reg('h10,8);
            for(n=0;n<8;n=n+1) trace_record(n+3,(n+1)%2,0);
            wr(1,5); check_reg(2,4);
            $display("PASS pulse classifier, trace bytes, overflow and independent result");
            peer=8'hff;
        end
    endtask

    integer marker_width, marker_count, active_clocks;
    reg monitoring=0, last_marker=0;
    always @(negedge clk) if (monitoring) begin
        if ((oe & 8'hfa) !== 0 || (oe[0] && pin_out[0])) $fatal(1,"target drive");
        if (oe[2] && pin_out[2]) begin
            marker_width=marker_width+1;
            if (!last_marker) marker_count=marker_count+1;
        end
        last_marker=oe[2] && pin_out[2];
        if (oe[0]) active_clocks=active_clocks+1;
    end
    // Generate a controller address probe on the physical inputs. SDA only
    // changes while SCL is low except for START and STOP. Sample the ACK wire.
    task automatic sample_probe(input [7:0] data, output reg ack);
        integer k;
        begin
            peer[0]=0; ticks(200);
            for(k=7;k>=0;k=k-1) begin
                peer[1]=0; ticks(50); peer[0]=data[k]; ticks(150);
                peer[1]=1; ticks(200);
            end
            peer[1]=0; ticks(50); peer[0]=1; ticks(150);
            peer[1]=1; ticks(100);
            if (pins[0] !== !oe[0] || ^oe === 1'bx) $fatal(1,"invalid ACK drive");
            ack=oe[0];
            ticks(100); peer[1]=0; ticks(50); peer[0]=0; ticks(150);
            peer[1]=1; ticks(200); peer[0]=1;
        end
    endtask
    task automatic probe(input [7:0] data, input bit expect_ack);
        reg ack;
        begin
            sample_probe(data,ack);
            if (ack !== expect_ack) $fatal(1,"address=%h expected ACK=%b",data,expect_ack);
        end
    endtask
    task automatic retry_case(input integer age, input [7:0] data, input bit glitch);
        integer verdict, expected_dt;
        reg accepted;
        begin
            verdict = (age<0 || age>1200) ? 5 : (age<200) ? 2 : (age<=800) ? 3 : 4;
            expected_dt = (verdict==5) ? 1200 : age;
            accepted = verdict==3 && data==8'ha6;
            marker_count=0; marker_width=0; active_clocks=0; last_marker=0;
            peer=8'hff; monitoring=1;
            wr(1,2);
            ticks(17); probe(8'ha6,0);
            // The synchronized STOP is seen two samples after capture.
            // Firmware arms on the next edge, so delta(STOP, START) = age+1.
            if (glitch) begin
                ticks(21); peer[1]=0; ticks(10); peer[0]=0;
                ticks(10); peer[0]=1; ticks(10); peer[1]=1;
                ticks(age-50);
            end else if (age>=0) ticks(age+1);
            if (age>=0) probe(data,accepted);
            finish_run(1);
            monitoring=0;
            if(marker_count!=1 || marker_width!=240 || (active_clocks>0)!=accepted)
                $fatal(1,"retry d=%0d marker count=%0d width=%0d drive clocks=%0d",
                       age,marker_count,marker_width,active_clocks);
            check_reg('h18,verdict); check_reg('h19,expected_dt); check_reg('h1a,expected_dt>>8);
            check_reg(2,accepted ? 8'h27 : 8'h2f);
            check_reg('hf,accepted ? 2 : 1);
            check_reg(14,'ha6); if(accepted) check_reg(14,'ha6);
            check_reg('h10,2);
        end
    endtask
    task automatic retry_checks;
        integer n;
        begin
            load_image("retry.hex",5,3);
            wr16('h12,200); wr16('h14,800); wr16('h16,1200);
            retry_case(199,'ha6,0); retry_case(200,'ha6,0); retry_case(201,'ha6,0);
            retry_case(799,'ha6,0); retry_case(800,'ha6,0); retry_case(801,'ha6,0);
            retry_case(1199,'ha6,0); retry_case(1200,'ha6,0); retry_case(1201,'ha6,0);
            retry_case(-1,'ha6,0); retry_case(200,'ha8,0); retry_case(200,'ha6,1);
            $display("PASS 12 retry cases, first NACK, qualified ACK, 240-clock marker");
            if($test$plusargs("sweep")) begin
                for(n=1;n<=1201;n=n+1) retry_case(n,'ha6,0);
                $display("PASS all 1201 digital retry ages through DUT pins");
            end
        end
    endtask

    `include "protocol_checks.svh"
    `include "response_checks.svh"
    `include "parallel_checks.svh"

`ifndef MAPPED
    `include "program_checks.svh"
    reg [15:0] probe_word;
    wire is_legal;
    reg expected_legal [0:65535];
    pf_decode probe_decode (.word(probe_word), .legal(is_legal));
    integer code;
    initial if (!$test$plusargs("programs")) begin
        $readmemb("legal.mem",expected_legal);
        for(code=0;code<65536;code=code+1) begin
            probe_word=code; #0.01;
            if(is_legal !== expected_legal[code]) $fatal(1,"decode mismatch %h",probe_word);
        end
        $display("PASS all 65536 word encodings against ISA");
    end
`endif
    initial begin
        if($test$plusargs("waves")) begin
            $dumpfile("pins.vcd");
            $dumpvars(1,pf_pin_tb);
        end
`ifndef MAPPED
        if ($test$plusargs("programs")) begin
            program_checks();
            $finish;
        end
`endif
        reset_chip();
        if ($test$plusargs("bus")) begin
            bus_checks();
            $finish;
        end
        if ($test$plusargs("measure")) begin
            measure_responses();
            $finish;
        end
        host_checks();
        serial_checks();
        sensor_checks();
        pulse_checks();
        retry_checks();
        jtag_checks();
        ps2_checks();
        onewire_checks();
        window_checks();
        bus_checks();
        $display("PASS ProtocolForge pins, %0d reads, %0d writes",reads,writes);
        $finish;
    end
endmodule
`default_nettype wire
