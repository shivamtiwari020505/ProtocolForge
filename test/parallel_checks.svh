// SPDX-License-Identifier: Apache-2.0
// Pin-only four-bit peripheral. Return (request + 1) modulo 16 on P7..P4.
localparam [31:0] BUS_DATA = 32'he1c3f0a5; // first transition is 0101 -> 1010
task automatic bus_exchange(input bit atomic);
    integer t, n, j, first, halt_at, transition;
    reg [3:0] expected, value;
    begin
        peer='hff;
        if (atomic) load_image("bus.hex",15,0);
        else load_image("bus_legacy.hex",15,0);
        for (n=0;n<8;n=n+1) begin
            value=BUS_DATA[4*n+:4];
            wr(13,{~value,value});
        end
        first=atomic ? 2 : 5;
        halt_at=atomic ? 57 : 137;
        expected=BUS_DATA[3:0];
        wr(1,2);
        for (t=0;t<=halt_at;t=t+1) begin
            if (t) ticks(1);
            if (uo[5] !== (t<halt_at)) $fatal(1,"unexpected RUN on bus clock %0d",t);
            if (t<first || t==halt_at) begin
                if (oe!==0) $fatal(1,"bus drive before DIR or after HALT");
            end else begin
                for (n=1;n<8;n=n+1) begin
                    transition=atomic ? 2+7*n : 2+17*n;
                    for (j=0;j<4;j=j+1)
                        if (t==transition+(atomic ? 0 : j)) expected[j]=BUS_DATA[4*n+j];
                end
                if (oe!==8'h0f || pins[3:0]!==expected)
                    $fatal(1,"bus T=%0d expected=%h pins=%h oe=%h",t,expected,pins,oe);
                peer[7:4]=pins[3:0]+4'd1;
            end
        end
        finish_run(1); check_time(halt_at); check_reg(15,8);
        for (n=0;n<8;n=n+1) begin
            value=BUS_DATA[4*n+:4];
            check_reg(14,{value+4'd1,value});
        end
        check_reg(15,0);
        $display("PASS 8 parallel transfers, atomic=%0d, %0d words, %0d execution clocks including HALT",
                 atomic,image[0],halt_at+1);
    end
endtask

task automatic masked_writes(input [7:0] allow, input [7:0] od);
    integer t;
    reg [7:0] value, enables;
    begin
        load_image("masks.hex",allow,od);
        wr(1,2);
        for (t=0;t<=9;t=t+1) begin
            if (t) ticks(1);
            case (t)
                3,4: value=8'haa;  // low nibble followed by zero mask
                5,6,7: value=8'h5a; // reuse O on the high nibble and all pins
                default: value=8'ha5;
            endcase
            enables=(t==0 || t==9) ? 0 : allow & ~(od & value);
            if (pin_out!==(value & ~od) || oe!==enables)
                $fatal(1,"WRITE T=%0d out=%h oe=%h",t,pin_out,oe);
        end
        finish_run(1); check_time(9);
    end
endtask

task automatic sample_bus;
    begin
        load_image("samples.hex",0,255);
        peer=0; wr(1,2);
        // A new byte on every clock exposes stale samples and mixed bytes.
        // A change after edge 0 is visible to SAMPLE at edge 3.
        peer=8'ha6; ticks(1); peer=8'hff; ticks(1);
        peer=8'h39; ticks(1); peer=8'h00; ticks(1);
        finish_run(1); check_time(7); check_reg(15,2);
        check_reg(14,8'ha6); check_reg(14,8'h39);
    end
endtask

task automatic bus_checks;
    begin
        bus_exchange(0);
        bus_exchange(1);
        masked_writes(255,0);
        masked_writes(8'h3f,8'h0c);
        masked_writes(0,255);
        sample_bus();
        check_fault(16'h1500,4);
        check_fault(16'h4101,4);
        $display("PASS atomic transitions, masked outputs, open drain and synchronized SAMPLE");
        peer='hff;
    end
endtask
