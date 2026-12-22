// SPDX-License-Identifier: Apache-2.0
`timescale 1ns/1ps
`default_nettype none

// The leading nibble selects the operation group. Every reserved field
// is checked before allowing an instruction to update architectural state.
module pf_decode (
    input wire [15:0] word,
    output reg legal
);
    wire [4:0] cond = word[11:7];
    always @* begin
        case (word[15:12])
            4'h0: legal = word[11:0] <= 12'd4;
            4'h1: legal = word[10:8] == 0 || word[11:8] == 4'h4; // SET, WRITE
            4'h2: legal = word[10:8] == 0;
            4'h3, 4'hd: legal = word[7:0] == 0;
            4'h4: legal = word[7:0] == 0 || word[11:0] == 12'h001; // IN, SAMPLE
            4'h5: legal = 1;
            4'h6: legal = word[6:0] == 0;
            4'h7: legal = cond != 7 && cond <= 28;
            4'h8, 4'ha: legal = word[9:8] == 0;
            4'h9: legal = word[10:7] == 0;
            4'hb: legal = word[11:8] == 0 && word[7:0] != 0;
            4'hc: legal = word[11:7] == 0;
            4'he: legal = word[11:8] == 0;
            4'hf: legal = word[2:0] == 0 && (word[7] || word[6:3] == 0);
            default: legal = 0;
        endcase
    end
endmodule

`default_nettype wire
