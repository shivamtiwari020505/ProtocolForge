// SPDX-License-Identifier: Apache-2.0
`timescale 1ns/1ps
(* blackbox *) module RM_IHPSG13_1P_64x16_c2 (
    A_CLK, A_MEN, A_WEN, A_REN, A_ADDR, A_DIN, A_DLY, A_DOUT
);
    input A_CLK, A_MEN, A_WEN, A_REN, A_DLY;
    input [5:0] A_ADDR;
    input [15:0] A_DIN;
    output [15:0] A_DOUT;
endmodule
