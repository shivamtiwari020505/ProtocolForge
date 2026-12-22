`default_nettype none
`timescale 1ns / 1ps

/* This testbench just instantiates the module and makes some convenient wires
   that can be driven / tested by the cocotb test.py.
*/
module tb ();

  // Dump the signals to a FST file. You can view it with gtkwave or surfer.
  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end

  // Wire up the inputs and outputs:
  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  reg [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  // In target tests, resolve released lines high and let either endpoint
  // pull them low. uio_in is also used by the independent test controller.
  reg i2c_bus = 0;
  wire [7:0] peer_oe;
  wire [7:0] bus_pins = uio_in & ~uio_oe & ~peer_oe;
`ifdef GL_TEST
  assign peer_oe = 0;
`else
  reg [7:0] peer_ui = 0;
  wire [7:0] peer_uo, peer_out;
  tt_um_protocolforge controller (
      .ui_in(peer_ui), .uo_out(peer_uo),
      .uio_in(bus_pins), .uio_out(peer_out), .uio_oe(peer_oe),
      .ena(i2c_bus), .clk(clk), .rst_n(rst_n)
  );
  always @(negedge clk)
    if (i2c_bus && ((peer_oe & peer_out) !== 0 || (peer_oe & ~8'h03) !== 0))
      $fatal(1, "controller drove outside its open-drain bus");
`endif
  always @(negedge clk)
    if (i2c_bus && (uio_oe & uio_out) !== 0)
      $fatal(1, "target drove high");

  tt_um_protocolforge user_project (
      .ui_in  (ui_in),    // Dedicated inputs
      .uo_out (uo_out),   // Dedicated outputs
      .uio_in (i2c_bus ? bus_pins : uio_in),
      .uio_out(uio_out),  // IOs: Output path
      .uio_oe (uio_oe),   // IOs: Enable path (active high: 0=input, 1=output)
      .ena    (ena),      // enable - goes high when design is selected
      .clk    (clk),      // clock
      .rst_n  (rst_n)     // not reset
  );

endmodule
