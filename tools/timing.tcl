# Ideal-clock register paths on the same typical mapping at each corner.
# No pad delays, extracted wires or clock tree are included.
read_liberty $::env(PF_LIB)
read_verilog $::env(PF_NETLIST)
link_design tt_um_protocolforge
create_clock -name clk -period 25.0 [get_ports clk]
set regs [all_registers -clock clk]
if {[llength $regs] == 0} { error "No registers clocked by clk" }
puts "Clocked registers: [llength $regs]"
foreach kind {max min} {
    report_checks -from $regs -to $regs -path_delay $kind -digits 4
}
exit
