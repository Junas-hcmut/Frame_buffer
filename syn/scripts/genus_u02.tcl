# genus_u02.tcl - synthesis of u02_top (Genus, Common UI). Started by run_genus.sh, which sets:
#   U02_LIB  U02_PERIOD  U02_OUT  U02_CG (0/1)  U02_TCF  U02_CPUS
set SYN [file dirname [file dirname [file normalize [info script]]]]
set SIM [file join [file dirname $SYN] sim]
set OUT $::env(U02_OUT)
set RPT [file join $OUT reports]
file mkdir $RPT

set_db hdl_error_on_blackbox true
set_db auto_ungroup none              ;# keep the hierarchy to read area per block
set_db syn_generic_effort medium
set_db syn_map_effort     medium
set_db syn_opt_effort     medium
if {$::env(U02_CG)} { set_db lp_insert_clock_gating true }
set_db max_cpus_per_server $::env(U02_CPUS)

# RTL in the order of sim/rtl.f
read_libs $::env(U02_LIB)
set fh [open [file join $SIM rtl.f]]; set files [split [string trim [read $fh]] "\n"]; close $fh
set RTL {}
foreach f $files { lappend RTL [file normalize [file join $SIM $f]] }
read_hdl -sv $RTL
elaborate u02_top
check_design -unresolved

# Constraints with the requested clock period
set fh [open [file join $SYN constraints u02_top.sdc]]; set sdc [read $fh]; close $fh
regsub -line {^set CLK_PERIOD\s+\S+} $sdc "set CLK_PERIOD $::env(U02_PERIOD)" sdc
set fh [open [file join $OUT run.sdc] w]; puts $fh $sdc; close $fh
read_sdc [file join $OUT run.sdc]

syn_generic
syn_map
syn_opt

if {$::env(U02_TCF) ne ""} { read_stimulus -file $::env(U02_TCF) -dut_instance dut -format tcf }

report_qor          > [file join $RPT qor.rpt]
report_timing -max_paths 20 > [file join $RPT timing.rpt]
report_timing -from [all_registers] -to [all_registers] -max_paths 5 > [file join $RPT timing_C2C.rpt]
report_area         > [file join $RPT area.rpt]
report_area -depth 3 > [file join $RPT area_hier.rpt]
report_gates        > [file join $RPT gates.rpt]
report_power        > [file join $RPT power.rpt]
report_clock_gating > [file join $RPT clock_gating.rpt]
write_hdl           > [file join $OUT u02_top_netlist.v]
write_sdc           > [file join $OUT u02_top_out.sdc]
exit
