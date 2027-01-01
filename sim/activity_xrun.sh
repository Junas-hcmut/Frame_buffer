#!/bin/bash
# Records the switching activity of u02_top with Xcelium -> u02_top.tcf (used by syn/scripts/run_genus.sh -s)
set -e; cd "$(dirname "$0")"
cat > activity_xrun.tcl <<'TCL'
dumptcf -scope tb_u02_top.dut -output u02_top.tcf -overwrite
run
dumptcf -end
exit
TCL
xrun -64bit -sv -timescale 1ns/1ps -access +r -f rtl.f ../tb/tb_u02_top.sv -top tb_u02_top \
     -input activity_xrun.tcl -l activity_xrun.log +FRAMES=2
grep -E "PASS|FAIL" activity_xrun.log
