#!/bin/bash
# run_lec.sh <slow.lib> <syn/out/folder>  - RTL against netlist with Conformal
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
LIB="$(readlink -f "$1")"; NET="$(readlink -f "$2")/u02_top_netlist.v"
[ -f "$LIB" ] && [ -f "$NET" ] || { sed -n 2p "$0"; exit 1; }
RTL=$(cd "$REPO/sim" && xargs readlink -f < rtl.f | tr '\n' ' ')
OUT="$REPO/syn/lec_out"; mkdir -p "$OUT"; cd "$OUT"

cat > lec.do <<DOF
set log file lec.log -replace
read library -both -liberty $LIB
read design -systemverilog -golden $RTL
read design -verilog -revised $NET
set root module u02_top -both
set flatten model -seq_constant -seq_constant_x_to 0 -gated_clock -nodff_to_dlat_zero -nodff_to_dlat_feedback
set mapping method -phase
set analyze option -auto
set system mode lec
add compared points -all
compare
report verification
report compare data -class nonequivalent
exit -force
DOF
lec -XL -nogui -dofile lec.do > console.txt 2>&1
grep -iE "Equivalent|Abort|Unmapped" lec.log | tail -20
