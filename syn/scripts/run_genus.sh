#!/bin/bash
# run_genus.sh -l <slow.lib> [-p "6.667 5.0"] [-s activity.tcf] [-g]
#   -p clock periods in ns    -s switching activity for power    -g clock gating
# Results: syn/out/<period>ns[_tcf][_cg]/
SYN="$(cd "$(dirname "$0")/.." && pwd)"
PERIODS=6.667; export U02_CG=0 U02_TCF="" U02_CPUS="${U02_CPUS:-1}"
while getopts "l:p:s:g" o; do case $o in
    l) export U02_LIB="$(readlink -f "$OPTARG")" ;;
    p) PERIODS="$OPTARG" ;;
    s) export U02_TCF="$(readlink -f "$OPTARG")" ;;
    g) export U02_CG=1 ;;
    *) sed -n 2,4p "$0"; exit 1 ;;
esac; done
[ -f "$U02_LIB" ] || { sed -n 2,4p "$0"; exit 1; }

for P in $PERIODS; do
    TAG="${P}ns"; [ -n "$U02_TCF" ] && TAG="${TAG}_tcf"; [ $U02_CG = 1 ] && TAG="${TAG}_cg"
    export U02_PERIOD="$P" U02_OUT="$SYN/out/$TAG"; mkdir -p "$U02_OUT"
    (cd "$U02_OUT" && genus -batch -files "$SYN/scripts/genus_u02.tcl" -log genus)
    echo "$TAG: $(grep -m1 -i slack "$U02_OUT/reports/timing_C2C.rpt")"
done
