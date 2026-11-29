#!/bin/bash
# =====================================================================
# run_genus.sh - chạy tổng hợp U02 bằng Genus, một hoặc nhiều chu kỳ clock
#
#   ./run_genus.sh -l /path/to/slow_vdd1v0_basicCells.lib            # 150 MHz
#   ./run_genus.sh -l <lib> -p "6.667 5.0 4.0"                       # dò Fmax
#   ./run_genus.sh -l <lib> -s ../../sim/u02_top.saif                # công suất theo SAIF
#   ./run_genus.sh -l <lib> -e high -g                               # effort cao + clock gating
#
# Kết quả: syn/out/<lib>_<chu kỳ>ns/{reports/, u02_top_netlist.v, ...}
# Log:     syn/out/<lib>_<chu kỳ>ns/genus.log
# =====================================================================
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SYN="$(dirname "$HERE")"

PERIODS="6.667"
while getopts "l:p:s:i:e:gh" opt; do
    case $opt in
        l) export U02_LIB="$OPTARG" ;;
        p) PERIODS="$OPTARG" ;;
        s) export U02_SAIF="$(readlink -f "$OPTARG")" ;;
        i) export U02_SAIF_INST="$OPTARG" ;;
        e) export U02_EFFORT="$OPTARG" ;;
        g) export U02_CG=1 ;;
        *) sed -n '2,13p' "$0"; exit 0 ;;
    esac
done

command -v genus >/dev/null || { echo "Không tìm thấy lệnh genus (cần source môi trường Cadence trước)"; exit 1; }

for P in $PERIODS; do
    export U02_PERIOD="$P"
    LIBTAG=$(basename "${U02_LIB%% *}" .lib); [ -z "$U02_LIB" ] && LIBTAG=auto
    export U02_TAG="${LIBTAG}_${P}ns"
    OUT="$SYN/out/$U02_TAG"; mkdir -p "$OUT"
    echo "==== Genus: chu kỳ $P ns -> $OUT"
    ( cd "$OUT" && genus -batch -files "$HERE/genus_u02.tcl" -log "$OUT/genus" ) || echo "Genus báo lỗi ở chu kỳ $P ns, xem $OUT/genus.log"
    if [ -f "$OUT/reports/timing.rpt" ]; then
        echo "  slack xấu nhất: $(grep -m1 -i 'slack' "$OUT/reports/timing.rpt" | tr -s ' ')"
    fi
done
