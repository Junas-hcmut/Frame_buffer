#!/bin/bash
# =====================================================================
# run_precheck.sh - kiểm tra nhanh khả năng tổng hợp bằng công cụ mã nguồn mở
# (không cần Cadence). Dùng trước khi đưa RTL lên server có Genus.
#
#   ./run_precheck.sh                      # chỉ kiểm cấu trúc (latch, đa nguồn, vòng tổ hợp)
#   ./run_precheck.sh <file.lib>           # thêm ánh xạ cell + diện tích theo thư viện
#
# Cần: sv2v (github.com/zachjs/sv2v) và yosys (hoặc pip install yowasp-yosys).
# Số liệu ở đây chỉ là ước lượng sơ bộ, không thay cho Genus.
# =====================================================================
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
WORK="$HERE/work"; mkdir -p "$WORK/rtl_pp"
YOSYS=$(command -v yosys || command -v yowasp-yosys || true)
[ -n "$YOSYS" ] || { echo "Cần yosys hoặc yowasp-yosys"; exit 1; }
command -v sv2v >/dev/null || { echo "Cần sv2v trong PATH"; exit 1; }

# 1. Bỏ vùng translate_off (assertion mô phỏng) giống Genus, rồi SV -> Verilog
FILES=()
while read -r f; do
    [ -z "$f" ] && continue
    src="$REPO/sim/$f"; dst="$WORK/rtl_pp/$(basename "$f")"
    python3 - "$src" "$dst" <<'PY'
import re,sys
s=open(sys.argv[1]).read()
s=re.sub(r'//\s*synopsys translate_off.*?//\s*synopsys translate_on','',s,flags=re.S)
open(sys.argv[2],'w').write(s)
PY
    FILES+=("$dst")
done < "$REPO/sim/rtl.f"
sv2v --top=u02_top "${FILES[@]}" > "$WORK/u02_top.v"

# 2. Yosys (chạy trong work/ với đường dẫn tương đối: yowasp-yosys chỉ thấy thư mục hiện tại)
LIB=""
if [ -n "$1" ]; then cp "$1" "$WORK/cells.lib"; LIB=cells.lib; fi
cd "$WORK"
{
  echo "read_verilog -sv u02_top.v"
  echo "hierarchy -check -top u02_top"
  echo "synth -top u02_top"
  echo "tee -o check.txt check -assert"
  if [ -n "$LIB" ]; then
    echo "dfflegalize -cell \$_DFF_P_ 01 -cell \$_DFF_PN0_ 01 -cell \$_DFF_PN1_ 01"
    echo "dfflibmap -liberty $LIB"
    echo "abc -liberty $LIB"
    echo "opt_clean"
    echo "tee -o stat.txt stat -liberty $LIB"
  else
    echo "tee -o stat.txt stat"
  fi
} > precheck.ys
"$YOSYS" -q -l precheck.log precheck.ys >/dev/null 2>&1 || { echo "Yosys lỗi, xem $WORK/precheck.log"; exit 1; }
if grep -q "Latch inferred" precheck.log; then grep "Latch inferred" precheck.log; else echo "Không có latch."; fi
tail -1 check.txt
grep -E "Chip area|sequential" stat.txt | tail -2 || true
echo "Chi tiết: $WORK/stat.txt"
