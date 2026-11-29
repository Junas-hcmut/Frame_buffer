# ------------------------------------------------------------------
# sim/saif_u02.do - xuất hoạt động chuyển mạch (SAIF) của u02_top
# để Genus tính công suất (syn/scripts/run_genus.sh -s ../../sim/u02_top.saif)
#
# Chạy từ thư mục sim/ bằng ModelSim SE / Questa (bản có lệnh power):
#   vsim -c -do saif_u02.do
# Kịch bản: tb_u02_top, 2 khung VGA, camera ghi liên tục và phần mềm đẩy ROI
# dồn dập (tải nặng hơn thực tế -> công suất là cận trên).
# Nếu bản ModelSim không có lệnh "power", dùng nhánh VCD ở cuối tệp.
# ------------------------------------------------------------------
set TB ../tb
if {[file exists work]} { vdel -lib work -all }
vlib work
vlog -sv -work work -f rtl.f $TB/tb_u02_top.sv

vsim -onfinish stop -voptargs=+acc work.tb_u02_top +FRAMES=2

# Ghi toggle của mọi tín hiệu trong DUT (cổng + nội bộ, đệ quy)
power add -r -in -out -inout -internal /tb_u02_top/dut/*
run -all
power report -all -bsaif u02_top.saif
echo "Đã ghi u02_top.saif (instance trong tệp: tb_u02_top/dut)"

# ---- Nhánh VCD (nếu không có lệnh power) ----
# Bỏ chú thích 4 dòng dưới, chú thích 3 dòng power ở trên:
#   vcd file u02_top.vcd
#   vcd add -r /tb_u02_top/dut/*
#   run -all
#   vcd flush
# Tệp VCD rất lớn (hàng GB cho 2 khung); Genus đọc bằng
#   ./run_genus.sh -l <lib> -s ../../sim/u02_top.vcd

quit -sim
if {[batch_mode]} { quit -f }
