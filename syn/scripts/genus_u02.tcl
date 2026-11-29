# =====================================================================
# genus_u02.tcl - tổng hợp U02 (bản thu gọn ĐA2) bằng Cadence Genus
#                 (giao diện Common UI, Genus 19.x trở lên)
#
# Chạy qua syn/scripts/run_genus.sh, hoặc trực tiếp:
#   cd syn && genus -batch -files scripts/genus_u02.tcl
#
# Tham số qua biến môi trường (đều có mặc định):
#   U02_LIB        đường dẫn tệp .lib (nhiều tệp cách nhau bằng dấu cách).
#                  Không đặt thì script tự dò các vị trí gpdk045 thường gặp.
#   U02_PERIOD     chu kỳ clk (ns), mặc định 6.667 (150 MHz)
#   U02_EFFORT     low | medium | high, mặc định medium
#   U02_SAIF       tệp SAIF/VCD từ mô phỏng để tính công suất (tùy chọn)
#   U02_SAIF_INST  đường tới DUT trong tệp đó, mặc định tb_u02_top/dut
#   U02_CG         1 = cho Genus chèn clock gating (mặc định 0)
#   U02_TAG        tên thư mục kết quả, mặc định <tên lib>_<chu kỳ>ns
# =====================================================================

# ---------------- Đường dẫn ----------------
set SCRIPT_DIR [file dirname [file normalize [info script]]]
set SYN_DIR    [file dirname $SCRIPT_DIR]
set REPO_DIR   [file dirname $SYN_DIR]
set SIM_DIR    [file join $REPO_DIR sim]
set DESIGN     u02_top

proc envor {name def} {
    if {[info exists ::env($name)] && $::env($name) ne ""} { return $::env($name) }
    return $def
}

set PERIOD  [envor U02_PERIOD 6.667]
set EFFORT  [envor U02_EFFORT medium]
set SAIF    [envor U02_SAIF ""]
set SAIF_I  [envor U02_SAIF_INST tb_u02_top/dut]
set CG      [envor U02_CG 0]

# ---------------- Thư viện ----------------
set LIBS [envor U02_LIB ""]
if {$LIBS eq ""} {
    # Các vị trí hay gặp của gpdk045 / thư viện 45 nm trong bộ đào tạo Cadence.
    # Thêm đường dẫn của server trường vào đây nếu cần.
    set cands {}
    foreach root [list [envor GPDK045_DIR ""] [envor GPDK045 ""] \
                      /home/install/FOUNDRY/digital/45nm \
                      /opt/cadence/gpdk045 /cad/gpdk045 /tools/gpdk045] {
        if {$root eq ""} { continue }
        lappend cands {*}[glob -nocomplain $root/gsclib045*/gsclib045/timing/slow_vdd1v0_basicCells.lib \
                                            $root/gsclib045/timing/slow_vdd1v0_basicCells.lib \
                                            $root/dig/lib/slow.lib $root/LIBS/lib/max/slow.lib]
    }
    if {[llength $cands] == 0} {
        puts "LOI: không tìm thấy thư viện. Đặt U02_LIB=<đường dẫn tới slow*.lib> rồi chạy lại."
        exit 1
    }
    set LIBS [lindex $cands 0]
}
foreach l $LIBS {
    if {![file exists $l]} { puts "LOI: không có tệp thư viện $l"; exit 1 }
}

set LIBTAG [file rootname [file tail [lindex $LIBS 0]]]
set TAG    [envor U02_TAG "${LIBTAG}_${PERIOD}ns"]
set OUT    [file join $SYN_DIR out $TAG]
set RPT    [file join $OUT reports]
file mkdir $RPT

puts "==== U02 synthesis: lib=$LIBS period=${PERIOD}ns effort=$EFFORT out=$OUT"

# ---------------- Thiết lập ----------------
set_db information_level 7
set_db hdl_track_filename_row_col true
set_db hdl_error_on_blackbox true
set_db auto_ungroup none                ;# giữ phân cấp để đọc diện tích từng khối
set_db syn_generic_effort $EFFORT
set_db syn_map_effort     $EFFORT
set_db syn_opt_effort     $EFFORT
if {$CG} { set_db lp_insert_clock_gating true }

read_libs $LIBS

# ---------------- Đọc RTL theo đúng thứ tự của sim/rtl.f ----------------
set RTL {}
set fh [open [file join $SIM_DIR rtl.f] r]
while {[gets $fh line] >= 0} {
    set line [string trim $line]
    if {$line eq "" || [string match "#*" $line] || [string match "//*" $line]} { continue }
    lappend RTL [file normalize [file join $SIM_DIR $line]]
}
close $fh
puts "RTL ([llength $RTL] tệp):"; foreach f $RTL { puts "  $f" }

read_hdl -language sv $RTL
elaborate $DESIGN
current_design $DESIGN

check_design -unresolved
check_design -all > [file join $RPT check_design.rpt]

# ---------------- Ràng buộc (đổi chu kỳ theo U02_PERIOD) ----------------
set fh [open [file join $SYN_DIR constraints u02_top.sdc] r]; set sdc [read $fh]; close $fh
regsub -line {^set CLK_PERIOD\s+\S+} $sdc "set CLK_PERIOD     $PERIOD" sdc
set SDC_RUN [file join $OUT u02_top_run.sdc]
set fh [open $SDC_RUN w]; puts $fh $sdc; close $fh
read_sdc $SDC_RUN

catch { check_timing_intent > [file join $RPT check_timing.rpt] }

# Nhóm đường để đọc timing theo loại (vào->thanh ghi, thanh ghi->thanh ghi, ...)
catch {
    define_cost_group -name I2C -design $DESIGN
    define_cost_group -name C2O -design $DESIGN
    define_cost_group -name C2C -design $DESIGN
    define_cost_group -name I2O -design $DESIGN
    path_group -from [all_inputs]    -to [all_registers] -group I2C -name I2C
    path_group -from [all_registers] -to [all_outputs]   -group C2O -name C2O
    path_group -from [all_registers] -to [all_registers] -group C2C -name C2C
    path_group -from [all_inputs]    -to [all_outputs]   -group I2O -name I2O
}

# ---------------- Tổng hợp ----------------
syn_generic
catch { report_area > [file join $RPT area_generic.rpt] }
syn_map
syn_opt

# ---------------- Công suất từ mô phỏng (tùy chọn) ----------------
if {$SAIF ne ""} {
    if {[catch { read_stimulus -file $SAIF -dut_instance $SAIF_I } e1]} {
        puts "read_stimulus lỗi ($e1), thử read_saif"
        if {[catch { read_saif -instance $SAIF_I $SAIF } e2]} {
            puts "CANH BAO: không đọc được $SAIF ($e2); công suất dùng hoạt động mặc định"
        }
    }
}

# ---------------- Báo cáo ----------------
proc rpt {file cmd} {
    if {[catch { uplevel 1 "$cmd > {$file}" } e]} { puts "CANH BAO: '$cmd' lỗi: $e" }
}
rpt [file join $RPT qor.rpt]            {report_qor}
rpt [file join $RPT timing.rpt]         {report_timing -max_paths 20}
rpt [file join $RPT timing_summary.rpt] {report_timing -summary}
foreach g {I2C C2C C2O I2O} {
    rpt [file join $RPT timing_$g.rpt]  "report_timing -group $g -max_paths 5"
}
rpt [file join $RPT area.rpt]           {report_area}
rpt [file join $RPT area_hier.rpt]      {report_area -depth 3}
rpt [file join $RPT gates.rpt]          {report_gates}
rpt [file join $RPT power.rpt]          {report_power}
rpt [file join $RPT power_hier.rpt]     {report_power -by_hierarchy -levels 2}
rpt [file join $RPT clocks.rpt]         {report_clocks}
rpt [file join $RPT clock_gating.rpt]   {report_clock_gating}
rpt [file join $RPT messages.rpt]       {report_messages}

# ---------------- Kết quả ----------------
write_hdl > [file join $OUT ${DESIGN}_netlist.v]
write_sdc > [file join $OUT ${DESIGN}_out.sdc]
catch { write_sdf -timescale ns -nonegchecks -recrem split -edges check_edge > [file join $OUT ${DESIGN}.sdf] }

puts "==== XONG. Báo cáo ở $RPT"
exit
