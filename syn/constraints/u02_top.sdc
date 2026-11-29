# =====================================================================
# u02_top.sdc - ràng buộc tổng hợp cho U02 (bản thu gọn ĐA2)
#
# Hai miền xung nhịp:
#   clk      150 MHz   (clk_sys: APB, AXI4, AXI4-Stream, mọi khối điều khiển)
#   clk_isp  25,175 MHz (VGA 640x480: phía ghi của async_fifo trong isp_ingress)
# Hai miền chỉ gặp nhau ở async_fifo (con trỏ Gray, đồng bộ 2 tầng) và
# rst_sync (reset miền ISP), nên khai báo bất đồng bộ.
#
# Đơn vị: ns, pF. Có thể đổi CLK_PERIOD để dò Fmax (run_genus.sh làm việc này).
# =====================================================================

set CLK_PERIOD     6.667
set ISP_PERIOD     39.722

# Tỉ lệ chu kỳ dành cho logic bên ngoài ở mỗi cổng I/O (giả định 30 %)
set IO_FRAC        0.30

# ---------------- Clock ----------------
create_clock -name clk     -period $CLK_PERIOD [get_ports clk]
create_clock -name clk_isp -period $ISP_PERIOD [get_ports clk_isp]

# Lệch pha + jitter (trước CTS, nên để dư)
set_clock_uncertainty -setup 0.20 [get_clocks clk]
set_clock_uncertainty -hold  0.05 [get_clocks clk]
set_clock_uncertainty -setup 0.30 [get_clocks clk_isp]
set_clock_uncertainty -hold  0.05 [get_clocks clk_isp]
set_clock_transition  0.10 [get_clocks {clk clk_isp}]

# Hai miền bất đồng bộ: không kiểm timing giữa chúng.
# An toàn vì mọi tín hiệu qua ranh giới đều đi qua async_fifo hoặc rst_sync.
set_clock_groups -asynchronous -group [get_clocks clk] -group [get_clocks clk_isp]

# ---------------- Reset ----------------
# rst_n vào thẳng chân reset bất đồng bộ của miền clk (giả định đã đồng bộ ở
# SoC) và vào rst_sync của miền ISP. Cây reset được dựng ở bước P&R.
set_false_path -from [get_ports rst_n]

# ---------------- Cổng vào / ra miền clk ----------------
set IN_CLK [get_ports {paddr* psel penable pwrite pwdata* \
                       m_axi_awready m_axi_wready m_axi_bid* m_axi_bresp* m_axi_bvalid \
                       m_axi_arready m_axi_rid* m_axi_rdata* m_axi_rresp* m_axi_rlast m_axi_rvalid \
                       m_axis_tready u01_ibuf_release}]
set_input_delay  [expr {$IO_FRAC * $CLK_PERIOD}] -clock clk $IN_CLK
set_output_delay [expr {$IO_FRAC * $CLK_PERIOD}] -clock clk [all_outputs]

# ---------------- Cổng vào miền clk_isp ----------------
set_input_delay  [expr {$IO_FRAC * $ISP_PERIOD}] -clock clk_isp \
                 [get_ports {isp_valid isp_data* isp_sof isp_eol}]

# ---------------- Môi trường ----------------
set_input_transition 0.10 [all_inputs]
set_load             0.01 [all_outputs]
