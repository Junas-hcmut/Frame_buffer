# u02_top - synthesis constraints (ns, pF)
# clk 150 MHz and clk_isp 25.175 MHz meet only in async_fifo and rst_sync.

set CLK_PERIOD     6.667
set ISP_PERIOD     39.722
set IO_FRAC        0.30    ;# share of the period used outside each port

create_clock -name clk     -period $CLK_PERIOD [get_ports clk]
create_clock -name clk_isp -period $ISP_PERIOD [get_ports clk_isp]

set_clock_uncertainty -setup 0.20 [get_clocks clk]
set_clock_uncertainty -hold  0.05 [get_clocks clk]
set_clock_uncertainty -setup 0.30 [get_clocks clk_isp]
set_clock_uncertainty -hold  0.05 [get_clocks clk_isp]
set_clock_transition  0.10 [get_clocks {clk clk_isp}]

set_clock_groups -asynchronous -group [get_clocks clk] -group [get_clocks clk_isp]
set_false_path -from [get_ports rst_n]

set IN_CLK [get_ports {paddr* psel penable pwrite pwdata* \
                       m_axi_awready m_axi_wready m_axi_bid* m_axi_bresp* m_axi_bvalid \
                       m_axi_arready m_axi_rid* m_axi_rdata* m_axi_rresp* m_axi_rlast m_axi_rvalid \
                       m_axis_tready u01_ibuf_release}]
set_input_delay  [expr {$IO_FRAC * $CLK_PERIOD}] -clock clk $IN_CLK
set_output_delay [expr {$IO_FRAC * $CLK_PERIOD}] -clock clk [all_outputs]
set_input_delay  [expr {$IO_FRAC * $ISP_PERIOD}] -clock clk_isp \
                 [get_ports {isp_valid isp_data* isp_sof isp_eol}]

set_input_transition 0.10 [all_inputs]
set_load             0.01 [all_outputs]
