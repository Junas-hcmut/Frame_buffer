# Tổng hợp U02 (bản thu gọn ĐA2)

Thư mục này chứa mọi thứ cần để tổng hợp `u02_top` bằng **Cadence Genus** trên
thư viện gpdk045 (hoặc thư viện 45 nm của bộ đào tạo Cadence). Nó cũng có một
bước kiểm tra nhanh bằng công cụ mã nguồn mở để chạy trước ở nhà.

```
syn/
  constraints/u02_top.sdc     ràng buộc: 2 clock, I/O, CDC, reset
  scripts/genus_u02.tcl       kịch bản Genus (Common UI)
  scripts/run_genus.sh        chạy 1 hoặc nhiều chu kỳ clock (dò Fmax)
  yosys/run_precheck.sh       kiểm tra nhanh bằng sv2v + Yosys (không cần Cadence)
sim/saif_u02.do               xuất SAIF từ ModelSim/Questa để tính công suất
```

## 1. Chạy trên server có Genus

```bash
# 1. nạp môi trường Cadence của trường (lệnh cụ thể do phòng lab cung cấp)
source /path/to/cadence_env.sh

# 2. tìm tệp thư viện góc chậm (slow) của gpdk045
find / -name "slow*.lib" 2>/dev/null | grep -i -E "gsclib045|45nm" | head

# 3. tổng hợp ở 150 MHz
cd <repo>/syn/scripts
./run_genus.sh -l /đường/dẫn/slow_vdd1v0_basicCells.lib
```

Kết quả nằm ở `syn/out/<tên lib>_6.667ns/`:

| Tệp | Nội dung |
| --- | --- |
| `genus.log` | Log đầy đủ: lỗi đọc RTL, cảnh báo latch, thông tin ánh xạ |
| `reports/check_design.rpt` | Cổng không nối, net không có driver, khối không được phân giải |
| `reports/timing.rpt` | 20 đường xấu nhất; dòng `Timing slack` của đường đầu tiên là WNS |
| `reports/timing_C2C.rpt` ... | Đường theo loại: thanh ghi→thanh ghi, vào→thanh ghi, thanh ghi→ra, vào→ra |
| `reports/area.rpt`, `area_hier.rpt` | Diện tích cell toàn khối và theo từng module con |
| `reports/power.rpt`, `power_hier.rpt` | Công suất leakage / internal / switching |
| `reports/qor.rpt` | Tóm tắt: số cell, diện tích, WNS/TNS, số vi phạm |
| `u02_top_netlist.v`, `u02_top.sdf`, `u02_top_out.sdc` | Netlist cổng, trễ cho mô phỏng sau tổng hợp, SDC sau tổng hợp |

Tham số khác của `run_genus.sh`:

| Tham số | Ý nghĩa |
| --- | --- |
| `-p "6.667 5.0 4.0"` | Chạy lần lượt nhiều chu kỳ (ns) để dò Fmax |
| `-s ../../sim/u02_top.saif` | Tính công suất theo hoạt động mô phỏng thay vì hệ số mặc định |
| `-e high` | Effort cao hơn (chậm hơn, thường tốt hơn về timing) |
| `-g` | Cho Genus chèn clock gating (so sánh công suất có / không) |

## 2. Ràng buộc đã đặt (u02_top.sdc)

| Mục | Giá trị | Lý do |
| --- | --- | --- |
| `clk` | 6,667 ns (150 MHz) | clk_sys chung của U01, U02, AXI, APB |
| `clk_isp` | 39,722 ns (25,175 MHz) | Clock điểm ảnh VGA 640×480 |
| Quan hệ 2 clock | `set_clock_groups -asynchronous` | Chỉ gặp nhau ở async_fifo (con trỏ Gray, đồng bộ 2 tầng) và rst_sync |
| Uncertainty | setup 0,2 ns (clk), 0,3 ns (clk_isp); hold 0,05 ns | Dư cho jitter và skew trước CTS |
| I/O delay | 30 % chu kỳ cho mỗi cổng | Giả định logic bên ngoài dùng 30 % |
| `rst_n` | `set_false_path` | Reset bất đồng bộ; cây reset dựng ở P&R |
| Môi trường | transition vào 0,1 ns, tải ra 0,01 pF | Giá trị điển hình khi chưa biết khối kề |

Khai báo `-asynchronous` bỏ kiểm timing giữa hai miền. Điều đó đúng về chức năng
vì giao thức con trỏ Gray đảm bảo an toàn, nhưng độ lệch giữa các bit con trỏ
không được kiểm. Bước ký nhận đầy đủ cần công cụ CDC (Conformal CDC, Spyglass)
hoặc ràng buộc `set_max_delay` cho các bit Gray; ở ĐA2 nên ghi rõ đây là giới hạn.

## 3. Lấy số liệu cho báo cáo

| Chỉ tiêu | Lấy ở đâu | Ghi chú |
| --- | --- | --- |
| WNS / TNS ở 150 MHz | `qor.rpt` hoặc dòng slack đầu tiên của `timing.rpt` | Slack ≥ 0 là đạt |
| Fmax | Chạy `-p "6.667 5.0 4.5 4.0 3.5"`; chu kỳ nhỏ nhất còn slack ≥ 0 | Ước lượng nhanh: Fmax ≈ 1 / (T − WNS) từ một lần chạy |
| Đường dài nhất | Start-point / End-point của đường đầu trong `timing.rpt` | Dự đoán: từ bộ đệm R (`u_rd/u_data`) qua mạng nén của `axis_crop` |
| Diện tích tổng | Dòng tổng của `area.rpt` (cell area, µm²) | Chưa tính hệ số sử dụng khi đặt cell (thường chia 0,7) |
| Diện tích theo khối | `area_hier.rpt` | So với bảng ước lượng ở mục 5 |
| Công suất | `power.rpt`: leakage, internal, switching, total | Ghi rõ có dùng SAIF hay hoạt động mặc định |
| Số flip-flop | `gates.rpt` (nhóm sequential) | Khoảng 13.500 (phần lớn là FIFO) |

Gửi lại cả thư mục `syn/out/<tag>/reports/` và `genus.log` để điền vào Chương 6.

## 4. Công suất theo mô phỏng (SAIF)

```bash
cd <repo>/sim
vsim -c -do saif_u02.do          # ghi sim/u02_top.saif (instance tb_u02_top/dut)
cd ../syn/scripts
./run_genus.sh -l <lib> -s ../../sim/u02_top.saif
```

Kịch bản dùng `tb_u02_top` với 2 khung VGA, camera ghi liên tục và phần mềm đẩy ROI
dồn dập, nên số công suất là **cận trên**. Đây là công suất của logic U02, không
gồm DDR (đề yêu cầu không suy công suất DDR từ RTL).

## 5. Ước lượng sơ bộ trước khi có Genus

Chạy `yosys/run_precheck.sh <lib>` (sv2v + Yosys, ánh xạ vào thư viện mã nguồn mở
Nangate 45 nm, góc typical) cho kết quả sau trên nhánh `lite` ngày 29/11/2026.
Số này chỉ để biết thứ tự độ lớn và kiểm tra RTL tổng hợp sạch; **không dùng làm
số chính thức trong báo cáo**.

- Không có latch, không có net nhiều nguồn, không có vòng tổ hợp (`check -assert`: 0 vấn đề).
- Tổng ≈ 111.400 µm² cell (≈ 0,11 mm²), 13.541 flip-flop, 56 % diện tích là phần tử tuần tự.
- Đường tổ hợp dài nhất (theo số cổng logic, chưa phải thời gian): `u_rd.u_data` (con trỏ đọc bộ đệm R) → mux đọc 64 ô → mạng nén của `axis_crop` → `pad_rem`, 68 cổng 2 đầu vào. Trùng với dự đoán ở Mục 6.3.1 của báo cáo.

| Khối (gồm FIFO bên trong) | Flip-flop | Diện tích (µm²) | Tỉ lệ |
| --- | ---: | ---: | ---: |
| isp_ingress (data FIFO 64×64, async FIFO 16×27, cmd FIFO 8×35) | 5.000 | 39.346 | 35,3 % |
| axi_master_rd (bộ đệm R 64×73, meta FIFO) | 4.841 | 37.865 | 34,0 % |
| roi_desc_queue (16×58) | 938 | 7.286 | 6,5 % |
| hàng completion (sync_fifo 16×54) | 874 | 6.802 | 6,1 % |
| axis_crop (+ skid_buffer) | 320 | 5.831 | 5,2 % |
| FIFO row_info (8×91) | 744 | 5.665 | 5,1 % |
| row_cmd_gen | 237 | 2.967 | 2,7 % |
| regfile | 242 | 2.264 | 2,0 % |
| page_splitter | 134 | 1.145 | 1,0 % |
| frame_buf_mgr | 102 | 911 | 0,8 % |
| u02_scheduler | 39 | 743 | 0,7 % |
| axi_master_wr (+ meta FIFO) | 68 | 561 | 0,5 % |
| rst_sync | 2 | 11 | 0,0 % |
| **Tổng** | **13.541** | **111.400** | 100 % |

Các bộ đệm chiếm khoảng 85 % diện tích; phần điều khiển (scheduler, frame_buf_mgr,
regfile) chưa tới 4 %. gpdk045 không có memory compiler, nên mọi FIFO thành
flip-flop + mux. Muốn giảm diện tích thì thu nhỏ hai bộ đệm 64 ô trước tiên.

## 6. Lỗi hay gặp

| Triệu chứng | Cách xử lý |
| --- | --- |
| `LOI: không tìm thấy thư viện` | Truyền `-l <đường dẫn .lib>`; tìm bằng lệnh `find` ở mục 1 |
| `read_hdl` báo lỗi ở `import u02_pkg::*;` trong header module | Một số bản Genus cũ không nhận import ở header; thử bản Genus mới hơn, hoặc gửi log để chuyển import vào thân module |
| Cảnh báo cổng ra hằng (`pready`) | Bình thường: APB của U02 không chèn chu kỳ chờ |
| Cảnh báo sequential bị xóa (`*_unused`, `ps_first`, ...) | Bình thường: tín hiệu chỉ để quan sát, Genus tối ưu bỏ |
| `report_timing -group` lỗi | Bản Genus khác tên tùy chọn; `timing.rpt` vẫn đủ dùng |
| Slack âm ở 150 MHz | Xem đường đầu trong `timing.rpt`; nếu ở `axis_crop` thì tách mạng nén thành một tầng thanh ghi (thêm 1 chu kỳ trễ, không đổi thông lượng) |
