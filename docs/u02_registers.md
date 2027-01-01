# U02 register map

APB slave, 32-bit data, 4 KB window, no wait states. An address outside the map returns `PSLVERR`.

| Address | Name | Access | Bits |
|---|---|---|---|
| 0x000 | CTRL | RW | [0] enable ROI processing, [1] enable frame capture |
| 0x004 | STATUS | RO / W1C | [0] busy, [1] done*, [2] queue full, [3] queue empty, [4] overflow*, [5] invalid ROI*, [6] stale ROI*, [7] completion valid, [12:8] queue count, [20:16] completion count (* write 1 to clear) |
| 0x008 | IRQ_EN | RW | [1] done, [4] overflow, [5] invalid, [6] stale, [7] completion valid |
| 0x00C | PAD_VAL | RW | [7:0] padding byte |
| 0x010 | CAP | RO | [7:0] min ROI 16, [15:8] max ROI 128, [23:16] queue depth 16, [31:24] version |
| 0x014 | IBUF_N | RW | [3:0] number of NPU input buffers (initial credits) |
| 0x020 | ROI_POS | RW | [11:0] x, [27:16] y (signed) |
| 0x024 | ROI_DIM | RW | [7:0] W, [23:16] H (16..128) |
| 0x028 | ROI_ID | RW | [7:0] roi_id, [15:8] frame_id, [17:16] dec_log2 (0, 1, 2) |
| 0x034 | ROI_PUSH | WO | Write 1: check and queue the ROI |
| 0x040 | CPL_ID | RO | [7:0] roi_id, [15:8] frame_id, [17:16] status (0 OK, 1 bus error), [31] valid |
| 0x05C | CPL_BYTES_DDR | RO | [19:0] bytes read on AXI |
| 0x060 | CPL_BYTES_STREAM | RO | [15:0] W × H × 3 |
| 0x064 | CPL_POP | WO | Write 1: remove the first completion |
| 0x070 | FRAME_STAT | RO | [7:0] newest frame_id, [8] valid |
| 0x074 | FRAME_CNT0 | RO | [15:0] committed, [31:16] aborted |
| 0x078 | FRAME_CNT1 | RO | [15:0] recycled, [31:16] denied |
| 0x07C | ERR_CNT | RO | [15:0] camera overflow, [31:16] frame errors |
| 0x080 | BUS_ERR_CNT | RO | [15:0] bad AXI responses |
| 0x084 | DROP_CNT | RO | [15:0] stale ROIs, [31:16] invalid ROIs |
| 0x088 | DROP_LAST | RO | Last dropped ROI: [7:0] roi_id, [15:8] frame_id, [16] reason (0 stale, 1 invalid), [31] valid |

## Software flow

```
init:  PAD_VAL, IBUF_N, IRQ_EN, then CTRL = 3
loop:  new frame in FRAME_STAT?  write ROI_POS, ROI_DIM, ROI_ID, then ROI_PUSH = 1
       while CPL_ID.valid:       read CPL_*, then CPL_POP = 1
```
