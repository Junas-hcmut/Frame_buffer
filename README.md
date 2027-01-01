# U02: Frame Buffer and 2D DMA (Camera to NPU)

SystemVerilog IP that stores 640×480 RGB888 camera frames in DDR over AXI4, then crops regions of
interest (ROIs) and streams them to an NPU. 150 MHz on GPDK045 (slow corner, pre-layout).
Design Project 2 at HCMC University of Technology (HCMUT), team of 2.

![Input frame and the ROIs received by the NPU model](docs/img/demo.png)

*Simulation output: input frame and the seven ROIs received by the NPU model.*

```mermaid
flowchart LR
    CAM["Camera<br/>25 MHz"] --> ING["isp_ingress"] --> AWR["axi_master_wr"] -->|AXI4| DDR[("DDR<br/>2 buffers")]
    DDR -->|AXI4| ARD["axi_master_rd"] --> CROP["axis_crop"] -->|AXI4-Stream| NPU
    CPU <-->|APB| REG["regfile"] --> Q["roi_desc_queue"] --> SCH["u02_scheduler"]
    SCH --> GEN["row_cmd_gen"] --> SPL["page_splitter"] --> ARD
    FBM["frame_buf_mgr"] <--> AWR
    FBM <--> SCH
```

- **Ping-pong buffers:** a frame is readable only after the write response of its last burst, so an ROI never mixes two frames.
- **Camera cannot wait:** if DDR stalls too long, the frame is dropped and the last good frame stays valid.
- **ROI:** 16..128 pixels per side, decimation 1/2/4, may lie partly outside the frame (padding is generated on chip).
- **AXI:** aligned bursts of at most 16 beats, never across 4 KB. ROIs start only when the NPU has a free buffer.

## Results

Nine testbenches run on Verilator 5.020 and Cadence Xcelium 24.09. Eight are self-checking and pass; `tb_lat` only measures latency.

| Cadence Genus 21.1, 150 MHz | No clock gating | Clock gating |
|---|---:|---:|
| Cell area | 129,685 µm² | 105,031 µm² |
| Power, simulated activity | 4.16 mW | 0.52 mW |

Register-to-register timing also closes at 200 MHz (no clock gating, 130,682 µm²).

| ROI (DDR latency 30 cycles) | Cycles | Time at 150 MHz |
|---|---:|---:|
| 128×128, decimation 1 | 6,692 | 44.6 µs |
| 128×128, decimation 2 | 12,836 | 85.6 µs |
| 64×64, decimation 1 | 1,828 | 12.2 µs |

**Limits:** pre-layout results only. Conformal LEC still reports non-equivalent points, under investigation.
Clock-domain crossing was checked by simulation only.

## Run

```bash
cd sim && ./run_all_verilator.sh                 # Verilator 5
cd sim && vsim -c -do run_all.do                 # ModelSim / Questa

cd syn/scripts && ./run_genus.sh -l slow.lib -p "6.667 5.0"      # Genus
cd sim && ./activity_xrun.sh                                     # switching activity (Xcelium)
cd syn/scripts && ./run_genus.sh -l slow.lib -s ../../sim/u02_top.tcf -g
cd syn/lec && ./run_lec.sh slow.lib ../out/6.667ns               # Conformal
```

`rtl/` design (top `u02_top`, order in `sim/rtl.f`) · `tb/` testbenches · `sim/` and `syn/` scripts · [docs/u02_registers.md](docs/u02_registers.md) register map

## Team

- **Ngo Tran Duong Nam:** write path and control (`isp_ingress`, `axi_master_wr`, `async_fifo`, `rst_sync`, `frame_buf_mgr`, `regfile`, `roi_desc_queue`, `u02_scheduler`)
- **Mai Tran Thien An:** read path and system verification (`row_cmd_gen`, `page_splitter`, `axi_master_rd`, `axis_crop`, `skid_buffer`, `tb_u02_top`, `tb_lat`)
