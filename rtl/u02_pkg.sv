`timescale 1ns / 1ps

/*
 * =====================================================================
 * u02_pkg - shared parameters, types and helper functions of U02
 * ---------------------------------------------------------------------
 * Version : DA2 trimmed design (branch lite, 25/11/2026)
 * Used by : every U02 module (import u02_pkg::*;)
 *
 * What changed in the trimmed design:
 *   - 2 frame buffers (ping-pong), so a buffer index is 1 bit (fb_idx_t).
 *   - No timestamp / deadline: the ROI descriptor is 58 bits and the
 *     completion is 54 bits.
 *   - A completion exists only for a ROI that was dispatched: status is
 *     CPL_OK or CPL_BUS_ERR. STALE and INVALID ROIs are counted in the
 *     regfile (DROP_CNT / DROP_LAST) and never enter the completion FIFO.
 * =====================================================================
 */
package u02_pkg;

    /* -------------------------------------------------------------
     * 1. Clocks and frame format
     * ------------------------------------------------------------- */
    /* Frequencies are kept as int (kHz) so synthesis tools do not warn
     * about the real type. */
    localparam int CLK_SYS_FREQ_KHZ  = 150_000;   /* clk_sys, shared by U01, U02, AXI and APB */
    localparam int CLK_ISP_FREQ_KHZ  = 25_175;    /* clk_isp, VGA 640x480 camera pixel clock */

    localparam int FRAME_WIDTH       = 640;
    localparam int FRAME_HEIGHT      = 480;
    localparam int PIXEL_BYTES       = 3;         /* RGB888: 3 bytes per pixel */
    localparam int FRAME_STRIDE_B    = 1920;      /* 640 px * 3 B = 1920 B per row (= 15 bursts of 128 B) */
    localparam int FRAME_SIZE_B      = 921600;    /* 1920 B * 480 rows = 921,600 B per frame */

    /* Base addresses of the 2 frame buffers (ping-pong) in DDR, 1 MB apart */
    localparam int          NUM_FB        = 2;
    localparam int          FB_IDX_W      = 1;
    typedef logic [FB_IDX_W-1:0] fb_idx_t;
    localparam logic [31:0] FB0_BASE_ADDR = 32'h8000_0000;
    localparam logic [31:0] FB1_BASE_ADDR = 32'h8010_0000;

    /* State of each frame buffer (owned by frame_buf_mgr) */
    typedef enum logic [1:0] {
        FB_FREE    = 2'd0,   /* empty, can be allocated to the camera */
        FB_WRITING = 2'd1,   /* the camera frame is being written */
        FB_READY   = 2'd2,   /* complete: entered only after the frame's last BRESP */
        FB_READING = 2'd3    /* a ROI is being read from this buffer */
    } fb_state_t;

    /* ROI size limits (checked at ROI_PUSH) */
    localparam int ROI_MIN_DIM       = 16;
    localparam int ROI_MAX_DIM       = 128;
    localparam int MAX_ROI_BYTES     = 49152;     /* 128 * 128 * 3 B: sets the size of one U01 input buffer */

    /* Depth of the ROI descriptor queue and of the completion FIFO */
    localparam int ROI_QUEUE_DEPTH   = 16;

    /* Padding value and header magic byte */
    localparam logic [7:0] PAD_VAL_DEFAULT = 8'h00; /* black = 0x00 (equals -128 after quantization) */
    localparam logic [7:0] HEADER_MAGIC    = 8'hA5; /* lets U01 check that a packet starts correctly */
    localparam int         IBUF_N_DEFAULT  = 1;     /* default number of U01 input buffers (credits) */

    /* Bus widths and AXI limits */
    localparam int AXI_ADDR_WIDTH    = 32;
    localparam int AXI_DATA_WIDTH    = 64;
    localparam int AXI_ID_WIDTH      = 1;         /* one ID only -> responses come back in order */
    localparam int MAX_BURST_BEATS   = 16;        /* 16 beats x 8 B = 128 B */
    localparam int MAX_OUTSTANDING   = 4;         /* per channel (read and write) */
    localparam int AXI_PAGE_BYTES    = 4096;      /* a burst must not cross a 4 KB boundary */
    localparam int AXIS_DATA_WIDTH   = 64;
    localparam int AXIS_KEEP_WIDTH   = 8;

    /* Write path: a frame is written as full 16-beat bursts aligned to 128 B */
    localparam int BURST_BYTES       = MAX_BURST_BEATS * AXI_DATA_WIDTH / 8;   /* 128 */
    localparam int FRAME_BURSTS      = FRAME_SIZE_B / BURST_BYTES;             /* 7200 (fits in 13 bits) */

    /* -------------------------------------------------------------
     * 2. 64-bit header beat (U02 -> U01, first beat of every ROI)
     * -------------------------------------------------------------
     * Layout:
     *   [15:0]  W         output width  (16..128)
     *   [31:16] H         output height (16..128)
     *   [39:32] roi_id    (8 bits)
     *   [47:40] frame_id  (8 bits)
     *   [48]    has_pad   1 = part of the ROI lies outside the frame
     *   [50:49] dec_log2  0 -> dec = 1, 1 -> dec = 2, 2 -> dec = 4
     *   [55:51] reserved  (5'b0)
     *   [63:56] 0xA5      magic byte
     */
    typedef struct packed {
        logic [7:0]  magic;      /* [63:56] */
        logic [4:0]  reserved;   /* [55:51] */
        logic [1:0]  dec_log2;   /* [50:49] */
        logic        has_pad;    /* [48]    */
        logic [7:0]  frame_id;   /* [47:40] */
        logic [7:0]  roi_id;     /* [39:32] */
        logic [15:0] h;          /* [31:16] */
        logic [15:0] w;          /* [15:0]  */
    } u02_header_t;

    /* -------------------------------------------------------------
     * 3. ROI descriptor (stored in roi_desc_queue) - 58 bits
     * -------------------------------------------------------------
     * There is no base address in the descriptor: frame_buf_mgr turns
     * frame_id into a buffer at dispatch time. If that frame's buffer
     * has been recycled, the ROI is dropped as STALE (counted in the
     * regfile).
     */
    typedef struct packed {
        logic signed [11:0]  roi_x;      /* signed: the ROI may start outside the frame */
        logic signed [11:0]  roi_y;
        logic [7:0]          roi_w;      /* output width  (16..128) */
        logic [7:0]          roi_h;      /* output height (16..128) */
        logic [1:0]          dec_log2;   /* 0..2; 3 = invalid */
        logic [7:0]          roi_id;
        logic [7:0]          frame_id;
    } u02_roi_desc_t;

    /* -------------------------------------------------------------
     * 4. Completion record (completion FIFO) - 54 bits
     * -------------------------------------------------------------
     * Only a ROI that was dispatched gets a completion. */
    typedef enum logic [1:0] {
        CPL_OK      = 2'd0,
        CPL_BUS_ERR = 2'd1     /* an RRESP error (SLVERR / DECERR) while reading the ROI */
    } cpl_status_t;

    typedef struct packed {
        logic [7:0]          roi_id;
        logic [7:0]          frame_id;
        cpl_status_t         status;
        logic [19:0]         bytes_ddr;    /* bytes really read on AXI (= beats * 8, at most 184,320) */
        logic [15:0]         bytes_stream; /* payload bytes sent to U01 (W*H*3, at most 49,152) */
    } u02_roi_cpl_t;

    /* -------------------------------------------------------------
     * 5. Row information (row_cmd_gen -> row_info FIFO -> axis_crop) - 91 bits
     * -------------------------------------------------------------
     * Each output row = lead_pad pad pixels + n_valid pixels read from DDR
     *                 + trail_pad pad pixels;  lead + n_valid + trail = W.
     * A row outside the frame: lead_pad = W, n_valid = trail_pad = 0.
     * hdr is meaningful only on the first row (axis_crop sends the header
     * beat before the first row).
     */
    typedef struct packed {
        u02_header_t  hdr;        /* header beat of the ROI */
        logic         first;      /* first output row of the ROI */
        logic         last;       /* last output row (its last beat carries TLAST) */
        logic [1:0]   dec_log2;   /* column step: keep 1 pixel every 2^dec_log2 */
        logic [7:0]   lead_pad;   /* 0..128 */
        logic [7:0]   n_valid;    /* 0..128 */
        logic [7:0]   trail_pad;  /* 0..128 */
    } u02_row_info_t;

    /* -------------------------------------------------------------
     * 6. Write command (isp_ingress -> axi_master_wr)
     * -------------------------------------------------------------
     * Every WR_DATA / WR_DATA_LAST command comes with exactly 16 64-bit
     * words in the data FIFO. WR_ABORT carries no data: it cancels the
     * frame in buf_idx (abort_evt is raised after the bursts sent before
     * it have all received their BRESP).
     */
    typedef enum logic [1:0] {
        WR_DATA      = 2'd0,   /* normal burst */
        WR_DATA_LAST = 2'd1,   /* last burst of a frame: its BRESP -> commit_evt */
        WR_ABORT     = 2'd2    /* cancel the frame */
    } wr_kind_t;

    typedef struct packed {
        logic [31:0] addr;       /* burst address (128 B aligned) */
        fb_idx_t     buf_idx;    /* target frame buffer (0..NUM_FB-1) */
        wr_kind_t    kind;
    } u02_wr_cmd_t;

    /* verilator lint_off UNUSEDSIGNAL */
    /* -------------------------------------------------------------
     * 7. Helper functions
     * ------------------------------------------------------------- */
    /* Descriptor check at ROI_PUSH. A failing ROI is not queued:
     * err_invalid is set and DROP_CNT[31:16] counts it. */
    function automatic logic roi_desc_valid(input u02_roi_desc_t d);
        return (d.roi_w >= 8'(ROI_MIN_DIM)) && (d.roi_w <= 8'(ROI_MAX_DIM)) &&
               (d.roi_h >= 8'(ROI_MIN_DIM)) && (d.roi_h <= 8'(ROI_MAX_DIM)) &&
               (d.dec_log2 != 2'd3);
    endfunction

    /* Build the header beat from a descriptor */
    function automatic u02_header_t make_header(input u02_roi_desc_t d, input logic has_pad);
        u02_header_t h;
        h          = '0;
        h.magic    = HEADER_MAGIC;
        h.dec_log2 = d.dec_log2;
        h.has_pad  = has_pad;
        h.frame_id = d.frame_id;
        h.roi_id   = d.roi_id;
        h.h        = {8'd0, d.roi_h};
        h.w        = {8'd0, d.roi_w};
        return h;
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */

    /* Base address of frame buffer idx (0..NUM_FB-1). A function is used
     * instead of a localparam array so the code works in Icarus, Verilator
     * and synthesis tools alike. */
    function automatic logic [31:0] fb_base(input fb_idx_t idx);
        return idx[0] ? FB1_BASE_ADDR : FB0_BASE_ADDR;
    endfunction

endpackage
