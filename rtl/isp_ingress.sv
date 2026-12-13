`timescale 1ns / 1ps

/*
 * =====================================================================
 * isp_ingress - camera input: pixels -> CDC -> 64-bit words -> bursts
 * ---------------------------------------------------------------------
 * Receives the RGB888 pixel stream from the ISP (clk_isp domain), moves
 * it to clk_sys through an async FIFO, packs it into 64-bit words and
 * creates one DDR write burst command per 16 words.
 *
 * ISP protocol (no backpressure: the camera cannot be stalled):
 *   isp_valid : one pixel per cycle when 1
 *   isp_data  : [7:0] R, [15:8] G, [23:16] B  (R lands in the lowest byte in DDR)
 *   isp_sof   : first pixel of a frame
 *   isp_eol   : last pixel of each line
 *
 * Error handling:
 *   - Async FIFO full on the ISP side: drop pixels until the next SOF and
 *     flag an error together with that SOF.
 *   - The sys side checks 640 pixels per line and 480 lines per frame. A
 *     wrong count or an early SOF aborts the frame: the unfinished burst
 *     is padded with zeros, a WR_ABORT command is sent, and pixels are
 *     dropped until the next SOF.
 *   - No buffer available at SOF: the whole frame is dropped
 *     (cnt_denied in frame_buf_mgr).
 * =====================================================================
 */
module isp_ingress
    import u02_pkg::*;
#(
    parameter int AFIFO_AW    = 4,     /* async FIFO: 16 pixels */
    parameter int WFIFO_DEPTH = 64,    /* data FIFO: 64 words = 4 bursts */
    parameter int CFIFO_DEPTH = 8      /* command FIFO */
)(
    /* ---- clk_isp domain ---- */
    input  logic        clk_isp,
    input  logic        rst_isp_n,
    input  logic        isp_valid,
    input  logic [23:0] isp_data,
    input  logic        isp_sof,
    input  logic        isp_eol,

    /* ---- clk_sys domain ---- */
    input  logic        clk,
    input  logic        rst_n,
    input  logic        cfg_cap_enable,   /* CTRL.cap_enable */

    /* frame_buf_mgr */
    output logic        alloc_req,
    input  logic        alloc_ok,
    input  fb_idx_t     alloc_idx,

    /* to axi_master_wr (FWFT) */
    output logic        wd_valid,
    input  logic        wd_ready,
    output logic [63:0] wd_data,
    output logic        wc_valid,
    input  logic        wc_ready,
    output u02_wr_cmd_t wc_cmd,

    /* statistics pulses (clk_sys domain) */
    output logic        isp_ovf_evt,      /* pixels were dropped on the ISP side (FIFO full) */
    output logic        frame_err_evt     /* a frame was aborted (wrong pixel / line count) */
);

    /* =================================================================
     * 1. clk_isp domain: push into the async FIFO, drop pixels when full
     * ================================================================= */
    logic        af_wfull, dropping;
    logic        af_winc;
    logic [26:0] af_wdata;

    assign af_winc  = isp_valid && !af_wfull && (!dropping || isp_sof);
    assign af_wdata = {dropping && isp_sof, isp_sof, isp_eol, isp_data};   /* {err, sof, eol, pix} */

    /* once the FIFO overflows, drop everything until the next SOF */
    always_ff @(posedge clk_isp or negedge rst_isp_n) begin
        if (!rst_isp_n) begin
            dropping <= 1'b0;
        end else if (isp_valid) begin
            if (af_wfull)                    dropping <= 1'b1;
            else if (dropping && isp_sof)    dropping <= 1'b0;
        end
    end

    logic        af_rempty, af_rinc;
    logic [26:0] af_rdata;

    async_fifo #(.DW(27), .AW(AFIFO_AW)) u_afifo (
        .wclk(clk_isp), .wrst_n(rst_isp_n), .winc(af_winc), .wdata(af_wdata), .wfull(af_wfull),
        .rclk(clk),     .rrst_n(rst_n),     .rinc(af_rinc), .rdata(af_rdata), .rempty(af_rempty)
    );

    wire        it_err = af_rdata[26];
    wire        it_sof = af_rdata[25];
    wire        it_eol = af_rdata[24];
    wire [23:0] it_pix = af_rdata[23:0];

    /* =================================================================
     * 2. clk_sys domain
     * ================================================================= */
    /* data and command FIFOs towards axi_master_wr */
    logic        wf_push, wf_full, wf_empty;
    logic [63:0] wf_din;
    logic        cf_push, cf_full, cf_empty;
    u02_wr_cmd_t cf_din;

    sync_fifo #(.DW(64), .DEPTH(WFIFO_DEPTH)) u_wfifo (
        .clk(clk), .rst_n(rst_n), .wr_en(wf_push), .wr_data(wf_din), .full(wf_full),
        .rd_en(wd_ready), .rd_data(wd_data), .empty(wf_empty), .count()
    );
    sync_fifo #(.DW($bits(u02_wr_cmd_t)), .DEPTH(CFIFO_DEPTH)) u_cfifo (
        .clk(clk), .rst_n(rst_n), .wr_en(cf_push), .wr_data(cf_din), .full(cf_full),
        .rd_en(wc_ready), .rd_data(wc_cmd), .empty(cf_empty), .count()
    );
    assign wd_valid = !wf_empty;
    assign wc_valid = !cf_empty;

    typedef enum logic [1:0] { S_WAIT_SOF, S_ACTIVE, S_ABORT, S_ABORT_CMD } st_t;
    st_t st;

    logic [79:0] acc;          /* byte packer (up to 10 bytes) */
    logic [3:0]  acc_cnt;      /* bytes currently in acc */
    logic [9:0]  x;            /* 0..639 */
    logic [8:0]  y;            /* 0..479 */
    logic        expect_sof;   /* the next pixel is the SOF of the frame just allocated */
    logic [31:0] base;
    fb_idx_t     buf_idx;
    logic [3:0]  wib;          /* words already in the current burst */
    logic [12:0] burst_idx;    /* 0..FRAME_BURSTS-1 */

    /* ---- push 64-bit words and create burst commands ---- */
    wire last_word_of_burst = (wib == 4'd15);
    wire can_push_word      = !wf_full && (!last_word_of_burst || !cf_full);
    wire push_word_req      = (st == S_ABORT) ? (wib != 4'd0) : (acc_cnt >= 4'd8);
    wire push_word          = push_word_req && can_push_word;

    /* ---- take pixels ---- */
    wire can_add    = (acc_cnt < 4'd8) || push_word;
    wire pix_avail  = !af_rempty;
    wire premature  = it_sof && !expect_sof;                       /* SOF before the frame is complete */
    wire bad_line   = (it_eol && x != 10'd639) || (!it_eol && x == 10'd639);
    wire frame_end  = it_eol && (x == 10'd639) && (y == 9'd479);

    logic add_pix, go_abort;

    always_comb begin
        af_rinc   = 1'b0;
        add_pix   = 1'b0;
        go_abort  = 1'b0;
        alloc_req = 1'b0;
        case (st)
            S_WAIT_SOF: begin
                if (pix_avail) begin
                    if (it_sof && cfg_cap_enable && acc_cnt == 4'd0 && wib == 4'd0) begin
                        alloc_req = 1'b1;               /* ask for a buffer; the SOF pixel is used in S_ACTIVE */
                        if (!alloc_ok) af_rinc = 1'b1;  /* no buffer: drop this frame */
                    end else if (!it_sof || !cfg_cap_enable) begin
                        af_rinc = 1'b1;                 /* drop pixels outside a frame */
                    end
                end
            end
            S_ACTIVE: begin
                if (pix_avail && can_add) begin
                    if (premature) begin
                        go_abort = 1'b1;                /* keep the SOF pixel for the next frame */
                    end else if (bad_line) begin
                        af_rinc  = 1'b1;                /* drop the bad pixel */
                        go_abort = 1'b1;
                    end else begin
                        af_rinc  = 1'b1;
                        add_pix  = 1'b1;
                    end
                end
            end
            default: ;
        endcase
    end

    /* word data and commands */
    always_comb begin
        wf_push = push_word;
        wf_din  = (st == S_ABORT) ? 64'h0 : acc[63:0];   /* zero padding while aborting */
        cf_push = 1'b0;
        cf_din  = '0;
        if (push_word && last_word_of_burst) begin
            cf_push        = 1'b1;
            cf_din.addr    = base + 32'({burst_idx, 7'b0});   /* base + burst_idx * 128 */
            cf_din.buf_idx = buf_idx;
            cf_din.kind    = (burst_idx == 13'(FRAME_BURSTS - 1) && st != S_ABORT) ? WR_DATA_LAST : WR_DATA;
        end else if (st == S_ABORT_CMD && !cf_full) begin
            cf_push        = 1'b1;
            cf_din.addr    = base;
            cf_din.buf_idx = buf_idx;
            cf_din.kind    = WR_ABORT;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st            <= S_WAIT_SOF;
            acc           <= '0;
            acc_cnt       <= '0;
            x             <= '0;
            y             <= '0;
            expect_sof    <= 1'b0;
            base          <= '0;
            buf_idx       <= '0;
            wib           <= '0;
            burst_idx     <= '0;
            isp_ovf_evt   <= 1'b0;
            frame_err_evt <= 1'b0;
        end else begin
            isp_ovf_evt   <= af_rinc && it_err && it_sof;
            frame_err_evt <= go_abort;

            /* ---- byte packer: 3-byte pixels in, 8-byte words out ---- */
            begin : packer
                logic [79:0] a;
                logic [3:0]  c;
                a = acc;
                c = acc_cnt;
                if (push_word && st != S_ABORT) begin
                    a = a >> 64;
                    c = c - 4'd8;
                end
                if (add_pix) begin
                    a = a | (80'(it_pix) << (c * 8));
                    c = c + 4'd3;
                end
                if (go_abort) begin
                    a = '0;
                    c = '0;
                end
                acc     <= a;
                acc_cnt <= c;
            end

            /* ---- word / burst counters ---- */
            if (push_word) begin
                wib <= wib + 1'b1;
                if (last_word_of_burst)
                    burst_idx <= burst_idx + 1'b1;
            end

            /* ---- FSM ---- */
            case (st)
                S_WAIT_SOF: begin
                    if (alloc_req && alloc_ok) begin
                        st         <= S_ACTIVE;
                        base       <= fb_base(alloc_idx);
                        buf_idx    <= alloc_idx;
                        burst_idx  <= '0;
                        x          <= '0;
                        y          <= '0;
                        expect_sof <= 1'b1;
                    end
                end
                S_ACTIVE: begin
                    if (go_abort) begin
                        st <= S_ABORT;
                    end else if (add_pix) begin
                        expect_sof <= 1'b0;
                        if (it_eol) begin
                            x <= '0;
                            y <= y + 1'b1;
                        end else begin
                            x <= x + 1'b1;
                        end
                        if (frame_end) st <= S_WAIT_SOF;   /* the last word is pushed out in S_WAIT_SOF */
                    end
                end
                S_ABORT: begin
                    /* pad with zeros until the unfinished burst is complete */
                    if (wib == 4'd0 || (push_word && last_word_of_burst))
                        st <= S_ABORT_CMD;
                end
                S_ABORT_CMD: begin
                    if (!cf_full) st <= S_WAIT_SOF;
                end
                default: st <= S_WAIT_SOF;
            endcase
        end
    end

endmodule
