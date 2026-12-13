`timescale 1ns / 1ps

/*
 * =====================================================================
 * u02_scheduler - serves ROIs in FIFO order, one ROI at a time
 * ---------------------------------------------------------------------
 * For the ROI at the head of the queue (when cfg_enable = 1):
 *   1. its frame_id is no longer READY / READING -> drop it (STALE),
 *      pulse stale_evt (the regfile counts it in DROP_CNT / DROP_LAST);
 *   2. completion FIFO full, or no U01 credit     -> wait;
 *   3. otherwise dispatch: acquire the frame buffer (READY -> READING),
 *      start row_cmd_gen, use one U01 credit.
 * The ROI ends when axis_crop reports that U01 accepted the TLAST beat
 * (roi_done): one completion is written (OK or BUS_ERR) and the frame
 * buffer is released (READING -> READY).
 *
 * Why no completion can be lost: a ROI is dispatched only when the
 * completion FIFO is not full. From dispatch to finish the scheduler is
 * the only writer of that FIFO (exactly one entry, at finish), and
 * software can only remove entries, so there is always room at finish.
 *
 * Credits: used = headers sent - ibuf_release pulses; a ROI may be
 * dispatched while used < cfg_ibuf_n, so U01's input buffers never
 * overflow.
 *
 * Extension point for the thesis: deadlines, timestamps and EDF choice.
 * =====================================================================
 */
module u02_scheduler
    import u02_pkg::*;
(
    input  logic                 clk,
    input  logic                 rst_n,
    input  logic                 cfg_enable,     /* CTRL.enable */
    input  logic [3:0]           cfg_ibuf_n,     /* number of U01 input buffers */

    /* roi_desc_queue (FWFT) */
    input  logic                 q_valid,
    input  u02_roi_desc_t        q_desc,
    output logic                 q_pop,

    /* frame_buf_mgr */
    output logic [7:0]           lookup_fid,     /* frame_id of the head ROI */
    input  logic                 lookup_hit,     /* that frame is READY or READING */
    input  fb_idx_t              lookup_idx,     /* ... and lives in this buffer */
    output logic                 acq_req,        /* acquire: READY -> READING */
    output logic                 rel_evt,        /* release: READING -> READY */
    output fb_idx_t              rel_idx,

    /* row_cmd_gen */
    output logic                 rg_start,
    output u02_roi_desc_t        rg_desc,
    output logic [31:0]          rg_base,        /* base address of the frame buffer */

    /* axis_crop */
    input  logic                 roi_done,       /* U01 accepted the TLAST beat */
    input  logic                 roi_err,        /* an RRESP error happened during this ROI */

    /* axi_master_rd */
    output logic                 rd_cnt_clear,
    input  logic [19:0]          rd_beat_cnt,    /* R beats received for this ROI */

    /* U01 */
    input  logic                 ibuf_release,   /* U01 freed one input buffer */

    /* completion FIFO */
    output logic                 cpl_push,
    output u02_roi_cpl_t         cpl,
    input  logic                 cpl_full,

    /* ROI dropped because its frame was recycled */
    output logic                 stale_evt,
    output logic [7:0]           stale_roi_id,
    output logic [7:0]           stale_frame_id,

    output logic                 busy,
    output logic                 done_evt
);

    typedef enum logic { S_IDLE, S_RUN } st_t;
    st_t st;

    u02_roi_desc_t       cur;            /* ROI being processed */
    fb_idx_t             cur_idx;        /* its frame buffer */
    logic [4:0]          used;           /* U01 credits in use */

    /* -------- dispatch decision (combinational) -------- */
    wire credit_ok  = (used < {1'b0, cfg_ibuf_n});
    wire head_ok    = (st == S_IDLE) && cfg_enable && q_valid;

    wire drop_stale = head_ok && !lookup_hit;
    wire dispatch   = head_ok && lookup_hit && credit_ok && !cpl_full;

    assign lookup_fid     = q_desc.frame_id;
    assign acq_req        = dispatch;
    assign q_pop          = drop_stale || dispatch;
    assign rg_start       = dispatch;
    assign rg_desc        = q_desc;
    assign rg_base        = fb_base(lookup_idx);
    assign rd_cnt_clear   = dispatch;
    assign busy           = (st == S_RUN);

    assign stale_evt      = drop_stale;
    assign stale_roi_id   = q_desc.roi_id;
    assign stale_frame_id = q_desc.frame_id;

    /* -------- completion: built combinationally, pushed in the finish cycle -------- */
    wire finish = (st == S_RUN) && roi_done;

    always_comb begin
        cpl              = '0;
        cpl.roi_id       = cur.roi_id;
        cpl.frame_id     = cur.frame_id;
        cpl.status       = roi_err ? CPL_BUS_ERR : CPL_OK;
        cpl.bytes_ddr    = {rd_beat_cnt[16:0], 3'b000};       /* beats * 8 */
        cpl.bytes_stream = 16'(cur.roi_w * cur.roi_h * PIXEL_BYTES);
    end
    assign cpl_push = finish;

    assign rel_evt  = finish;
    assign rel_idx  = cur_idx;
    assign done_evt = finish;

    /* -------- state and credit counter -------- */
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st      <= S_IDLE;
            cur     <= '0;
            cur_idx <= '0;
            used    <= '0;
        end else begin
            case (st)
                S_IDLE: if (dispatch) begin
                    st      <= S_RUN;
                    cur     <= q_desc;
                    cur_idx <= lookup_idx;
                end
                S_RUN:  if (roi_done) st <= S_IDLE;
                default: st <= S_IDLE;
            endcase

            /* U01 credits: dispatch and release in the same cycle cancel out */
            case ({dispatch, ibuf_release && used != '0})
                2'b10:   used <= used + 1'b1;
                2'b01:   used <= used - 1'b1;
                default: ;
            endcase
        end
    end

    /* Simulation check of the "no lost completion" invariant */
    // synopsys translate_off
    always @(posedge clk) if (rst_n && cpl_push && cpl_full)
        $error("u02_scheduler: completion FIFO full when a ROI finished -> completion lost");
    // synopsys translate_on

endmodule
