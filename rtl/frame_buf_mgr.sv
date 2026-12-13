`timescale 1ns / 1ps

/*
 * =====================================================================
 * frame_buf_mgr - manages the 2 frame buffers (ping-pong) in DDR
 * ---------------------------------------------------------------------
 * State of each buffer:  FREE -> WRITING -> READY <-> READING
 *
 *   - The writer (isp_ingress) asks for a buffer (alloc) at the start of
 *     a frame. Priority: a FREE buffer first; otherwise recycle a READY
 *     buffer that is not being read; if both are READY, recycle the
 *     older one ("the newest frame wins"). If the other buffer is
 *     READING (or still WRITING), the request is denied and isp_ingress
 *     drops that frame.
 *   - A frame becomes READY only when the BRESP of its last burst has
 *     returned (commit). Before that its data may not be in DDR yet.
 *   - The reader (u02_scheduler) looks a frame up by frame_id: only a
 *     READY or READING buffer matches. No match -> the ROI is STALE.
 *   - The reader has priority: a buffer being acquired in this cycle is
 *     never recycled by an alloc in the same cycle.
 *
 * Commit order: with 2 buffers one bit is enough, 'newest' = index of
 * the buffer committed last. When both are READY, the other buffer
 * (!newest) is the older one. There is no age counter, so there is no
 * counter wrap-around bug.
 *
 * There is only one reader (the scheduler serves one ROI at a time and
 * releases the buffer in its finish cycle, never dispatching in that
 * same cycle), so no reader count is needed: the READING state alone
 * shows that a buffer is held.
 * =====================================================================
 */
module frame_buf_mgr
    import u02_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    /* writer (isp_ingress) */
    input  logic        alloc_req,      /* start of frame: ask for a buffer */
    output logic        alloc_ok,
    output fb_idx_t     alloc_idx,
    output logic [7:0]  alloc_fid,      /* frame_id given to the new frame */

    /* end of a frame write (axi_master_wr) */
    input  logic        commit_evt,     /* last BRESP OK -> READY */
    input  fb_idx_t     commit_idx,
    input  logic        abort_evt,      /* frame failed -> FREE */
    input  fb_idx_t     abort_idx,

    /* reader (u02_scheduler) */
    input  logic [7:0]  lookup_fid,     /* looked up every cycle (combinational) */
    output logic        lookup_hit,
    output fb_idx_t     lookup_idx,
    input  logic        acq_req,        /* take the buffer just found: -> READING */
    input  logic        rel_evt,        /* ROI finished: READING -> READY */
    input  fb_idx_t     rel_idx,

    /* status for the regfile */
    output logic [7:0]  latest_fid,     /* FRAME_STAT */
    output logic        latest_valid,
    output logic [15:0] cnt_committed,  /* FRAME_CNT0 */
    output logic [15:0] cnt_aborted,
    output logic [15:0] cnt_recycled,   /* FRAME_CNT1 */
    output logic [15:0] cnt_denied
);

    fb_state_t   st  [NUM_FB];
    logic [7:0]  fid [NUM_FB];         /* frame_id stored in each buffer */
    fb_idx_t     newest;               /* buffer committed most recently */
    logic [7:0]  fid_cnt;              /* next frame_id to hand out */

    /* ---------------- lookup for the reader ---------------- */
    logic [NUM_FB-1:0] hit;
    always_comb begin
        for (int i = 0; i < NUM_FB; i++)
            hit[i] = (st[i] == FB_READY || st[i] == FB_READING) && fid[i] == lookup_fid;
        lookup_hit = |hit;
        lookup_idx = hit[0] ? 1'b0 : 1'b1;
    end

    wire acq_fire = acq_req && lookup_hit;

    /* ---------------- choose a buffer for the writer ---------------- */
    logic [NUM_FB-1:0] free, elig;     /* elig: READY and not being acquired this cycle */
    always_comb begin
        for (int i = 0; i < NUM_FB; i++) begin
            free[i] = (st[i] == FB_FREE);
            elig[i] = (st[i] == FB_READY) && !(acq_fire && lookup_idx == fb_idx_t'(i));
        end
    end

    wire     found_free  = |free;
    wire     found_ready = |elig;
    fb_idx_t free_idx, ready_idx;
    assign free_idx  = free[0] ? 1'b0 : 1'b1;
    assign ready_idx = (&elig) ? ~newest :         /* both READY: take the older one */
                       (elig[0] ? 1'b0 : 1'b1);

    assign alloc_ok  = alloc_req && (found_free || found_ready);
    assign alloc_idx = found_free ? free_idx : ready_idx;
    assign alloc_fid = fid_cnt;

    /* ---------------- state update ----------------
     * Later assignments win in the same cycle, but the cases never
     * target the same buffer at once (checked by the assertions below). */
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < NUM_FB; i++) begin
                st[i]  <= FB_FREE;
                fid[i] <= '0;
            end
            newest        <= '0;
            fid_cnt       <= '0;
            latest_fid    <= '0;
            latest_valid  <= 1'b0;
            cnt_committed <= '0;
            cnt_aborted   <= '0;
            cnt_recycled  <= '0;
            cnt_denied    <= '0;
        end else begin
            /* writer: give out a buffer */
            if (alloc_req) begin
                if (alloc_ok) begin
                    st[alloc_idx]  <= FB_WRITING;
                    fid[alloc_idx] <= fid_cnt;
                    fid_cnt        <= fid_cnt + 1'b1;
                    if (!found_free) begin
                        /* a READY frame is overwritten */
                        cnt_recycled <= cnt_recycled + 1'b1;
                        if (latest_valid && fid[alloc_idx] == latest_fid)
                            latest_valid <= 1'b0;
                    end
                end else begin
                    cnt_denied <= cnt_denied + 1'b1;
                end
            end

            /* frame write finished */
            if (commit_evt) begin
                st[commit_idx] <= FB_READY;
                newest         <= commit_idx;
                latest_fid     <= fid[commit_idx];
                latest_valid   <= 1'b1;
                cnt_committed  <= cnt_committed + 1'b1;
            end
            if (abort_evt) begin
                st[abort_idx] <= FB_FREE;
                cnt_aborted   <= cnt_aborted + 1'b1;
            end

            /* reader */
            if (acq_fire)
                st[lookup_idx] <= FB_READING;
            if (rel_evt && st[rel_idx] == FB_READING)
                st[rel_idx] <= FB_READY;
        end
    end

    // synopsys translate_off
    always @(posedge clk) if (rst_n) begin
        if (acq_fire && rel_evt)
            $error("frame_buf_mgr: acquire and release in the same cycle (the scheduler holds only 1 ROI)");
        if (acq_fire && st[lookup_idx] == FB_READING)
            $error("frame_buf_mgr: acquire of a buffer that is already READING");
    end
    // synopsys translate_on

endmodule
