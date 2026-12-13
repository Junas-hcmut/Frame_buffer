`timescale 1ns / 1ps

/*
 * =====================================================================
 * async_fifo - dual-clock FIFO (Cummings, SNUG 2002 style)
 * ---------------------------------------------------------------------
 * Carries data from the write clock domain (wclk, here clk_isp) to the
 * read clock domain (rclk, here clk_sys).
 *
 * How the clock crossing is made safe:
 *   - Each side keeps a binary pointer (to address the memory) and a
 *     Gray-coded copy of it. Only the Gray copy crosses to the other
 *     domain, through two flip-flops (2-FF synchronizer).
 *   - In Gray code only one bit changes per increment, so a pointer
 *     sampled in the middle of a change is either the old value or the
 *     new one, never a wrong value.
 *   - full / empty are computed from the *next* pointer value and
 *     registered, so they are glitch-free.
 *   - The synchronized pointer is always a little old, so full and
 *     empty are pessimistic: the FIFO may look full or empty for a few
 *     cycles longer, but it can never overflow or underflow.
 *
 * Output is first-word fall-through: rdata is valid whenever !rempty.
 * Depth = 2^AW, with AW >= 2.
 * =====================================================================
 */
module async_fifo #(
    parameter int DW = 27,
    parameter int AW = 4            /* depth = 2^AW, AW >= 2 */
)(
    /* write domain */
    input  logic          wclk,
    input  logic          wrst_n,
    input  logic          winc,      /* write request */
    input  logic [DW-1:0] wdata,
    output logic          wfull,
    /* read domain */
    input  logic          rclk,
    input  logic          rrst_n,
    input  logic          rinc,      /* read request (pop) */
    output logic [DW-1:0] rdata,
    output logic          rempty
);
    logic [DW-1:0] mem [2**AW];

    logic [AW:0] wbin, wgray, rbin, rgray;   /* one extra bit tells full from empty */
    logic [AW:0] wq1_rgray, wq2_rgray;       /* rgray synchronized into the write domain */
    logic [AW:0] rq1_wgray, rq2_wgray;       /* wgray synchronized into the read domain */

    /* ---------------- write domain ---------------- */
    wire [AW:0] wbin_next  = wbin + {{AW{1'b0}}, (winc & ~wfull)};
    wire [AW:0] wgray_next = (wbin_next >> 1) ^ wbin_next;            /* binary -> Gray */
    /* full: the write pointer has lapped the read pointer once, which in
     * Gray code means the two MSBs differ and the rest are equal */
    wire        wfull_next = (wgray_next == {~wq2_rgray[AW:AW-1], wq2_rgray[AW-2:0]});

    always_ff @(posedge wclk) begin
        if (winc && !wfull) mem[wbin[AW-1:0]] <= wdata;
    end

    always_ff @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n) begin
            wbin      <= '0;
            wgray     <= '0;
            wfull     <= 1'b0;
            wq1_rgray <= '0;
            wq2_rgray <= '0;
        end else begin
            wbin      <= wbin_next;
            wgray     <= wgray_next;
            wfull     <= wfull_next;
            wq1_rgray <= rgray;           /* stage 1 (may be metastable) */
            wq2_rgray <= wq1_rgray;       /* stage 2 (settled) */
        end
    end

    /* ---------------- read domain ---------------- */
    wire [AW:0] rbin_next   = rbin + {{AW{1'b0}}, (rinc & ~rempty)};
    wire [AW:0] rgray_next  = (rbin_next >> 1) ^ rbin_next;           /* binary -> Gray */
    wire        rempty_next = (rgray_next == rq2_wgray);              /* empty: pointers equal */

    always_ff @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n) begin
            rbin      <= '0;
            rgray     <= '0;
            rempty    <= 1'b1;
            rq1_wgray <= '0;
            rq2_wgray <= '0;
        end else begin
            rbin      <= rbin_next;
            rgray     <= rgray_next;
            rempty    <= rempty_next;
            rq1_wgray <= wgray;           /* stage 1 */
            rq2_wgray <= rq1_wgray;       /* stage 2 */
        end
    end

    assign rdata = mem[rbin[AW-1:0]];     /* FWFT read of the head entry */
endmodule
