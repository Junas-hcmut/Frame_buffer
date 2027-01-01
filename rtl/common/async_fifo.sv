`timescale 1ns / 1ps

/* async_fifo - dual-clock FIFO (Cummings, SNUG 2002 style) */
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

    /* write domain */
    wire [AW:0] wbin_next  = wbin + {{AW{1'b0}}, (winc & ~wfull)};
    wire [AW:0] wgray_next = (wbin_next >> 1) ^ wbin_next;            /* binary -> Gray */
    /* full: next write pointer equals the synced read pointer with its two top bits inverted */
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

    /* read domain */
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
