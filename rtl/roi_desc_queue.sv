`timescale 1ns / 1ps

/*
 * =====================================================================
 * roi_desc_queue - FIFO of ROI descriptors (first-word fall-through)
 * ---------------------------------------------------------------------
 * Software writes ROI_PUSH -> regfile checks the descriptor -> a valid
 * descriptor is pushed here -> u02_scheduler reads the head (out_desc,
 * valid while valid = 1) and pops it when it dispatches or drops it.
 *
 *   - A push is accepted even when the queue is full if a pop happens
 *     in the same cycle (that slot is being freed).
 *   - A rejected push gives an overflow pulse so the regfile can set
 *     STATUS.err_overflow: a ROI is never lost silently.
 * =====================================================================
 */
module roi_desc_queue
    import u02_pkg::*;
#(
    parameter int DEPTH = ROI_QUEUE_DEPTH           /* must be a power of 2 */
)(
    input  logic                    clk,
    input  logic                    rst_n,

    /* write side (from regfile) */
    input  logic                    push,
    input  u02_roi_desc_t           in_desc,
    output logic                    push_ok,        /* pulse: push accepted */
    output logic                    overflow,       /* pulse: push refused because full */

    /* read side (to u02_scheduler) */
    input  logic                    pop,
    output u02_roi_desc_t           out_desc,       /* FWFT: valid when valid = 1 */
    output logic                    valid,

    /* status */
    output logic                    empty,
    output logic                    full,
    output logic                    almost_full,
    output logic [$clog2(DEPTH):0]  count
);

    localparam int PW = $clog2(DEPTH);

    // synopsys translate_off
    initial begin
        if ((1 << PW) != DEPTH)
            $fatal(1, "roi_desc_queue: DEPTH=%0d is not a power of 2", DEPTH);
    end
    // synopsys translate_on

    u02_roi_desc_t mem [DEPTH];
    logic [PW:0]   wr_ptr, rd_ptr;      /* one extra bit: equal = empty */

    assign count       = wr_ptr - rd_ptr;
    assign empty       = (wr_ptr == rd_ptr);
    assign full        = (count == (PW+1)'(DEPTH));
    assign almost_full = (count >= (PW+1)'(DEPTH - 1));
    assign valid       = !empty;

    wire do_pop  = pop && !empty;
    wire do_push = push && (!full || do_pop);   /* full + pop in the same cycle is allowed */

    assign push_ok  = do_push;
    assign overflow = push && !do_push;

    /* Memory has no reset (saves area). Note: the head is read
     * combinationally (FWFT), so this maps to flip-flops or a register
     * file, not to a synchronous-read SRAM macro. */
    always_ff @(posedge clk) begin
        if (do_push)
            mem[wr_ptr[PW-1:0]] <= in_desc;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr <= '0;
            rd_ptr <= '0;
        end else begin
            if (do_push) wr_ptr <= wr_ptr + 1'b1;
            if (do_pop)  rd_ptr <= rd_ptr + 1'b1;
        end
    end

    assign out_desc = mem[rd_ptr[PW-1:0]];

endmodule
