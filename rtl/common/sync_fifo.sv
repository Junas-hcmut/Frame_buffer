`timescale 1ns / 1ps

/*
 * =====================================================================
 * sync_fifo - single-clock FIFO with first-word fall-through (FWFT)
 * ---------------------------------------------------------------------
 * rd_data already shows the oldest entry whenever empty = 0, so the
 * reader looks at rd_data and pulses rd_en to remove it.
 *
 * Rules:
 *   - DEPTH must be a power of 2 (checked in simulation).
 *   - The memory has no reset (less area; only the pointers are reset).
 *   - A write happens only when !full. Every user of this FIFO drives
 *     its ready signal as !full, so there is no combinational path from
 *     rd_en back to the write side.
 *
 * Pointers are one bit wider than the address (PW+1 bits): equal
 * pointers mean empty, and the difference gives count directly.
 * =====================================================================
 */
module sync_fifo #(
    parameter int DW      = 8,     /* data width */
    parameter int DEPTH   = 16     /* number of entries, power of 2 */
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    wr_en,
    input  logic [DW-1:0]           wr_data,
    output logic                    full,
    input  logic                    rd_en,
    output logic [DW-1:0]           rd_data,
    output logic                    empty,
    output logic [$clog2(DEPTH):0]  count
);
    localparam int PW = $clog2(DEPTH);

    // synopsys translate_off
    initial if ((1 << PW) != DEPTH) $fatal(1, "sync_fifo: DEPTH=%0d is not a power of 2", DEPTH);
    // synopsys translate_on

    logic [DW-1:0] mem [DEPTH];
    logic [PW:0]   wptr, rptr;

    wire do_rd = rd_en && !empty;   /* a read is ignored when empty */
    wire do_wr = wr_en && !full;    /* a write is ignored when full */

    assign count   = wptr - rptr;
    assign empty   = (wptr == rptr);
    assign full    = (count == (PW+1)'(DEPTH));
    assign rd_data = mem[rptr[PW-1:0]];   /* FWFT: combinational read of the head */

    /* Memory: written on do_wr, never reset */
    always_ff @(posedge clk) begin
        if (do_wr) mem[wptr[PW-1:0]] <= wr_data;
    end

    /* Pointers */
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wptr <= '0;
            rptr <= '0;
        end else begin
            if (do_wr) wptr <= wptr + 1'b1;
            if (do_rd) rptr <= rptr + 1'b1;
        end
    end
endmodule
