`timescale 1ns / 1ps

/* rst_sync - reset synchronizer (2 flip-flops) */
module rst_sync (
    input  logic clk,
    input  logic arst_n,   /* asynchronous reset in, active low */
    output logic rst_n     /* reset out: async assert, sync release */
);
    logic q1;               /* first synchronizer stage */

    always_ff @(posedge clk or negedge arst_n) begin
        if (!arst_n) begin
            q1    <= 1'b0;
            rst_n <= 1'b0;
        end else begin
            q1    <= 1'b1;
            rst_n <= q1;
        end
    end
endmodule
