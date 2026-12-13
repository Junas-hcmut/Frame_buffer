`timescale 1ns / 1ps

/*
 * =====================================================================
 * skid_buffer - fully registered AXI-Stream stage (2 entries)
 * ---------------------------------------------------------------------
 * Sits on the U02 -> U01 AXI-Stream output.
 *
 * Why: it cuts the combinational paths in both directions.
 *   - Forward: m_axis_* come straight from a register (reg_data).
 *   - Backward: s_axis_tready depends only on a register (skid_valid),
 *     not on m_axis_tready, so U01's TREADY never reaches axis_crop in
 *     the same cycle.
 *
 * How: reg_data holds the beat shown to U01. If U01 stalls while a new
 * beat arrives, that beat is parked in skid_data, and s_axis_tready
 * goes low until the skid entry has moved into reg_data. No beat is
 * ever lost or duplicated, and full throughput (1 beat per cycle) is
 * kept when U01 is ready.
 * =====================================================================
 */
module skid_buffer #(
    parameter DATA_WIDTH = 64,
    parameter KEEP_WIDTH = (DATA_WIDTH / 8),
    parameter USER_WIDTH = 1
)(
    input  logic                          clk,
    input  logic                          rst_n,
    /* input side (from axis_crop) */
    input  logic                          s_axis_tvalid,
    output logic                          s_axis_tready,
    input  logic [DATA_WIDTH-1:0]         s_axis_tdata,
    input  logic [KEEP_WIDTH-1:0]         s_axis_tkeep,
    input  logic                          s_axis_tlast,
    input  logic [USER_WIDTH-1:0]         s_axis_tuser,
    /* output side (to U01) */
    output logic                          m_axis_tvalid,
    input  logic                          m_axis_tready,
    output logic [DATA_WIDTH-1:0]         m_axis_tdata,
    output logic [KEEP_WIDTH-1:0]         m_axis_tkeep,
    output logic                          m_axis_tlast,
    output logic [USER_WIDTH-1:0]         m_axis_tuser
);
    localparam PAYLOAD_WIDTH = DATA_WIDTH + KEEP_WIDTH + 1 + USER_WIDTH;

    wire [PAYLOAD_WIDTH-1:0] s_payload = {s_axis_tuser, s_axis_tlast, s_axis_tkeep, s_axis_tdata};

    logic [PAYLOAD_WIDTH-1:0] reg_data;    /* beat presented to U01 */
    logic [PAYLOAD_WIDTH-1:0] skid_data;   /* parked beat while U01 stalls */
    logic                     reg_valid;
    logic                     skid_valid;

    /* Ready only while the skid slot is empty (registered, no path from m_axis_tready) */
    assign s_axis_tready = !skid_valid;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_valid  <= 1'b0;
            skid_valid <= 1'b0;
            reg_data   <= '0;
            skid_data  <= '0;
        end else begin
            /* the output beat is taken by U01 */
            if (m_axis_tready) begin
                reg_valid <= 1'b0;
            end
            if (skid_valid) begin
                /* move the parked beat to the output as soon as it is free */
                if (m_axis_tready || !reg_valid) begin
                    reg_data   <= skid_data;
                    reg_valid  <= 1'b1;
                    skid_valid <= 1'b0;
                end
            end else if (s_axis_tvalid) begin
                if (m_axis_tready || !reg_valid) begin
                    /* output free: the new beat goes straight to reg_data */
                    reg_data  <= s_payload;
                    reg_valid <= 1'b1;
                end else begin
                    /* output busy: park the new beat */
                    skid_data  <= s_payload;
                    skid_valid <= 1'b1;
                end
            end
        end
    end

    assign m_axis_tvalid = reg_valid;
    assign {m_axis_tuser, m_axis_tlast, m_axis_tkeep, m_axis_tdata} = reg_data;
endmodule
