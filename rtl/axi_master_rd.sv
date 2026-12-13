`timescale 1ns / 1ps

/*
 * =====================================================================
 * axi_master_rd - AXI4 read master (AR / R) driven by page_splitter
 * ---------------------------------------------------------------------
 *   - Space for the whole burst is reserved in the data buffer (credit)
 *     BEFORE AR is sent, so RREADY is always 1 and the R channel is never
 *     stalled. Backpressure from U01 only stops new ARs.
 *   - At most MAX_OUTSTANDING bursts wait for data; one ID, so R data
 *     returns in order.
 *   - Each beat sent on carries the position of its first valid byte
 *     (lo) and the number of valid bytes (cnt), so axis_crop can join
 *     bytes exactly; the last beat of a row is marked row_last.
 *   - RRESP error: the beat is still forwarded, flagged with err.
 *
 * Buffer size: RBUF_DEPTH = MAX_OUTSTANDING x 16 beats = 64 (Little's
 * law), so 4 full bursts can be in flight at the same time.
 * =====================================================================
 */
module axi_master_rd
    import u02_pkg::*;
#(
    parameter int RBUF_DEPTH = 64          /* beats */
)(
    input  logic        clk,
    input  logic        rst_n,

    /* from page_splitter */
    input  logic        c_valid,
    output logic        c_ready,
    input  logic [31:0] c_addr,
    input  logic [11:0] c_len,
    input  logic [7:0]  c_arlen,
    input  logic        c_row_last,         /* last sub-burst of the row */

    /* AXI4 AR channel */
    output logic [AXI_ID_WIDTH-1:0]   arid,
    output logic [AXI_ADDR_WIDTH-1:0] araddr,
    output logic [7:0]                arlen,
    output logic [2:0]                arsize,
    output logic [1:0]                arburst,
    output logic [3:0]                arcache,
    output logic [2:0]                arprot,
    output logic                      arvalid,
    input  logic                      arready,
    /* AXI4 R channel */
    input  logic [AXI_ID_WIDTH-1:0]   rid,
    input  logic [AXI_DATA_WIDTH-1:0] rdata,
    input  logic [1:0]                rresp,
    input  logic                      rlast,
    input  logic                      rvalid,
    output logic                      rready,

    /* to axis_crop (FWFT) */
    output logic        d_valid,
    input  logic        d_ready,
    output logic [63:0] d_data,
    output logic [2:0]  d_lo,               /* first valid byte in the beat */
    output logic [3:0]  d_cnt,              /* number of valid bytes (1..8) */
    output logic        d_row_last,         /* last beat of the row */
    output logic        d_err,              /* this beat had an RRESP error */

    /* statistics */
    input  logic        cnt_clear,
    output logic [19:0] beat_cnt,           /* R beats of the current ROI (CPL_BYTES_DDR / 8) */
    output logic        bus_err_evt
);

    localparam int CRW = $clog2(RBUF_DEPTH) + 1;
    localparam int OW  = $clog2(MAX_OUTSTANDING + 1);

    /* fixed AR fields: one ID, 8-byte beats, INCR, normal bufferable */
    assign arid    = '0;
    assign arsize  = 3'($clog2(AXI_DATA_WIDTH / 8));
    assign arburst = 2'b01;
    assign arcache = 4'b0011;
    assign arprot  = 3'b000;

    /* ---------------- per-burst meta data: {lo, len, row_last} ---------------- */
    logic        mq_push, mq_pop, mq_full, mq_empty;
    logic [15:0] mq_din, mq_dout;
    sync_fifo #(.DW(16), .DEPTH(4)) u_meta (
        .clk(clk), .rst_n(rst_n), .wr_en(mq_push), .wr_data(mq_din), .full(mq_full),
        .rd_en(mq_pop), .rd_data(mq_dout), .empty(mq_empty), .count()
    );

    /* ---------------- R data buffer ---------------- */
    localparam int DDW = 64 + 3 + 4 + 1 + 1;   /* data + lo + cnt + row_last + err */
    logic           df_push, df_full, df_empty;
    logic [DDW-1:0] df_din, df_dout;
    sync_fifo #(.DW(DDW), .DEPTH(RBUF_DEPTH)) u_data (
        .clk(clk), .rst_n(rst_n), .wr_en(df_push), .wr_data(df_din), .full(df_full),
        .rd_en(d_ready), .rd_data(df_dout), .empty(df_empty), .count()
    );
    assign d_valid = !df_empty;
    assign {d_data, d_lo, d_cnt, d_row_last, d_err} = df_dout;

    /* ---------------- credit and outstanding count ---------------- */
    logic [CRW-1:0] credit;        /* buffer entries not yet reserved */
    logic [OW-1:0]  ost;           /* bursts sent and not finished */
    wire  [CRW-1:0] need    = CRW'(c_arlen) + 1'b1;   /* entries this burst needs */
    wire            ar_free = !arvalid || arready;
    wire            d_pop   = d_valid && d_ready;

    /* accept a sub-burst (and send AR) only with room for every beat */
    assign c_ready = ar_free && (ost < OW'(MAX_OUTSTANDING)) && (credit >= need) && !mq_full;
    wire   c_hs    = c_valid && c_ready;

    assign mq_push = c_hs;
    assign mq_din  = {c_addr[2:0], c_len, c_row_last};

    /* ---------------- R channel ---------------- */
    assign rready = 1'b1;                 /* space was reserved before AR */
    wire   r_hs   = rvalid && rready;

    logic        r_first;                 /* next R beat is the first of its burst */
    logic [11:0] r_rem;                   /* bytes of the burst still to come */
    wire  [2:0]  m_lo      = mq_dout[15:13];
    wire  [11:0] m_len     = mq_dout[12:1];
    wire         m_rowlast = mq_dout[0];

    /* valid bytes of this beat: from lo (first beat only) up to the end of the request */
    wire  [2:0]  b_lo   = r_first ? m_lo : 3'd0;
    wire  [11:0] b_rem  = r_first ? m_len : r_rem;
    wire  [3:0]  b_room = 4'd8 - {1'b0, b_lo};
    wire  [3:0]  b_cnt  = (b_rem < 12'(b_room)) ? b_rem[3:0] : b_room;

    assign df_push = r_hs;
    assign df_din  = {rdata, b_lo, b_cnt, (m_rowlast && rlast), (rresp != 2'b00)};
    assign mq_pop  = r_hs && rlast;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            arvalid     <= 1'b0;
            araddr      <= '0;
            arlen       <= '0;
            credit      <= CRW'(RBUF_DEPTH);
            ost         <= '0;
            r_first     <= 1'b1;
            r_rem       <= '0;
            beat_cnt    <= '0;
            bus_err_evt <= 1'b0;
        end else begin
            /* AR: hold arvalid until arready */
            if (c_hs) begin
                arvalid <= 1'b1;
                araddr  <= c_addr;
                arlen   <= c_arlen;
            end else if (arready) begin
                arvalid <= 1'b0;
            end

            /* reserve on AR, give back one entry per beat axis_crop takes */
            credit <= credit - (c_hs ? need : '0) + CRW'(d_pop);
            ost    <= ost + OW'(c_hs) - OW'(r_hs && rlast);

            /* R */
            if (r_hs) begin
                r_first <= rlast;
                r_rem   <= b_rem - 12'(b_cnt);
            end

            if (cnt_clear)  beat_cnt <= '0;
            else if (r_hs)  beat_cnt <= beat_cnt + 1'b1;

            bus_err_evt <= r_hs && (rresp != 2'b00);
        end
    end

    /* rid is unused (one ID); df_full never rises thanks to the credit */
    wire unused = ^rid ^ df_full ^ mq_empty;

endmodule
