`timescale 1ns / 1ps

/*
 * =====================================================================
 * page_splitter - burst legalizer
 * ---------------------------------------------------------------------
 * Takes one read request {addr, len} (normally one ROI row) and cuts it
 * into sub-bursts. Each sub-burst lies entirely inside one aligned
 * block of BLK_BYTES (default 128 B = 16 beats x 8 B). Because
 * BLK_BYTES divides 4096, no burst can cross an AXI 4 KB boundary.
 *
 *   - At most one sub-burst per cycle; the output is registered.
 *   - s_req_ready and m_req_* all come from flip-flops (no combinational
 *     path through the module in the data direction).
 *   - m_req_arlen = beats - 1, including the misaligned leading bytes
 *     (addr[2:0]).
 *   - eol / eof are attached only to the last sub-burst of a request.
 *   - A request with len = 0 is accepted and dropped with an
 *     err_zero_len pulse (AXI has no empty burst). Upstream should never
 *     create one.
 *   - There is one idle cycle between two requests. This costs no
 *     throughput: one ROI row (<= 128 px) needs up to 128 cycles to be
 *     streamed out, but produces at most 5 sub-bursts.
 * =====================================================================
 */
module page_splitter
    import u02_pkg::*;
#(
    parameter int ADDR_WIDTH = AXI_ADDR_WIDTH,                  /* 32 */
    parameter int LEN_WIDTH  = 12,                              /* up to 4095 B per request */
    parameter int BUS_BYTES  = AXI_DATA_WIDTH / 8,              /* 8 */
    parameter int BLK_BYTES  = MAX_BURST_BEATS * BUS_BYTES      /* 128 */
)(
    input  logic                   clk,
    input  logic                   rst_n,

    /* upstream: one row read request (from row_cmd_gen) */
    input  logic                   s_req_valid,
    output logic                   s_req_ready,
    input  logic [ADDR_WIDTH-1:0]  s_req_addr,
    input  logic [LEN_WIDTH-1:0]   s_req_len,
    input  logic [7:0]             s_req_roi_id,
    input  logic [7:0]             s_req_frame_id,
    input  logic                   s_req_eol,
    input  logic                   s_req_eof,

    /* downstream: legal sub-bursts for axi_master_rd */
    output logic                   m_req_valid,
    input  logic                   m_req_ready,
    output logic [ADDR_WIDTH-1:0]  m_req_addr,
    output logic [LEN_WIDTH-1:0]   m_req_len,      /* 1..BLK_BYTES bytes */
    output logic [7:0]             m_req_arlen,    /* ARLEN = beats - 1 (<= 15) */
    output logic [7:0]             m_req_roi_id,
    output logic [7:0]             m_req_frame_id,
    output logic                   m_req_eol,
    output logic                   m_req_eof,
    output logic                   m_req_first,    /* first sub-burst of the request */
    output logic                   m_req_last,     /* last sub-burst of the request */
    output logic                   m_req_split,    /* the request was cut into >= 2 sub-bursts */

    output logic                   err_zero_len    /* pulse: a request with len = 0 was received */
);

    localparam int BLK_W = $clog2(BLK_BYTES);   /* 7 */
    localparam int OFF_W = $clog2(BUS_BYTES);   /* 3 */

    /* ---------------- parameter checks (simulation only) ---------------- */
    // synopsys translate_off
    initial begin
        if ((1 << BLK_W) != BLK_BYTES || BLK_BYTES > AXI_PAGE_BYTES || (AXI_PAGE_BYTES % BLK_BYTES) != 0)
            $fatal(1, "page_splitter: BLK_BYTES=%0d must be a power of 2 that divides %0d", BLK_BYTES, AXI_PAGE_BYTES);
        if ((1 << OFF_W) != BUS_BYTES || BLK_BYTES < BUS_BYTES)
            $fatal(1, "page_splitter: BUS_BYTES=%0d is not valid", BUS_BYTES);
        if (LEN_WIDTH <= BLK_W)
            $fatal(1, "page_splitter: LEN_WIDTH=%0d must be > %0d", LEN_WIDTH, BLK_W);
    end
    // synopsys translate_on

    /* ---------------- burst generator state ---------------- */
    logic                  gen_active;     /* a request is being cut */
    logic [ADDR_WIDTH-1:0] cur_addr;       /* start of the next sub-burst */
    logic [LEN_WIDTH-1:0]  rem_len;        /* bytes still to cover */
    logic [7:0]            roi_q, frame_q;
    logic                  eol_q, eof_q, first_q;

    /* bytes left until the end of the current block: 1..BLK_BYTES */
    wire [BLK_W:0]     to_blk  = (BLK_W+1)'(BLK_BYTES) - {1'b0, cur_addr[BLK_W-1:0]};
    wire               is_last = (rem_len <= LEN_WIDTH'(to_blk));
    wire [BLK_W:0]     chunk   = is_last ? rem_len[BLK_W:0] : to_blk;

    /* beats = ceil((leading offset + chunk) / BUS_BYTES); never more than BLK_BYTES/BUS_BYTES */
    wire [BLK_W+1:0]   span    = (BLK_W+2)'(cur_addr[OFF_W-1:0]) + (BLK_W+2)'(chunk) + (BLK_W+2)'(BUS_BYTES - 1);
    wire [BLK_W+1:0]   beats   = span >> OFF_W;

    /* ---------------- handshakes ---------------- */
    wire load_ok  = !m_req_valid || m_req_ready;       /* output register empty or being taken */
    wire emit     = gen_active && load_ok;              /* load one sub-burst into the output register */
    wire s_hs     = s_req_valid && s_req_ready;
    wire zero_len = (s_req_len == '0);

    assign s_req_ready = !gen_active;

    /* ---------------- control (with reset) ---------------- */
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gen_active   <= 1'b0;
            m_req_valid  <= 1'b0;
            err_zero_len <= 1'b0;
        end else begin
            if (s_hs && !zero_len)        gen_active <= 1'b1;
            else if (emit && is_last)     gen_active <= 1'b0;

            if (load_ok)                  m_req_valid <= gen_active;

            err_zero_len <= s_hs && zero_len;
        end
    end

    /* ---------------- datapath (no reset) ---------------- */
    always_ff @(posedge clk) begin
        if (s_hs) begin
            cur_addr <= s_req_addr;
            rem_len  <= s_req_len;
            roi_q    <= s_req_roi_id;
            frame_q  <= s_req_frame_id;
            eol_q    <= s_req_eol;
            eof_q    <= s_req_eof;
            first_q  <= 1'b1;
        end else if (emit) begin
            cur_addr <= cur_addr + ADDR_WIDTH'(chunk);
            rem_len  <= rem_len  - LEN_WIDTH'(chunk);
            first_q  <= 1'b0;
        end

        if (emit) begin
            m_req_addr     <= cur_addr;
            m_req_len      <= LEN_WIDTH'(chunk);
            m_req_arlen    <= 8'(beats - 1'b1);
            m_req_roi_id   <= roi_q;
            m_req_frame_id <= frame_q;
            m_req_eol      <= eol_q & is_last;
            m_req_eof      <= eof_q & is_last;
            m_req_first    <= first_q;
            m_req_last     <= is_last;
            m_req_split    <= !(first_q && is_last);
        end
    end

endmodule
