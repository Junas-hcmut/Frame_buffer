`timescale 1ns / 1ps

/*
 * =====================================================================
 * regfile - APB registers of U02 (clk_sys domain, like the rest of U02)
 * ---------------------------------------------------------------------
 * APB slave with the APB3 signal set (PREADY / PSLVERR; no PSTRB or
 * PPROT, so every write is a full 32-bit write). PREADY is always 1:
 * every access finishes in 2 cycles (SETUP + ACCESS).
 *
 * Register map (4 KB window, byte addresses) - DA2 trimmed design, 21 registers:
 *   0x000 CTRL      RW   [0] enable (process ROIs)   [1] cap_enable (write frames from the ISP)
 *   0x004 STATUS    RO/W1C
 *                        [0] busy (RO)        [1] done (W1C, sticky)
 *                        [2] q_full (RO)      [3] q_empty (RO)
 *                        [4] err_overflow (W1C, push while the queue was full)
 *                        [5] err_invalid  (W1C, descriptor with a bad W / H / dec)
 *                        [6] err_stale    (W1C, ROI dropped because its frame was recycled)
 *                        [7] cpl_valid (RO)
 *                        [12:8] q_count (RO)   [20:16] cpl_count (RO)
 *   0x008 IRQ_EN    RW   [1] done  [4] err_overflow  [5] err_invalid  [6] err_stale  [7] cpl_valid
 *   0x00C PAD_VAL   RW   [7:0]   padding byte value (default 0x00)
 *   0x010 CAP       RO   [7:0] ROI_MIN  [15:8] ROI_MAX  [23:16] QUEUE_DEPTH  [31:24] VERSION
 *   0x014 IBUF_N    RW   [3:0]   number of U01 input buffers (initial credits)
 *   0x020 ROI_POS   RW   [11:0] x (signed)   [27:16] y (signed)
 *   0x024 ROI_DIM   RW   [7:0]  W            [23:16] H
 *   0x028 ROI_ID    RW   [7:0]  roi_id       [15:8] frame_id   [17:16] dec_log2
 *   0x034 ROI_PUSH  WO   write bit0 = 1 -> check and push the descriptor; always reads 0
 *   ---- completion (head of the completion FIFO) ----
 *   0x040 CPL_ID           RO  [7:0] roi_id  [15:8] frame_id  [17:16] status  [31] valid
 *   0x05C CPL_BYTES_DDR    RO  [19:0]
 *   0x060 CPL_BYTES_STREAM RO  [15:0]
 *   0x064 CPL_POP          WO  write bit0 = 1 -> remove the head entry
 *   ---- statistics ----
 *   0x070 FRAME_STAT   RO  [7:0] latest_fid  [8] latest_valid
 *   0x074 FRAME_CNT0   RO  [15:0] committed  [31:16] aborted
 *   0x078 FRAME_CNT1   RO  [15:0] recycled   [31:16] denied
 *   0x07C ERR_CNT      RO  [15:0] isp_ovf    [31:16] frame_err
 *   0x080 BUS_ERR_CNT  RO  [15:0] number of BRESP / RRESP errors
 *   0x084 DROP_CNT     RO  [15:0] STALE ROIs   [31:16] INVALID ROIs
 *   0x088 DROP_LAST    RO  last dropped ROI: [7:0] roi_id  [15:8] frame_id
 *                          [16] reason (0 = STALE, 1 = INVALID)  [31] valid
 * An address outside the map gives PSLVERR = 1 and PRDATA = 0.
 * =====================================================================
 */
module regfile
    import u02_pkg::*;
#(
    parameter int PADDR_W = 12
)(
    input  logic                         clk,
    input  logic                         rst_n,

    /* APB slave */
    input  logic [PADDR_W-1:0]           paddr,
    input  logic                         psel,
    input  logic                         penable,
    input  logic                         pwrite,
    input  logic [31:0]                  pwdata,
    output logic [31:0]                  prdata,
    output logic                         pready,
    output logic                         pslverr,

    /* configuration */
    output logic                         cfg_enable,
    output logic                         cfg_cap_enable,
    output logic [7:0]                   cfg_pad_val,
    output logic [3:0]                   cfg_ibuf_n,

    /* push descriptors into roi_desc_queue */
    output logic                         q_push,
    output u02_roi_desc_t                q_desc,
    input  logic                         q_overflow,    /* pulse from roi_desc_queue */
    input  logic                         q_full,
    input  logic                         q_empty,
    input  logic [$clog2(ROI_QUEUE_DEPTH):0] q_count,

    /* hardware status */
    input  logic                         hw_busy,
    input  logic                         hw_done,       /* 1-cycle pulse when a ROI finishes */

    /* ROI dropped by the scheduler (STALE) */
    input  logic                         stale_evt,
    input  logic [7:0]                   stale_roi_id,
    input  logic [7:0]                   stale_frame_id,

    /* completion FIFO */
    input  logic                         cpl_valid,
    input  u02_roi_cpl_t                 cpl_head,
    input  logic [$clog2(ROI_QUEUE_DEPTH):0] cpl_count,
    output logic                         cpl_pop,

    /* frame statistics */
    input  logic [7:0]                   fb_latest_fid,
    input  logic                         fb_latest_valid,
    input  logic [15:0]                  fb_cnt_committed,
    input  logic [15:0]                  fb_cnt_aborted,
    input  logic [15:0]                  fb_cnt_recycled,
    input  logic [15:0]                  fb_cnt_denied,
    input  logic                         evt_isp_ovf,
    input  logic                         evt_frame_err,
    input  logic                         evt_bus_err,

    output logic                         irq
);

    localparam logic [7:0] VERSION = 8'h02;

    localparam logic [11:0] A_CTRL      = 12'h000;
    localparam logic [11:0] A_STATUS    = 12'h004;
    localparam logic [11:0] A_IRQ_EN    = 12'h008;
    localparam logic [11:0] A_PAD_VAL   = 12'h00C;
    localparam logic [11:0] A_CAP       = 12'h010;
    localparam logic [11:0] A_IBUF_N    = 12'h014;
    localparam logic [11:0] A_ROI_POS   = 12'h020;
    localparam logic [11:0] A_ROI_DIM   = 12'h024;
    localparam logic [11:0] A_ROI_ID    = 12'h028;
    localparam logic [11:0] A_ROI_PUSH  = 12'h034;
    localparam logic [11:0] A_CPL_ID    = 12'h040;
    localparam logic [11:0] A_CPL_BDDR  = 12'h05C;
    localparam logic [11:0] A_CPL_BSTR  = 12'h060;
    localparam logic [11:0] A_CPL_POP   = 12'h064;
    localparam logic [11:0] A_FRAME_ST  = 12'h070;
    localparam logic [11:0] A_FRAME_C0  = 12'h074;
    localparam logic [11:0] A_FRAME_C1  = 12'h078;
    localparam logic [11:0] A_ERR_CNT   = 12'h07C;
    localparam logic [11:0] A_BUSERR    = 12'h080;
    localparam logic [11:0] A_DROP_CNT  = 12'h084;
    localparam logic [11:0] A_DROP_LAST = 12'h088;

    wire [11:0] addr     = 12'(paddr);
    wire        apb_acc  = psel && penable;          /* ACCESS phase */
    wire        apb_wr   = apb_acc &&  pwrite;

    logic mapped;
    always_comb begin
        case (addr)
            A_CTRL, A_STATUS, A_IRQ_EN, A_PAD_VAL, A_CAP, A_IBUF_N,
            A_ROI_POS, A_ROI_DIM, A_ROI_ID, A_ROI_PUSH,
            A_CPL_ID, A_CPL_BDDR, A_CPL_BSTR, A_CPL_POP,
            A_FRAME_ST, A_FRAME_C0, A_FRAME_C1, A_ERR_CNT, A_BUSERR,
            A_DROP_CNT, A_DROP_LAST:      mapped = 1'b1;
            default:                      mapped = 1'b0;
        endcase
    end

    assign pready  = 1'b1;                           /* no wait states */
    assign pslverr = apb_acc && !mapped;

    /* ---------------- registers ---------------- */
    logic                 enable_r, cap_enable_r;
    logic [7:0]           irq_en_r;
    logic [15:0]          cnt_isp_ovf, cnt_frame_err, cnt_bus_err, cnt_stale, cnt_invalid;
    logic [7:0]           pad_val_r;
    logic [3:0]           ibuf_n_r;
    logic signed [11:0]   roi_x_r, roi_y_r;
    logic [7:0]           roi_w_r, roi_h_r, roi_id_r, frame_id_r;
    logic [1:0]           dec_r;
    logic                 st_done, st_ovf, st_inv, st_stale;
    logic [7:0]           drop_roi_id, drop_frame_id;
    logic                 drop_reason, drop_valid;

    /* descriptor built from the staging registers ROI_POS / ROI_DIM / ROI_ID */
    u02_roi_desc_t staged;
    always_comb begin
        staged          = '0;
        staged.roi_x    = roi_x_r;
        staged.roi_y    = roi_y_r;
        staged.roi_w    = roi_w_r;
        staged.roi_h    = roi_h_r;
        staged.dec_log2 = dec_r;
        staged.roi_id   = roi_id_r;
        staged.frame_id = frame_id_r;
    end

    wire push_cmd  = apb_wr && (addr == A_ROI_PUSH) && pwdata[0];
    wire push_ok   = push_cmd &&  roi_desc_valid(staged);
    wire push_bad  = push_cmd && !roi_desc_valid(staged);
    wire w1c       = apb_wr && (addr == A_STATUS);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            enable_r      <= 1'b0;
            cap_enable_r  <= 1'b0;
            cnt_isp_ovf   <= '0;
            cnt_frame_err <= '0;
            cnt_bus_err   <= '0;
            cnt_stale     <= '0;
            cnt_invalid   <= '0;
            cpl_pop       <= 1'b0;
            irq_en_r      <= '0;
            pad_val_r     <= PAD_VAL_DEFAULT;
            ibuf_n_r      <= 4'(IBUF_N_DEFAULT);
            roi_x_r       <= '0;
            roi_y_r       <= '0;
            roi_w_r       <= 8'(ROI_MIN_DIM);
            roi_h_r       <= 8'(ROI_MIN_DIM);
            roi_id_r      <= '0;
            frame_id_r    <= '0;
            dec_r         <= '0;
            q_push        <= 1'b0;
            q_desc        <= '0;
            st_done       <= 1'b0;
            st_ovf        <= 1'b0;
            st_inv        <= 1'b0;
            st_stale      <= 1'b0;
            drop_roi_id   <= '0;
            drop_frame_id <= '0;
            drop_reason   <= 1'b0;
            drop_valid    <= 1'b0;
        end else begin
            q_push  <= 1'b0;
            cpl_pop <= apb_wr && (addr == A_CPL_POP) && pwdata[0] && cpl_valid;

            /* saturating event counters */
            if (evt_isp_ovf   && cnt_isp_ovf   != '1) cnt_isp_ovf   <= cnt_isp_ovf   + 1'b1;
            if (evt_frame_err && cnt_frame_err != '1) cnt_frame_err <= cnt_frame_err + 1'b1;
            if (evt_bus_err   && cnt_bus_err   != '1) cnt_bus_err   <= cnt_bus_err   + 1'b1;
            if (stale_evt     && cnt_stale     != '1) cnt_stale     <= cnt_stale     + 1'b1;
            if (push_bad      && cnt_invalid   != '1) cnt_invalid   <= cnt_invalid   + 1'b1;

            if (apb_wr) begin
                case (addr)
                    A_CTRL: begin
                        enable_r     <= pwdata[0];
                        cap_enable_r <= pwdata[1];
                    end
                    A_IRQ_EN:    irq_en_r   <= pwdata[7:0];
                    A_PAD_VAL:   pad_val_r  <= pwdata[7:0];
                    A_IBUF_N:    ibuf_n_r   <= pwdata[3:0];
                    A_ROI_POS: begin
                        roi_x_r <= pwdata[11:0];
                        roi_y_r <= pwdata[27:16];
                    end
                    A_ROI_DIM: begin
                        roi_w_r <= pwdata[7:0];
                        roi_h_r <= pwdata[23:16];
                    end
                    A_ROI_ID: begin
                        roi_id_r   <= pwdata[7:0];
                        frame_id_r <= pwdata[15:8];
                        dec_r      <= pwdata[17:16];
                    end
                    default: ;
                endcase
            end

            /* push: capture the descriptor at the time of the write, after the check */
            if (push_ok) begin
                q_desc <= staged;
                q_push <= 1'b1;
            end

            /* last dropped ROI (an APB push and a scheduler drop never meet in
             * the same cycle in practice; if they do, the INVALID ROI is kept) */
            if (push_bad) begin
                drop_roi_id   <= staged.roi_id;
                drop_frame_id <= staged.frame_id;
                drop_reason   <= 1'b1;
                drop_valid    <= 1'b1;
            end else if (stale_evt) begin
                drop_roi_id   <= stale_roi_id;
                drop_frame_id <= stale_frame_id;
                drop_reason   <= 1'b0;
                drop_valid    <= 1'b1;
            end

            /* sticky flags: a new event wins over a W1C clear in the same cycle */
            st_done  <= hw_done    | (st_done  & ~(w1c & pwdata[1]));
            st_ovf   <= q_overflow | (st_ovf   & ~(w1c & pwdata[4]));
            st_inv   <= push_bad   | (st_inv   & ~(w1c & pwdata[5]));
            st_stale <= stale_evt  | (st_stale & ~(w1c & pwdata[6]));
        end
    end

    /* ---------------- read mux ---------------- */
    always_comb begin
        prdata = 32'h0;
        if (psel && !pwrite) begin
            case (addr)
                A_CTRL:      prdata = {30'b0, cap_enable_r, enable_r};
                A_STATUS:    prdata = {11'b0, (5)'(cpl_count), 3'b0, (5)'(q_count), cpl_valid, st_stale,
                                       st_inv, st_ovf, q_empty, q_full, st_done, hw_busy};
                A_IRQ_EN:    prdata = {24'b0, irq_en_r};
                A_PAD_VAL:   prdata = {24'b0, pad_val_r};
                A_CAP:       prdata = {VERSION, 8'(ROI_QUEUE_DEPTH), 8'(ROI_MAX_DIM), 8'(ROI_MIN_DIM)};
                A_IBUF_N:    prdata = {28'b0, ibuf_n_r};
                A_ROI_POS:   prdata = {4'b0, roi_y_r, 4'b0, roi_x_r};
                A_ROI_DIM:   prdata = {8'b0, roi_h_r, 8'b0, roi_w_r};
                A_ROI_ID:    prdata = {14'b0, dec_r, frame_id_r, roi_id_r};
                A_CPL_ID:    prdata = {cpl_valid, 13'b0, cpl_head.status, cpl_head.frame_id, cpl_head.roi_id};
                A_CPL_BDDR:  prdata = {12'b0, cpl_head.bytes_ddr};
                A_CPL_BSTR:  prdata = {16'b0, cpl_head.bytes_stream};
                A_FRAME_ST:  prdata = {23'b0, fb_latest_valid, fb_latest_fid};
                A_FRAME_C0:  prdata = {fb_cnt_aborted, fb_cnt_committed};
                A_FRAME_C1:  prdata = {fb_cnt_denied, fb_cnt_recycled};
                A_ERR_CNT:   prdata = {cnt_frame_err, cnt_isp_ovf};
                A_BUSERR:    prdata = {16'b0, cnt_bus_err};
                A_DROP_CNT:  prdata = {cnt_invalid, cnt_stale};
                A_DROP_LAST: prdata = {drop_valid, 14'b0, drop_reason, drop_frame_id, drop_roi_id};
                default:     prdata = 32'h0;
            endcase
        end
    end

    assign cfg_enable     = enable_r;
    assign cfg_cap_enable = cap_enable_r;
    assign cfg_pad_val    = pad_val_r;
    assign cfg_ibuf_n     = ibuf_n_r;

    /* interrupt = any enabled sticky flag, or a completion waiting */
    assign irq = (st_done & irq_en_r[1]) | (st_ovf & irq_en_r[4]) | (st_inv & irq_en_r[5]) |
                 (st_stale & irq_en_r[6]) | (cpl_valid & irq_en_r[7]);

endmodule
