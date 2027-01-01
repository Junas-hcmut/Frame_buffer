`timescale 1ns/1ps

// u01_model - NPU input model: checks the packet, computes for 200 + 7*W*H cycles, returns a credit
module u01_model #(
    parameter int IBUF_N        = 1,
    parameter int CYC_PER_PIXEL = 7,
    parameter int CYC_FIXED     = 200,
    parameter int TREADY_MODE   = 0,
    parameter int TREADY_PCT    = 70,
    parameter int BURST_ON      = 40,
    parameter int BURST_OFF     = 10,
    parameter bit DUMP          = 0,
    parameter bit VERBOSE       = 1
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        s_axis_tvalid,
    output logic        s_axis_tready,
    input  logic [63:0] s_axis_tdata,
    input  logic [7:0]  s_axis_tkeep,
    input  logic        s_axis_tlast,
    input  logic [0:0]  s_axis_tuser,
    output logic        u01_ibuf_release,
    output int          roi_recv,
    output int          roi_done,
    output int          errors
);
    // +U01_IBUF_N=n +U01_CPP=n +U01_FIXED=n +U01_TREADY=0|1|2 +U01_PCT=n +U01_DUMP +U01_QUIET
    int  ibuf_n = IBUF_N, cpp = CYC_PER_PIXEL, cfix = CYC_FIXED, tmode = TREADY_MODE, tpct = TREADY_PCT;
    bit  dump = DUMP, verbose = VERBOSE;
    initial begin
        if ($value$plusargs("U01_IBUF_N=%d", ibuf_n)) ;
        if ($value$plusargs("U01_CPP=%d",    cpp))    ;
        if ($value$plusargs("U01_FIXED=%d",  cfix))   ;
        if ($value$plusargs("U01_TREADY=%d", tmode))  ;
        if ($value$plusargs("U01_PCT=%d",    tpct))   ;
        if ($test$plusargs("U01_DUMP"))  dump = 1;
        if ($test$plusargs("U01_QUIET")) verbose = 0;
        $display("U01_MODEL: IBUF_N=%0d, compute = %0d + W*H*%0d cycles, TREADY_MODE=%0d", ibuf_n, cfix, cpp, tmode);
    end

    typedef struct { int w, h, dl, fid, rid; bit has_pad; int nbytes; int t_hdr, t_last; } roi_t;
    roi_t   cur;
    bit     in_pkt;
    int     free_bufs;
    roi_t   compq[$];
    int     comp_left;
    int     cyc;
    logic [7:0] bytes[$];
    int     fd;
    int     nerr = 0;
    assign  errors = nerr;

    function automatic void err(input string s);
        nerr++;
        if (nerr <= 20) $display("[%0t] U01_MODEL ERR: %s", $time, s);
    endfunction

    // TREADY
    logic rdy_pol;
    int   bcnt;
    always @(posedge clk) begin
        if (!rst_n) begin rdy_pol <= 1; bcnt <= 0; end
        else case (tmode)
            1: rdy_pol <= ($urandom_range(0, 99) < tpct);
            2: begin bcnt <= (bcnt + 1) % (BURST_ON + BURST_OFF); rdy_pol <= (bcnt < BURST_ON); end
            default: rdy_pol <= 1;
        endcase
    end
    assign s_axis_tready = rst_n && rdy_pol;

    logic        st_q; logic [63:0] d_q; logic [7:0] k_q; logic l_q, u_q;
    always @(posedge clk) if (rst_n) begin
        if (st_q && (!s_axis_tvalid || s_axis_tdata !== d_q || s_axis_tkeep !== k_q ||
                     s_axis_tlast !== l_q || s_axis_tuser[0] !== u_q))
            err("AXIS changed while stalled (TVALID=1, TREADY=0)");
        st_q <= s_axis_tvalid && !s_axis_tready;
        d_q <= s_axis_tdata; k_q <= s_axis_tkeep; l_q <= s_axis_tlast; u_q <= s_axis_tuser[0];
    end else st_q <= 0;

    always @(posedge clk) begin
        if (!rst_n) begin
            in_pkt <= 0; free_bufs <= ibuf_n; comp_left <= -1; cyc <= 0;
            u01_ibuf_release <= 0; roi_recv <= 0; roi_done <= 0;
            compq.delete(); bytes.delete();
        end else begin
            cyc <= cyc + 1;
            u01_ibuf_release <= 0;

            if (s_axis_tvalid && s_axis_tready) begin
                if (!in_pkt) begin
                    // header
                    if (!s_axis_tuser[0]) err("first beat without TUSER");
                    if (s_axis_tkeep != 8'hFF || s_axis_tlast) err("wrong TKEEP/TLAST on the header");
                    if (s_axis_tdata[63:56] != 8'hA5) err($sformatf("magic = %h", s_axis_tdata[63:56]));
                    cur.w   = int'(s_axis_tdata[15:0]);  cur.h   = int'(s_axis_tdata[31:16]);
                    cur.rid = int'(s_axis_tdata[39:32]); cur.fid = int'(s_axis_tdata[47:40]);
                    cur.has_pad = s_axis_tdata[48];      cur.dl  = int'(s_axis_tdata[50:49]);
                    cur.nbytes = 0; cur.t_hdr = cyc;
                    if (cur.w < 16 || cur.w > 128 || cur.h < 16 || cur.h > 128 || cur.dl > 2)
                        err($sformatf("header out of range: W=%0d H=%0d dl=%0d", cur.w, cur.h, cur.dl));
                    if (free_bufs == 0) err("packet sent while the NPU has no free buffer (credit error)");
                    free_bufs <= (free_bufs > 0) ? free_bufs - 1 : 0;
                    bytes.delete();
                    in_pkt <= 1;
                end else begin
                    // payload
                    if (s_axis_tuser[0]) err("TUSER on a payload beat");
                    if (!s_axis_tlast && s_axis_tkeep != 8'hFF) err("TKEEP != FF in a middle beat");
                    for (int k = 0; k < 8; k++) if (s_axis_tkeep[k]) bytes.push_back(s_axis_tdata[k*8 +: 8]);
                    if (s_axis_tlast) begin
                        cur.nbytes = bytes.size(); cur.t_last = cyc;
                        if (cur.nbytes != cur.w * cur.h * 3)
                            err($sformatf("ROI %0d: received %0d B, header says %0d B", cur.rid, cur.nbytes, cur.w * cur.h * 3));
                        if (dump) begin
                            fd = $fopen($sformatf("roi_f%0d_id%0d_%0dx%0d.hex", cur.fid, cur.rid, cur.w, cur.h), "w");
                            foreach (bytes[i]) $fdisplay(fd, "%02h", bytes[i]);
                            $fclose(fd);
                        end
                        compq.push_back(cur);
                        roi_recv <= roi_recv + 1;
                        in_pkt <= 0;
                        if (verbose) $display("[%0t] U01_MODEL got ROI id=%0d fid=%0d %0dx%0d dec=%0d pad=%0d (%0d beat cycles)",
                                              $time, cur.rid, cur.fid, cur.w, cur.h, 1 << cur.dl, cur.has_pad, cyc - cur.t_hdr + 1);
                    end
                end
            end
            if (comp_left < 0 && compq.size() > 0)
                comp_left <= cfix + compq[0].w * compq[0].h * cpp;
            else if (comp_left > 0)
                comp_left <= comp_left - 1;
            else if (comp_left == 0) begin
                roi_t r; r = compq.pop_front();
                u01_ibuf_release <= 1;
                free_bufs <= free_bufs + 1 - ((s_axis_tvalid && s_axis_tready && !in_pkt) ? 1 : 0);
                roi_done <= roi_done + 1;
                comp_left <= -1;
                if (verbose) $display("[%0t] U01_MODEL finished ROI id=%0d -> ibuf_release", $time, r.rid);
            end
        end
    end
endmodule
