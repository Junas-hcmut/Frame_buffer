`timescale 1ns / 1ps

// tb_fbm_pingpong - frame buffer manager against a reference model, 2 x 70,000 frames plus random operations
module tb_fbm_pingpong;
    import u02_pkg::*;

    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = ~clk;

    logic        alloc_req = 0, alloc_ok;
    fb_idx_t     alloc_idx;
    logic [7:0]  alloc_fid;
    logic        commit_evt = 0, abort_evt = 0;
    fb_idx_t     commit_idx = 0, abort_idx = 0;
    logic [7:0]  lookup_fid = 0;
    logic        lookup_hit;
    fb_idx_t     lookup_idx;
    logic        acq_req = 0, rel_evt = 0;
    fb_idx_t     rel_idx = 0;
    logic [7:0]  latest_fid;
    logic        latest_valid;
    logic [15:0] cnt_committed, cnt_aborted, cnt_recycled, cnt_denied;

    frame_buf_mgr dut (.*);

    int m_st  [NUM_FB];          // 0 FREE, 1 WRITING, 2 READY, 3 READING
    int m_rc  [NUM_FB];
    longint m_seq [NUM_FB];
    longint seq_cnt;

    int errors, n_alloc, first_err_frame;

    function automatic int exp_alloc();
        int best;
        best = -1;
        for (int i = 0; i < NUM_FB; i++) if (m_st[i] == 0) return i;
        for (int i = 0; i < NUM_FB; i++)
            if (m_st[i] == 2 && m_rc[i] == 0 && (best < 0 || m_seq[i] < m_seq[best])) best = i;
        return best;
    endfunction

    task automatic step(); @(posedge clk); #1; endtask

    task automatic do_alloc(output int idx);
        int e;
        e = exp_alloc();
        alloc_req = 1;
        #0;
        #1;
        if ((e < 0) != !alloc_ok || (alloc_ok && int'(alloc_idx) != e)) begin
            errors++;
            if (first_err_frame < 0) first_err_frame = n_alloc;
            if (errors <= 5)
                $display("  ERROR alloc %0d: DUT chose idx=%0d (ok=%0b), expected idx=%0d | st=[%0d %0d] seq=[%0d %0d]",
                         n_alloc, alloc_idx, alloc_ok, e, m_st[0], m_st[1], m_seq[0], m_seq[1]);
        end
        idx = alloc_ok ? int'(alloc_idx) : -1;
        n_alloc++;
        step();
        alloc_req = 0;
        if (idx >= 0) m_st[idx] = 1;
    endtask

    task automatic do_commit(input int idx);
        commit_evt = 1; commit_idx = fb_idx_t'(idx);
        step();
        commit_evt = 0;
        m_st[idx]  = 2;
        m_seq[idx] = seq_cnt++;
    endtask

    task automatic do_abort(input int idx);
        abort_evt = 1; abort_idx = fb_idx_t'(idx);
        step();
        abort_evt = 0;
        m_st[idx] = 0;
    endtask

    task automatic do_acquire(input logic [7:0] f, output int idx);
        lookup_fid = f;
        acq_req    = 1;
        #1;
        idx = lookup_hit ? int'(lookup_idx) : -1;
        step();
        acq_req = 0;
        if (idx >= 0) begin m_st[idx] = 3; m_rc[idx]++; end
    endtask

    task automatic do_release(input int idx);
        rel_evt = 1; rel_idx = fb_idx_t'(idx);
        step();
        rel_evt = 0;
        if (m_rc[idx] > 0) begin
            m_rc[idx]--;
            if (m_rc[idx] == 0) m_st[idx] = 2;
        end
    endtask

    task automatic run_frames(input int n);
        int idx;
        for (int k = 0; k < n; k++) begin
            do_alloc(idx);
            if (idx >= 0) do_commit(idx);
        end
    endtask

    initial begin
        int idx, pin_idx, e0;
        logic [7:0] pin_fid;
        errors = 0; n_alloc = 0; seq_cnt = 0; first_err_frame = -1;
        for (int i = 0; i < NUM_FB; i++) begin m_st[i] = 0; m_rc[i] = 0; m_seq[i] = 0; end
        repeat (3) step();
        rst_n = 1;
        step();

        // phase 1
        run_frames(70000);
        $display("Phase 1: %0d frames, cnt_committed=%0d (16 bits), errors=%0d, first error at alloc %0d",
                 seq_cnt, cnt_committed, errors, first_err_frame);

        e0 = errors;
        pin_fid = latest_fid;
        do_acquire(pin_fid, pin_idx);
        if (pin_idx < 0) begin $display("Phase 2: cannot acquire the newest frame"); errors++; end
        run_frames(70000);
        do_release(pin_idx);
        do_alloc(idx);
        if (idx != pin_idx) $display("Phase 2: recycled idx=%0d, expected idx=%0d", idx, pin_idx);
        if (idx >= 0) do_commit(idx);
        $display("Phase 2: new errors=%0d", errors - e0);

        e0 = errors;
        begin
            int wr_idx, rd_list [$];
            wr_idx = -1;
            for (int k = 0; k < 50000; k++) begin
                int r;
                r = $urandom % 100;
                if (wr_idx < 0 && r < 30) begin
                    do_alloc(wr_idx);
                end else if (wr_idx >= 0 && r < 45) begin
                    if (($urandom % 10) == 0) do_abort(wr_idx); else do_commit(wr_idx);
                    wr_idx = -1;
                end else if (r < 70 && latest_valid && rd_list.size() < 1) begin
                    do_acquire(latest_fid, idx);
                    if (idx >= 0) rd_list.push_back(idx);
                end else if (rd_list.size() > 0) begin
                    do_release(rd_list.pop_front());
                end else begin
                    step();
                end
            end
        end
        $display("Phase 3: new errors=%0d", errors - e0);

        $display("Counters: committed=%0d aborted=%0d recycled=%0d denied=%0d (16 bits)", cnt_committed, cnt_aborted, cnt_recycled, cnt_denied);
        if (errors == 0) $display("==== tb_fbm_pingpong: PASS ====");
        else             $display("==== tb_fbm_pingpong: FAIL (%0d errors) ====", errors);
        $finish;
    end
endmodule
