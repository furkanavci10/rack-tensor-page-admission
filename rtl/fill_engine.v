// Fill engine: receives fill words, persists them into the two physical
// single-port banks (reverse offset drain), then proves a page by reading
// every word back out of the actual SRAM and checking IEEE CRC32. Grant only
// happens on a full match against the CRC carried by fill_end.
//
// Two explicit verification contexts (scalar registers, muxed by a one-bit
// head) let a second fill be collected while the first drains/proves, without
// any variable-indexed storage array, so the design simulates and synthesizes
// identically.
//
// Order facts kept distinct:
//   (1) word received at the input, (2) last physical write accepted by SRAM,
//   (3) page proven by real SRAM readback. fill_end may precede (2).
module fill_engine (
    input  logic        clk,
    input  logic        rst,

    input  logic [15:0] f_ticket,
    input  logic [2:0]  f_offset,
    input  logic [63:0] f_data,
    input  logic        f_valid,
    output logic        f_ready,
    input  logic        f_end,
    input  logic [31:0] f_crc,
    input  logic [7:0]  f_segmap,

    input  logic [4:0]  start_slot,
    input  logic        start_valid,
    input  logic        start_bank,
    output logic        start_ready,
    input  logic [7:0]  start_generation,
    input  logic [4:0]  start_logpage,

    output logic [4:0]  done_slot,
    output logic        done_valid,
    output logic        done_grant,
    output logic [31:0] done_crc_actual,
    input  logic        done_ready,

    output logic        maint_active,
    output logic        maint_bank,
    input  logic        maint_permit,
    output logic [4:0]  dbg_state,

    output logic        b0_en, b0_we,
    output logic [7:0]  b0_addr,
    output logic [63:0] b0_wdata,
    input  logic [63:0] b0_q,
    output logic        b1_en, b1_we,
    output logic [7:0]  b1_addr,
    output logic [63:0] b1_wdata,
    input  logic [63:0] b1_q
);
    typedef enum logic [2:0] {
        S_IDLE, S_COLLECT, S_SEALED, S_WAITWIN, S_VERIFY, S_DONE
    } state_t;

    // Active collecting context (not yet committed).
    logic        coll_on, coll_bad, coll_bank;
    logic [4:0]  coll_slot;
    logic [7:0]  coll_gen, coll_seg, coll_recv;
    logic [4:0]  coll_log;
    logic [31:0] coll_crc;
    logic [63:0] coll_buf0, coll_buf1, coll_buf2, coll_buf3;
    logic [63:0] coll_buf4, coll_buf5, coll_buf6, coll_buf7;
    state_t      state;

    // Two queued verification contexts.
    logic        q_used0, q_used1;
    logic        q_sealed0, q_sealed1;
    logic        q_allwr0, q_allwr1;
    logic        q_bad0, q_bad1;
    logic        q_bank0, q_bank1;
    logic [4:0]  q_slot0, q_slot1;
    logic [7:0]  q_recv0, q_recv1;
    logic [7:0]  q_written0, q_written1;
    logic [31:0] q_crc0, q_crc1;
    logic [7:0]  q_seg0, q_seg1;
    // Two queued contexts, each with eight explicit scalar word registers.
    logic [63:0] q0_b0, q0_b1, q0_b2, q0_b3, q0_b4, q0_b5, q0_b6, q0_b7;
    logic [63:0] q1_b0, q1_b1, q1_b2, q1_b3, q1_b4, q1_b5, q1_b6, q1_b7;
    logic        head;                 // context being drained/verified
    logic        tail;                 // next free context slot
    logic        q_full;

    // ---- Head context mux: explicit continuous-assignment ternaries -------
    logic        h_used, h_sealed, h_allwr, h_bad, h_bank;
    logic [4:0]  h_slot;
    logic [7:0]  h_recv, h_written;
    logic [31:0] h_crc;
    logic [63:0] h_buf0, h_buf1, h_buf2, h_buf3, h_buf4, h_buf5, h_buf6, h_buf7;
    assign h_used    = head ? q_used1    : q_used0;
    assign h_sealed  = head ? q_sealed1  : q_sealed0;
    assign h_allwr   = head ? q_allwr1   : q_allwr0;
    assign h_bad     = head ? q_bad1     : q_bad0;
    assign h_bank    = head ? q_bank1    : q_bank0;
    assign h_slot    = head ? q_slot1    : q_slot0;
    assign h_recv    = head ? q_recv1    : q_recv0;
    assign h_written = head ? q_written1 : q_written0;
    assign h_crc     = head ? q_crc1     : q_crc0;
    assign h_buf0    = head ? q1_b0 : q0_b0;
    assign h_buf1    = head ? q1_b1 : q0_b1;
    assign h_buf2    = head ? q1_b2 : q0_b2;
    assign h_buf3    = head ? q1_b3 : q0_b3;
    assign h_buf4    = head ? q1_b4 : q0_b4;
    assign h_buf5    = head ? q1_b5 : q0_b5;
    assign h_buf6    = head ? q1_b6 : q0_b6;
    assign h_buf7    = head ? q1_b7 : q0_b7;

    // Sliding 12-cycle accept envelope: a scalar shift register where each
    // bit records one accepted word; the count is a pure combinational
    // popcount with no variable-indexed array.
    logic [11:0] accept_sr;
    logic [3:0]  accept_count12;
    always_comb begin
        accept_count12 = accept_sr[0] + accept_sr[1] + accept_sr[2] +
                         accept_sr[3] + accept_sr[4] + accept_sr[5] +
                         accept_sr[6] + accept_sr[7] + accept_sr[8] +
                         accept_sr[9] + accept_sr[10] + accept_sr[11];
    end

    // Maintenance window: 24 active cycles out of every 128.
    logic [6:0] win_timer;
    logic [4:0] win_left;
    always_ff @(posedge clk) begin
        if (rst) begin win_timer <= 7'd0; win_left <= 5'd0; end
        else if (win_left != 5'd0) win_left <= win_left - 5'd1;
        else if (win_timer == 7'd103) begin
            win_left <= 5'd23; win_timer <= 7'd0;
        end else win_timer <= win_timer + 7'd1;
    end
    assign maint_active = (win_left != 5'd0);
    assign maint_bank   = h_bank;

    logic [2:0] v_off, v_phase;
    logic [31:0] v_crc;
    logic [7:0] v_persist;
    logic       v_match;

    function automatic [31:0] crc_word(input [31:0] acc, input [63:0] w);
        reg [31:0] x; integer b, k;
        begin
            x = acc;
            for (b = 0; b < 8; b++) begin
                x = x ^ {24'd0, w[b*8 +: 8]};
                for (k = 0; k < 8; k++)
                    x = (x >> 1) ^ (x[0] ? 32'hEDB88320 : 32'd0);
            end
            crc_word = x;
        end
    endfunction

    // Highest pending offset for reverse-order drain, with pure bit priority
    // built from continuous assignments (no combinational always block).
    logic [7:0]  pending_mask;
    logic        do_write;
    logic [2:0]  wr_off;
    wire         drain_ok = h_used && !maint_active &&
                            (pending_mask != 8'd0);
    assign pending_mask = h_recv & ~h_written;
    always @(*) begin
        wr_off = 3'd0;
        if (pending_mask[7])      wr_off = 3'd7;
        else if (pending_mask[6]) wr_off = 3'd6;
        else if (pending_mask[5]) wr_off = 3'd5;
        else if (pending_mask[4]) wr_off = 3'd4;
        else if (pending_mask[3]) wr_off = 3'd3;
        else if (pending_mask[2]) wr_off = 3'd2;
        else if (pending_mask[1]) wr_off = 3'd1;
        else                     wr_off = 3'd0;
    end
    assign do_write = drain_ok;

    wire do_vread = maint_active && h_used && h_sealed && h_allwr &&
                    (state == S_VERIFY) && (v_phase == 1'b0) && maint_permit;

    wire in_beat = f_valid && f_ready && coll_on;
    wire in_end  = in_beat && f_end;
    assign f_ready     = !rst && coll_on && (accept_count12 < 4'd4);
    assign start_ready = !rst && !coll_on && !q_full;

    // Constant-index mux of the word selected for the current reverse write.
    logic [63:0] h_wr_word;
    always_comb begin
        case (wr_off)
            3'd0: h_wr_word = h_buf0;
            3'd1: h_wr_word = h_buf1;
            3'd2: h_wr_word = h_buf2;
            3'd3: h_wr_word = h_buf3;
            3'd4: h_wr_word = h_buf4;
            3'd5: h_wr_word = h_buf5;
            3'd6: h_wr_word = h_buf6;
            default: h_wr_word = h_buf7;
        endcase
    end

    // SRAM steering.
    always_comb begin
        b0_en=1'b0; b0_we=1'b0; b0_addr=8'd0; b0_wdata=64'd0;
        b1_en=1'b0; b1_we=1'b0; b1_addr=8'd0; b1_wdata=64'd0;
        if (do_write) begin
            if (h_bank == 1'b0) begin
                b0_en=1'b1; b0_we=1'b1; b0_addr={h_slot,wr_off}; b0_wdata=h_wr_word;
            end else begin
                b1_en=1'b1; b1_we=1'b1; b1_addr={h_slot,wr_off}; b1_wdata=h_wr_word;
            end
        end else if (do_vread) begin
            if (h_bank == 1'b0) begin b0_en=1'b1; b0_addr={h_slot,v_off}; end
            else begin b1_en=1'b1; b1_addr={h_slot,v_off}; end
        end
    end

    integer i;
    // Collecting buffer indexed only by the constant f_offset via explicit mux.
    logic [63:0] coll_buf [0:7];
    assign coll_buf[0]=coll_buf0; assign coll_buf[1]=coll_buf1;
    assign coll_buf[2]=coll_buf2; assign coll_buf[3]=coll_buf3;
    assign coll_buf[4]=coll_buf4; assign coll_buf[5]=coll_buf5;
    assign coll_buf[6]=coll_buf6; assign coll_buf[7]=coll_buf7;

    // One-hot write enable for the incoming word: explicit decode, no
    // variable-indexed array write inside a combinational block.
    logic [7:0] coll_be;
    always_comb begin
        coll_be = 8'd0;
        if (in_beat) begin
            case (f_offset)
                3'd0: coll_be = 8'h01;
                3'd1: coll_be = 8'h02;
                3'd2: coll_be = 8'h04;
                3'd3: coll_be = 8'h08;
                3'd4: coll_be = 8'h10;
                3'd5: coll_be = 8'h20;
                3'd6: coll_be = 8'h40;
                default: coll_be = 8'h80;
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            accept_sr<=12'd0;
            coll_on<=1'b0; coll_bad<=1'b0; coll_recv<=8'd0; state<=S_IDLE;
            head<=1'b0; tail<=1'b0; q_full<=1'b0;
            q_used0<=1'b0; q_used1<=1'b0;
            q_sealed0<=1'b0; q_sealed1<=1'b0;
            q_allwr0<=1'b0; q_allwr1<=1'b0;
            q_bad0<=1'b0; q_bad1<=1'b0;
            q_bank0<=1'b0; q_bank1<=1'b0;
            q_slot0<=5'd0; q_slot1<=5'd0;
            q_recv0<=8'd0; q_recv1<=8'd0;
            q_written0<=8'd0; q_written1<=8'd0;
            q_crc0<=32'd0; q_crc1<=32'd0;
            q_seg0<=8'd0; q_seg1<=8'd0;
            q0_b0<=64'd0; q0_b1<=64'd0; q0_b2<=64'd0; q0_b3<=64'd0;
            q0_b4<=64'd0; q0_b5<=64'd0; q0_b6<=64'd0; q0_b7<=64'd0;
            q1_b0<=64'd0; q1_b1<=64'd0; q1_b2<=64'd0; q1_b3<=64'd0;
            q1_b4<=64'd0; q1_b5<=64'd0; q1_b6<=64'd0; q1_b7<=64'd0;
            coll_buf0<=64'd0; coll_buf1<=64'd0; coll_buf2<=64'd0; coll_buf3<=64'd0;
            coll_buf4<=64'd0; coll_buf5<=64'd0; coll_buf6<=64'd0; coll_buf7<=64'd0;
            coll_crc<=32'd0;
            v_off<=3'd0; v_phase<=1'b0; v_crc<=32'hFFFFFFFF;
            v_persist<=8'd0; v_match<=1'b0;
            done_valid<=1'b0; done_slot<=5'd0; done_grant<=1'b0;
            done_crc_actual<=32'd0;
        end else begin
            accept_sr <= {accept_sr[10:0], in_beat};
            if (done_valid && done_ready) done_valid <= 1'b0;

            // ---- Open a collecting context --------------------------------
            if (start_valid && start_ready) begin
                coll_on<=1'b1; coll_bad<=1'b0; coll_bank<=start_bank;
                coll_slot<=start_slot; coll_gen<=start_generation;
                coll_log<=start_logpage; coll_seg<=8'd0; coll_recv<=8'd0;
                coll_crc<=32'd0; state<=S_COLLECT;
            end

            // ---- Collect words via constant-index enables -----------------
            if (in_beat) begin
                if (coll_be[0]) begin if (coll_recv[0] && coll_buf0 != f_data) coll_bad<=1'b1; coll_recv[0]<=1'b1; end
                if (coll_be[1]) begin if (coll_recv[1] && coll_buf1 != f_data) coll_bad<=1'b1; coll_recv[1]<=1'b1; end
                if (coll_be[2]) begin if (coll_recv[2] && coll_buf2 != f_data) coll_bad<=1'b1; coll_recv[2]<=1'b1; end
                if (coll_be[3]) begin if (coll_recv[3] && coll_buf3 != f_data) coll_bad<=1'b1; coll_recv[3]<=1'b1; end
                if (coll_be[4]) begin if (coll_recv[4] && coll_buf4 != f_data) coll_bad<=1'b1; coll_recv[4]<=1'b1; end
                if (coll_be[5]) begin if (coll_recv[5] && coll_buf5 != f_data) coll_bad<=1'b1; coll_recv[5]<=1'b1; end
                if (coll_be[6]) begin if (coll_recv[6] && coll_buf6 != f_data) coll_bad<=1'b1; coll_recv[6]<=1'b1; end
                if (coll_be[7]) begin if (coll_recv[7] && coll_buf7 != f_data) coll_bad<=1'b1; coll_recv[7]<=1'b1; end
                if (coll_be[0]) coll_buf0<=f_data;
                if (coll_be[1]) coll_buf1<=f_data;
                if (coll_be[2]) coll_buf2<=f_data;
                if (coll_be[3]) coll_buf3<=f_data;
                if (coll_be[4]) coll_buf4<=f_data;
                if (coll_be[5]) coll_buf5<=f_data;
                if (coll_be[6]) coll_buf6<=f_data;
                if (coll_be[7]) coll_buf7<=f_data;
            end

            // ---- Commit to the free (tail) queued context ----------------
            if (in_end) begin
                coll_on<=1'b0; q_full<=1'b1; state<=S_SEALED;
                if (!tail) begin
                    q_used0<=1'b1; q_sealed0<=1'b1; q_allwr0<=1'b0;
                    q_bank0<=coll_bank; q_slot0<=coll_slot; q_recv0<=coll_recv|(8'd1<<f_offset);
                    q_written0<=8'd0; q_crc0<=f_crc; q_seg0<=f_segmap;
                    q_bad0<=coll_bad || ((coll_recv|(8'd1<<f_offset))!=8'hFF);
                    q0_b0<=coll_be[0]?f_data:coll_buf0;
                    q0_b1<=coll_be[1]?f_data:coll_buf1;
                    q0_b2<=coll_be[2]?f_data:coll_buf2;
                    q0_b3<=coll_be[3]?f_data:coll_buf3;
                    q0_b4<=coll_be[4]?f_data:coll_buf4;
                    q0_b5<=coll_be[5]?f_data:coll_buf5;
                    q0_b6<=coll_be[6]?f_data:coll_buf6;
                    q0_b7<=coll_be[7]?f_data:coll_buf7;
                end else begin
                    q_used1<=1'b1; q_sealed1<=1'b1; q_allwr1<=1'b0;
                    q_bank1<=coll_bank; q_slot1<=coll_slot; q_recv1<=coll_recv|(8'd1<<f_offset);
                    q_written1<=8'd0; q_crc1<=f_crc; q_seg1<=f_segmap;
                    q_bad1<=coll_bad || ((coll_recv|(8'd1<<f_offset))!=8'hFF);
                    q1_b0<=coll_be[0]?f_data:coll_buf0;
                    q1_b1<=coll_be[1]?f_data:coll_buf1;
                    q1_b2<=coll_be[2]?f_data:coll_buf2;
                    q1_b3<=coll_be[3]?f_data:coll_buf3;
                    q1_b4<=coll_be[4]?f_data:coll_buf4;
                    q1_b5<=coll_be[5]?f_data:coll_buf5;
                    q1_b6<=coll_be[6]?f_data:coll_buf6;
                    q1_b7<=coll_be[7]?f_data:coll_buf7;
                end
                tail <= ~tail;
            end

            // ---- Head reverse-order writes (whole-vector bit set) --------
            if (do_write) begin
                if (head==1'b0)
                    q_written0 <= q_written0 | (8'd1 << wr_off);
                else
                    q_written1 <= q_written1 | (8'd1 << wr_off);
                if ((h_recv & ~(h_written | (8'd1<<wr_off)))==8'd0) begin
                    if (head==1'b0) q_allwr0<=1'b1; else q_allwr1<=1'b1;
                end
            end

            // ---- Head verification FSM -----------------------------------
            if (h_used) begin
                case (state)
                    S_IDLE, S_COLLECT: ;
                    S_SEALED: begin
                        if (h_bad) state<=S_DONE;
                        else if (h_allwr) state<=S_WAITWIN;
                    end
                    S_WAITWIN: if (maint_active && maint_permit) begin
                        state<=S_VERIFY; v_off<=3'd0; v_phase<=1'b0;
                        v_crc<=32'hFFFFFFFF; v_persist<=8'd0; v_match<=1'b0;
                    end
                    S_VERIFY: begin
                        if (v_phase==1'b0) begin
                            if (maint_active && maint_permit) v_phase<=1'b1;
                        end else begin
                            v_crc<=crc_word(v_crc, h_bank?b1_q:b0_q);
                            v_persist <= v_persist | (8'd1 << v_off);
                            if (v_off==3'd7) begin
                                v_match<=(~crc_word(v_crc,h_bank?b1_q:b0_q)==h_crc);
                                state<=S_DONE; v_phase<=1'b0;
                            end else begin v_off<=v_off+3'd1; v_phase<=1'b0; end
                        end
                    end
                    S_DONE: if (!done_valid) begin
                        done_valid<=1'b1; done_slot<=h_slot;
                        done_grant<=!h_bad && (h_recv==8'hFF) && h_allwr &&
                                    (v_persist==8'hFF) && v_match;
                        done_crc_actual<=~v_crc;
                        if (head==1'b0) q_used0<=1'b0; else q_used1<=1'b0;
                        head<=~head; q_full<=1'b0; state<=S_IDLE;
                        v_crc<=32'hFFFFFFFF; v_off<=3'd0;
                        v_persist<=8'd0; v_match<=1'b0;
                    end
                    default: state<=S_IDLE;
                endcase
            end
        end
    end

    assign dbg_state = {2'd0, state};
endmodule
