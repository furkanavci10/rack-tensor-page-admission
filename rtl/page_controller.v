// Top-level page read controller.
// Integrates the two 256x64 single-port physical banks, the fill engine
// (reverse-order writes + real readback CRC proof), the page directory
// (32 resident slots, generations, holds, revision), the two-port read engine
// and the 32-byte register-frame control link.
//
// Bank arbitration:
//   * outside a maintenance window the read engine owns both banks for
//     delivery fetches and the fill engine uses a bank only when no read fetch
//     is issued to it that cycle;
//   * during the 24-cycle verification window the fill engine owns the target
//     bank and readers are parked (maint_permit); the other bank keeps serving.
module page_controller (
    input  logic        clk,
    input  logic        rst,
    input  logic        link_up,

    // Fill input.
    input  logic [15:0] fill_ticket,
    input  logic [2:0]  fill_offset,
    input  logic [63:0] fill_data,
    input  logic        fill_valid,
    output logic        fill_ready,
    input  logic        fill_end,
    input  logic [31:0] fill_crc,
    input  logic [7:0]  fill_segmap,

    // Two read delivery ports (32-bit halves).
    output logic [31:0] outA_data, output logic outA_valid, input logic outA_ready,
    output logic [31:0] outB_data, output logic outB_valid, input logic outB_ready,
    output logic        outA_op, outB_op,
    output logic        outA_hi, outB_hi,
    output logic        outA_last, outB_last,

    // Control link.
    input  logic [31:0] ctl_rx_data, input logic ctl_rx_valid, output logic ctl_rx_ready,
    output logic [31:0] ctl_tx_data, output logic ctl_tx_valid, input logic ctl_tx_ready,

    output logic [7:0]  device_epoch,
    output logic [4:0]  dbg_fill_state,
    output logic [4:0]  dbg_read_state
);
    // ---- Directory wires --------------------------------------------------
    logic [4:0]  q_logpage, q_slot, res_slot, verdict_slot, hold_slot;
    logic [7:0]  q_generation, q_segmap;
    logic [15:0] q_ticket;
    logic [1:0]  q_holds;
    logic        q_hit;
    logic        res_valid, res_ready, verdict_valid, verdict_grant;
    logic [7:0]  verdict_segmap, res_segmap, res_generation;
    logic [4:0]  res_logpage;
    logic [15:0] res_ticket;
    logic        res_bank;
    logic        hold_acq, hold_op, hold_rel, hold_rel_op;
    logic        reclaim_valid;
    logic [4:0]  reclaim_slot;
    logic [15:0] reclaim_expected_rev, dir_revision, revision;
    logic [2:0]  reclaim_status;
    logic [4:0]  snap_index;
    logic [31:0] snap_entry;
    logic [15:0] diff_since_rev;
    logic        snap_changed;
    logic [4:0]  free_slot;
    logic        free_avail;
    logic [6:0]  used_count;

    // ---- Fill engine wires ------------------------------------------------
    logic        fstart_valid, fstart_ready, f_bank;
    logic [4:0]  fstart_slot;
    logic [7:0]  fstart_gen;
    logic [4:0]  fstart_log;
    logic [15:0] fstart_ticket;
    logic [7:0]  fstart_seg;
    logic [4:0]  done_slot;
    logic        done_valid, done_grant, done_ready;
    logic [31:0] done_crc;
    logic        maint_active, maint_bank, maint_permit;
    logic        fb0_en, fb0_we, fb1_en, fb1_we;
    logic [7:0]  fb0_addr, fb1_addr;
    logic [63:0] fb0_wdata, fb1_wdata, fb0_q, fb1_q;

    // ---- Read engine wires ------------------------------------------------
    logic        rreq_valid, rreq_ready, rop, cancel_v, cancel_o;
    logic [15:0] rticket;
    logic [1:0]  rcount;
    logic [4:0]  rlp0, rlp1, rlp2, rlp3;
    logic [7:0]  rm0, rm1, rm2, rm3, rgen;
    logic [4:0]  rdir_log;
    logic [7:0]  rdir_gen;
    logic        rdir_hit;
    logic [4:0]  rdir_slot;
    logic [7:0]  rdir_seg;
    logic [1:0]  rdir_holds;
    logic        rfinal, rfinal_op;
    logic        rstatus_valid;
    logic [15:0] rstatus_ticket;
    logic [2:0]  rstatus_code;
    logic        rb0_en, rb1_en;
    logic [7:0]  rb0_addr, rb1_addr;
    logic [63:0] rb0_q, rb1_q;

    // ---- SRAM bank mux ----------------------------------------------------
    logic b0_en, b0_we, b1_en, b1_we;
    logic [7:0] b0_addr, b1_addr;
    logic [63:0] b0_wdata, b1_wdata, b0_q, b1_q;

    // Readers are parked on the bank under verification for the window.
    assign maint_permit = maint_active;

    // Bank mux expressed as continuous assignments. A read engine fetch only
    // wins when the fill engine is idle on that bank; during a verification
    // window the fill engine owns the targeted bank.
    wire b0_read = rb0_en && !fb0_en &&
                   !(maint_active && maint_bank == 1'b0);
    wire b1_read = rb1_en && !fb1_en &&
                   !(maint_active && maint_bank == 1'b1);
    assign b0_en    = b0_read ? 1'b1        : fb0_en;
    assign b0_we    = b0_read ? 1'b0        : fb0_we;
    assign b0_addr  = b0_read ? rb0_addr    : fb0_addr;
    assign b0_wdata = b0_read ? 64'd0       : fb0_wdata;
    assign b1_en    = b1_read ? 1'b1        : fb1_en;
    assign b1_we    = b1_read ? 1'b0        : fb1_we;
    assign b1_addr  = b1_read ? rb1_addr    : fb1_addr;
    assign b1_wdata = b1_read ? 64'd0       : fb1_wdata;
    assign fb0_q = b0_q; assign fb1_q = b1_q;
    assign rb0_q = b0_q; assign rb1_q = b1_q;

    sram_bank u_bank0 (
        .clk(clk), .en(b0_en), .we(b0_we), .addr(b0_addr),
        .wdata(b0_wdata), .q(b0_q));
    sram_bank u_bank1 (
        .clk(clk), .en(b1_en), .we(b1_we), .addr(b1_addr),
        .wdata(b1_wdata), .q(b1_q));

    // ---- Fill verdict -> directory ---------------------------------------
    assign verdict_valid   = done_valid;
    assign verdict_slot    = done_slot;
    assign verdict_grant   = done_grant;
    assign verdict_segmap  = fstart_seg;
    assign done_ready      = 1'b1;

    // Reservation path: control asks for a free slot, directory reserves it.
    assign res_valid       = fstart_valid && fstart_ready;
    assign res_slot        = fstart_slot;
    assign res_logpage     = fstart_log;
    assign res_generation  = fstart_gen;
    assign res_ticket      = fstart_ticket;
    assign res_segmap      = fstart_seg;
    assign res_bank        = f_bank;

    page_dir u_dir (
        .clk(clk), .rst(rst),
        .q_logpage(q_logpage), .q_generation(q_generation),
        .q_slot(q_slot), .q_hit(q_hit), .q_published(),
        .q_segmap(q_segmap), .q_ticket(q_ticket), .q_holds(q_holds),
        .res_valid(res_valid), .res_slot(res_slot),
        .res_logpage(res_logpage), .res_generation(res_generation),
        .res_ticket(res_ticket), .res_segmap(res_segmap),
        .res_bank(res_bank), .res_ready(res_ready),
        .verdict_valid(verdict_valid), .verdict_slot(verdict_slot),
        .verdict_grant(verdict_grant), .verdict_segmap(verdict_segmap),
        .hold_acq(hold_acq), .hold_slot(hold_slot), .hold_op(hold_op),
        .hold_rel(hold_rel), .hold_rel_op(hold_rel_op),
        .reclaim_valid(reclaim_valid), .reclaim_slot(reclaim_slot),
        .reclaim_status(reclaim_status),
        .reclaim_expected_rev(reclaim_expected_rev),
        .current_rev(dir_revision),
        .snap_index(snap_index), .snap_entry(snap_entry),
        .diff_since_rev(diff_since_rev), .snap_changed(snap_changed),
        .free_slot(free_slot), .free_avail(free_avail),
        .used_count(used_count), .revision(revision)
    );

    fill_engine u_fill (
        .clk(clk), .rst(rst),
        .f_ticket(fill_ticket), .f_offset(fill_offset), .f_data(fill_data),
        .f_valid(fill_valid), .f_ready(fill_ready),
        .f_end(fill_end), .f_crc(fill_crc), .f_segmap(fill_segmap),
        .start_slot(fstart_slot), .start_valid(fstart_valid),
        .start_bank(f_bank), .start_ready(fstart_ready),
        .start_generation(fstart_gen), .start_logpage(fstart_log),
        .done_slot(done_slot), .done_valid(done_valid),
        .done_grant(done_grant), .done_crc_actual(done_crc),
        .done_ready(done_ready),
        .maint_active(maint_active), .maint_bank(maint_bank),
        .maint_permit(maint_permit), .dbg_state(dbg_fill_state),
        .b0_en(fb0_en), .b0_we(fb0_we), .b0_addr(fb0_addr),
        .b0_wdata(fb0_wdata), .b0_q(fb0_q),
        .b1_en(fb1_en), .b1_we(fb1_we), .b1_addr(fb1_addr),
        .b1_wdata(fb1_wdata), .b1_q(fb1_q)
    );

    // Read engine qualification lookups share the directory CAM.
    assign q_logpage    = rdir_log;
    assign q_generation = rdir_gen;
    assign rdir_hit     = q_hit;
    assign rdir_slot    = q_slot;
    assign rdir_seg     = q_segmap;
    assign rdir_holds   = q_holds;

    read_engine u_read (
        .clk(clk), .rst(rst),
        .req_valid(rreq_valid), .req_ready(rreq_ready),
        .req_op(rop), .req_ticket(rticket), .req_count(rcount),
        .req_logpage0(rlp0), .req_logpage1(rlp1),
        .req_logpage2(rlp2), .req_logpage3(rlp3),
        .req_mask0(rm0), .req_mask1(rm1), .req_mask2(rm2), .req_mask3(rm3),
        .req_generation(rgen),
        .cancel_valid(cancel_v), .cancel_op(cancel_o),
        .dir_logpage(rdir_log), .dir_generation(rdir_gen),
        .dir_slot(rdir_slot), .dir_hit(rdir_hit),
        .dir_segmap(rdir_seg), .dir_holds(rdir_holds),
        .hold_acq(hold_acq), .hold_slot(hold_slot), .hold_op(hold_op),
        .hold_rel(hold_rel), .hold_rel_op(hold_rel_op),
        .final_served(rfinal), .final_op(rfinal_op),
        .status_valid(rstatus_valid), .status_ticket(rstatus_ticket),
        .status_code(rstatus_code), .status_ready(1'b1),
        .portA_data(outA_data), .portA_valid(outA_valid), .portA_ready(outA_ready),
        .portB_data(outB_data), .portB_valid(outB_valid), .portB_ready(outB_ready),
        .portA_op(outA_op), .portB_op(outB_op),
        .portA_hi(outA_hi), .portB_hi(outB_hi),
        .portA_last(outA_last), .portB_last(outB_last),
        .r_b0_en(rb0_en), .r_b0_addr(rb0_addr), .r_b0_q(rb0_q),
        .r_b1_en(rb1_en), .r_b1_addr(rb1_addr), .r_b1_q(rb1_q),
        .dbg_state(dbg_read_state)
    );

    control_block u_ctl (
        .clk(clk), .rst(rst), .link_up(link_up),
        .rx_data(ctl_rx_data), .rx_valid(ctl_rx_valid), .rx_ready(ctl_rx_ready),
        .tx_data(ctl_tx_data), .tx_valid(ctl_tx_valid), .tx_ready(ctl_tx_ready),
        .dir_snap_index(snap_index), .dir_snap_entry(snap_entry),
        .dir_snap_changed(snap_changed), .dir_diff_since_rev(diff_since_rev),
        .dir_revision(revision),
        .reclaim_valid(reclaim_valid), .reclaim_slot(reclaim_slot),
        .reclaim_expected_rev(reclaim_expected_rev),
        .reclaim_status(reclaim_status),
        .read_req_valid(rreq_valid), .read_req_ready(rreq_ready),
        .read_op(rop), .read_ticket(rticket), .read_count(rcount),
        .read_lp0(rlp0), .read_lp1(rlp1), .read_lp2(rlp2), .read_lp3(rlp3),
        .read_m0(rm0), .read_m1(rm1), .read_m2(rm2), .read_m3(rm3),
        .read_gen(rgen),
        .cancel_valid(cancel_v), .cancel_op(cancel_o),
        .fill_start_valid(fstart_valid), .fill_start_ready(fstart_ready),
        .fill_slot(fstart_slot), .fill_bank(f_bank),
        .fill_generation(fstart_gen), .fill_logpage(fstart_log),
        .fill_ticket(fstart_ticket), .fill_segmap(fstart_seg),
        .device_epoch(device_epoch)
    );
endmodule
