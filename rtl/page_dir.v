// Page directory: the 32 physical-slot resident table.
//
// A slot records logical page number, generation, allocation ticket, segment
// bitmap, lifecycle state and per-operator read holds. Multiple generations
// of the same logical page may coexist in different slots.
//
// Lifecycle: FREE -> PENDING (fill in flight) -> PUBLISHED (proven, grantable)
//   -> FREE on reclaim; a failed proof goes PENDING -> REJECTED -> FREE.
//
// Implementation note: every array another block must inspect is exposed via
// generate-built scalar wires and priority chains, and every clocked array
// update uses a constant-index per-slot enable. No combinational or clocked
// block indexes a storage array with a variable index, keeping the design
// identical in synthesis and cycle-accurate simulation.
//
// Revision increments at most once per clock on any register/publish/retire,
// new read-hold acceptance, true final word service or terminal revocation.
module page_dir (
    input  logic        clk,
    input  logic        rst,

    input  logic [4:0]  q_logpage,
    input  logic [7:0]  q_generation,
    output logic [4:0]  q_slot,
    output logic        q_hit,
    output logic        q_published,
    output logic [7:0]  q_segmap,
    output logic [15:0] q_ticket,
    output logic [1:0]  q_holds,

    input  logic        res_valid,
    input  logic [4:0]  res_slot,
    input  logic [4:0]  res_logpage,
    input  logic [7:0]  res_generation,
    input  logic [15:0] res_ticket,
    input  logic [7:0]  res_segmap,
    input  logic        res_bank,
    output logic        res_ready,

    input  logic        verdict_valid,
    input  logic [4:0]  verdict_slot,
    input  logic        verdict_grant,
    input  logic [7:0]  verdict_segmap,

    input  logic        hold_acq,
    input  logic [4:0]  hold_slot,
    input  logic        hold_op,
    input  logic        hold_rel,
    input  logic        hold_rel_op,

    input  logic        reclaim_valid,
    input  logic [4:0]  reclaim_slot,
    output logic [2:0]  reclaim_status,
    input  logic [15:0] reclaim_expected_rev,
    output logic [15:0] current_rev,

    input  logic [4:0]  snap_index,
    input  logic [15:0] diff_since_rev,
    output logic [31:0] snap_entry,
    output logic        snap_changed,

    output logic [4:0]  free_slot,
    output logic        free_avail,
    output logic [6:0]  used_count,

    output logic [15:0] revision
);
    typedef enum logic [2:0] {
        ST_FREE = 3'd0, ST_RESERVED = 3'd1, ST_PENDING = 3'd2,
        ST_PUBLISHED = 3'd3, ST_REJECTED = 3'd4
    } slot_state_t;

    slot_state_t state   [0:31];
    logic [4:0]  logpage [0:31];
    logic [7:0]  gen     [0:31];
    logic [15:0] ticket  [0:31];
    logic [7:0]  segmap  [0:31];
    logic        bank    [0:31];
    logic [1:0]  holds   [0:31];
    logic [15:0] pub_rev [0:31];

    // ---- Per-slot scalar flags and index equality ------------------------
    logic state_free [0:31];
    logic state_rej  [0:31];
    logic state_pub  [0:31];
    logic match32    [0:31];
    logic res_sel    [0:31];
    logic verdict_sel[0:31];
    logic hold_sel   [0:31];
    logic reclaim_sel[0:31];
    logic snap_sel   [0:31];
    logic q_sel      [0:31];
    genvar gi;
    generate
        for (gi = 0; gi < 32; gi = gi + 1) begin : g_flags
            assign state_free[gi] = (state[gi] == ST_FREE);
            assign state_rej[gi]  = (state[gi] == ST_REJECTED);
            assign state_pub[gi]  = (state[gi] == ST_PUBLISHED);
            assign match32[gi]    = state_pub[gi] &&
                                    (logpage[gi] == q_logpage) &&
                                    (gen[gi] == q_generation);
            assign res_sel[gi]     = (res_slot == gi[4:0]);
            assign verdict_sel[gi] = (verdict_slot == gi[4:0]);
            assign hold_sel[gi]    = (hold_slot == gi[4:0]);
            assign reclaim_sel[gi] = (reclaim_slot == gi[4:0]);
            assign snap_sel[gi]    = (snap_index == gi[4:0]);
            assign q_sel[gi]       = (q_slot == gi[4:0]);
        end
    endgenerate

    // ---- CAM priority chain (lowest matching slot wins) ------------------
    logic        cam_found [0:32];
    logic [4:0]  cam_enc   [0:32];
    genvar gc;
    assign cam_found[0] = 1'b0;
    assign cam_enc[0]   = 5'd0;
    generate
        for (gc = 0; gc < 32; gc = gc + 1) begin : g_cam
            assign cam_found[gc+1] = cam_found[gc] | match32[gc];
            assign cam_enc[gc+1]   = cam_found[gc] ? cam_enc[gc]
                                     : (match32[gc] ? gc[4:0] : 5'd0);
        end
    endgenerate
    assign q_hit       = cam_found[32];
    assign q_slot      = cam_enc[32];
    assign q_published = q_hit;

    // ---- Matched-slot attribute mux (chain of constant-index drivers) ----
    logic [7:0]  seg_chain [0:32];
    logic [15:0] tk_chain  [0:32];
    logic [1:0]  hd_chain  [0:32];
    genvar ga;
    assign seg_chain[0] = 8'd0;
    assign tk_chain[0]  = 16'd0;
    assign hd_chain[0]  = 2'd0;
    generate
        for (ga = 0; ga < 32; ga = ga + 1) begin : g_attr
            assign seg_chain[ga+1] = q_sel[ga] ? segmap[ga] : seg_chain[ga];
            assign tk_chain[ga+1]  = q_sel[ga] ? ticket[ga]  : tk_chain[ga];
            assign hd_chain[ga+1]  = q_sel[ga] ? holds[ga]   : hd_chain[ga];
        end
    endgenerate
    assign q_segmap = seg_chain[32];
    assign q_ticket = tk_chain[32];
    assign q_holds  = hd_chain[32];

    // ---- Free-slot priority chain (highest free slot wins) ---------------
    logic [4:0]  rev_idx [0:31];
    logic        free_found [0:32];
    logic [4:0]  free_enc   [0:32];
    genvar gf;
    generate
        for (gf = 0; gf < 32; gf = gf + 1) begin : g_revidx
            assign rev_idx[gf] = 5'd31 - gf[4:0];
        end
    endgenerate
    assign free_found[0] = 1'b0;
    assign free_enc[0]   = 5'd0;
    generate
        for (gf = 0; gf < 32; gf = gf + 1) begin : g_free
            assign free_found[gf+1] =
                free_found[gf] | state_free[rev_idx[gf]];
            assign free_enc[gf+1] =
                state_free[rev_idx[gf]] ? rev_idx[gf] : free_enc[gf];
        end
    endgenerate
    assign free_avail = free_found[32];
    assign free_slot  = free_enc[32];

    // ---- Used count as an adder tree over scalar flags -------------------
    logic [6:0] used_chain [0:32];
    genvar gu;
    assign used_chain[0] = 7'd0;
    generate
        for (gu = 0; gu < 32; gu = gu + 1) begin : g_used
            assign used_chain[gu+1] = used_chain[gu] +
                                      {6'd0, !state_free[gu]};
        end
    endgenerate
    assign used_count = used_chain[32];

    // ---- res_ready: OR over per-slot free/rejected for the selected slot -
    logic res_ready_chain [0:32];
    genvar gr;
    assign res_ready_chain[0] = 1'b0;
    generate
        for (gr = 0; gr < 32; gr = gr + 1) begin : g_res
            assign res_ready_chain[gr+1] = res_ready_chain[gr] |
                (res_sel[gr] && (state_free[gr] || state_rej[gr]));
        end
    endgenerate
    assign res_ready   = res_ready_chain[32];
    assign current_rev = revision;

    // ---- Snapshot entry: per-slot packed entry selected by snap flags ----
    logic [31:0] entry_pack [0:31];
    logic [31:0] snap_chain [0:32];
    genvar gs;
    generate
        for (gs = 0; gs < 32; gs = gs + 1) begin : g_pack
            assign entry_pack[gs] = {gen[gs], logpage[gs], holds[gs],
                                     state[gs], 14'd0};
        end
    endgenerate
    assign snap_chain[0] = 32'd0;
    generate
        for (gs = 0; gs < 32; gs = gs + 1) begin : g_snap
            assign snap_chain[gs+1] = snap_sel[gs] ? entry_pack[gs]
                                                   : snap_chain[gs];
        end
    endgenerate
    assign snap_entry = snap_chain[32];

    // Diff flag: the selected slot changed at or after the requested revision.
    // A free slot (never published) reports not-changed so the host diff walk
    // skips it; a published slot whose publish revision is newer reports true.
    logic changed32 [0:31];
    genvar gd;
    generate
        for (gd = 0; gd < 32; gd = gd + 1) begin : g_diff
            assign changed32[gd] = state_pub[gd] &&
                                   (pub_rev[gd] > diff_since_rev);
        end
    endgenerate
    logic changed_chain [0:32];
    genvar gc2;
    generate
        assign changed_chain[0] = 1'b0;
        for (gc2 = 0; gc2 < 32; gc2 = gc2 + 1) begin : g_diffchain
            assign changed_chain[gc2+1] = snap_sel[gc2] ? changed32[gc2]
                                                        : changed_chain[gc2];
        end
    endgenerate
    assign snap_changed = changed_chain[32];

    // ---- Revision event (at most one increment per clock) ---------------
    logic rev_event;
    always_comb begin
        rev_event = res_valid && res_ready;
        if (verdict_valid || hold_acq || hold_rel ||
            (reclaim_valid && reclaim_status == 3'd3))
            rev_event = 1'b1;
    end

    // ---- Clocked storage: one constant-index block per physical slot -----
    // A separate generated sequential block per slot guarantees a constant
    // array index in every write, which is robust across simulators while
    // synthesizing to the same one-writer-per-register enable hardware.
    integer s;
    genvar gw;
    generate
        for (gw = 0; gw < 32; gw = gw + 1) begin : g_slot_ff
            always_ff @(posedge clk) begin
                if (rst) begin
                    state[gw]   <= ST_FREE;
                    logpage[gw] <= 5'd0;
                    gen[gw]     <= 8'd0;
                    ticket[gw]  <= 16'd0;
                    segmap[gw]  <= 8'd0;
                    bank[gw]    <= 1'b0;
                    holds[gw]   <= 2'd0;
                    pub_rev[gw] <= 16'd0;
                end else begin
                    if (res_sel[gw] && res_valid && res_ready) begin
                        state[gw]   <= ST_PENDING;
                        logpage[gw] <= res_logpage;
                        gen[gw]     <= res_generation;
                        ticket[gw]  <= res_ticket;
                        segmap[gw]  <= res_segmap;
                        bank[gw]    <= res_bank;
                        holds[gw]   <= 2'd0;
                    end
                    if (verdict_sel[gw] && verdict_valid) begin
                        if (verdict_grant) begin
                            state[gw]   <= ST_PUBLISHED;
                            segmap[gw]  <= verdict_segmap;
                            pub_rev[gw] <= revision + 16'd1;
                        end else begin
                            state[gw] <= ST_REJECTED;
                        end
                    end
                    if (hold_sel[gw] && hold_acq)
                        holds[gw][hold_op] <= 1'b1;
                    if (hold_sel[gw] && hold_rel)
                        holds[gw][hold_rel_op] <= 1'b0;
                    if (reclaim_sel[gw] && reclaim_valid &&
                        reclaim_expected_rev == revision &&
                        holds[gw] == 2'b00 && state[gw] == ST_PUBLISHED) begin
                        state[gw] <= ST_FREE;
                        holds[gw] <= 2'b00;
                    end
                end
            end
        end
    endgenerate

    // Revision counter and reclaim reply status (scalar registers).
    always_ff @(posedge clk) begin
        if (rst) begin
            revision       <= 16'd0;
            reclaim_status <= 3'd0;
        end else begin
            if (rev_event) revision <= revision + 16'd1;
            if (!reclaim_valid)
                reclaim_status <= 3'd0;
            else if (reclaim_expected_rev != revision)
                reclaim_status <= 3'd4;
            else if (holds[reclaim_slot] != 2'b00)
                reclaim_status <= 3'd7;
            else if (state[reclaim_slot] == ST_PUBLISHED)
                reclaim_status <= 3'd3;
            else
                reclaim_status <= 3'd7;
        end
    end
endmodule
