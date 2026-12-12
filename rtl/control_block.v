// Control block: implements the 32-byte register frame protocol.
//   0x31 snapshot (freeze revision + read-only slot view),
//   0x32 diff read from a revision,
//   0x33 reclaim submit with expected revision (3 released,4 conflict,7 held),
//   0x34 terminal confirm (idempotent),
//   0x35 query by original sequence,
// plus internal 0x10/0x11/0x12/0x13 fill/read/cancel business frames.
//
// A single unconfirmed successful reclaim terminal is retained; a new submit
// with a different sequence while it is pending returns busy. Revision
// conflicts return the current revision; the host must re-query with a fresh
// sequence. Epoch mismatch after a real device reset returns epoch-fault.
module control_block (
    input  logic        clk,
    input  logic        rst,
    input  logic        link_up,

    input  logic [31:0] rx_data,
    input  logic        rx_valid,
    output logic        rx_ready,
    output logic [31:0] tx_data,
    input  logic        tx_ready,
    output logic        tx_valid,

    // Directory side.
    output logic [4:0]  dir_snap_index,
    input  logic [31:0] dir_snap_entry,
    input  logic        dir_snap_changed,
    output logic [15:0] dir_diff_since_rev,
    input  logic [15:0] dir_revision,
    output logic        reclaim_valid,
    output logic [4:0]  reclaim_slot,
    output logic [15:0] reclaim_expected_rev,
    input  logic [2:0]  reclaim_status,

    // Read engine side.
    output logic        read_req_valid,
    input  logic        read_req_ready,
    output logic        read_op,
    output logic [15:0] read_ticket,
    output logic [1:0]  read_count,
    output logic [4:0]  read_lp0, read_lp1, read_lp2, read_lp3,
    output logic [7:0]  read_m0, read_m1, read_m2, read_m3,
    output logic [7:0]  read_gen,
    output logic        cancel_valid,
    output logic        cancel_op,

    // Fill engine side.
    output logic        fill_start_valid,
    input  logic        fill_start_ready,
    output logic [4:0]  fill_slot,
    output logic        fill_bank,
    output logic [7:0]  fill_generation,
    output logic [4:0]  fill_logpage,
    output logic [15:0] fill_ticket,
    output logic [7:0]  fill_segmap,

    output logic [7:0]  device_epoch
);
    // ---- Frame receiver / transmitter ------------------------------------
    logic [255:0] rx_bus;
    logic         rx_frame_valid, rx_crc_ok, rx_len_ok, rx_frame_ready;
    logic [255:0] tx_bus;
    logic         tx_frame_valid, tx_frame_ready;

    frame_rx u_rx (
        .clk(clk), .rst(rst), .link_up(link_up),
        .s_data(rx_data), .s_valid(rx_valid), .s_ready(rx_ready),
        .frame_valid(rx_frame_valid), .frame_bus(rx_bus),
        .frame_crc_ok(rx_crc_ok), .frame_len_ok(rx_len_ok),
        .frame_ready(rx_frame_ready)
    );
    frame_tx u_tx (
        .clk(clk), .rst(rst), .link_up(link_up),
        .frame_bus(tx_bus), .frame_valid(tx_frame_valid),
        .frame_ready(tx_frame_ready),
        .m_data(tx_data), .m_valid(tx_valid), .m_ready(tx_ready)
    );

    // Header field extraction from the eight little-endian 32-bit words.
    // word0 = header, word1 = epoch, word2 = seq, word3 = key, word4 = index,
    // word5/6 = 64-bit payload, word7 = CRC.
    wire [7:0]  op      = rx_bus[7:0];
    wire [7:0]  flags   = rx_bus[15:8];
    wire [31:0] epoch   = rx_bus[63:32];
    wire [31:0] seq     = rx_bus[95:64];
    wire [31:0] key     = rx_bus[127:96];
    wire [31:0] index   = rx_bus[159:128];
    wire [63:0] payload = rx_bus[223:160];

    typedef enum logic [2:0] {
        C_IDLE, C_EMIT, C_SNAP, C_RECLAIM, C_REC_WAIT, C_WAIT_TX
    } cstate_t;
    cstate_t cstate;

    logic [7:0]  saved_op;
    logic [31:0] saved_seq, saved_key, saved_index;
    logic [63:0] saved_payload;
    logic [7:0]  reply_status;
    logic [5:0]  snap_cursor;
    logic [15:0] frozen_rev;
    logic [15:0] diff_since;
    logic        diff_mode;        // 1 = 0x32 diff walk, 0 = 0x31 snapshot
    logic        snap_active;
    logic        snap_fetch;        // first fetch staged for next cycle

    // One retained successful terminal.
    logic        term_held;
    logic [31:0] term_seq, term_key;
    logic [15:0] term_host;
    logic [15:0] term_rev;

    // Epoch starts at a defined value and increments once per real reset; the
    // value is carried in every reply so an old-generation frame gets an
    // epoch fault.
    always_ff @(posedge clk) begin
        if (rst) device_epoch <= device_epoch + 8'd1;
    end
    initial device_epoch = 8'd0;

    assign rx_frame_ready = (cstate == C_IDLE);
    assign dir_diff_since_rev = diff_since;

    // Reply builder.
    function automatic [255:0] build_reply(
        input [7:0] rop, input [7:0] rflags, input [31:0] rseq,
        input [31:0] rkey, input [31:0] rindex, input [63:0] rpl,
        input [7:0] status);
        reg [255:0] f;
        begin
            f          = 256'd0;
            // flags: bit7 = last segment, low nibble = status code.
            f[31:0]    = {16'd32, (rflags & 8'h80) | (status & 8'h0F), rop};
            f[63:32]   = {24'd0, device_epoch};
            f[95:64]   = rseq;
            f[127:96]  = rkey;
            f[159:128] = rindex;
            f[223:160] = rpl;
            // word7 CRC is recomputed by frame_tx over the first 28 bytes.
            build_reply = f;
        end
    endfunction

    logic [31:0] snap_pl;
    always_comb begin
        snap_pl = 32'd0;
        snap_pl[15:0]  = frozen_rev;
        snap_pl[31:16] = dir_snap_entry[15:0]; // generation/state nibble pair
    end

    integer s;
    always_ff @(posedge clk) begin
        if (rst) begin
            cstate <= C_IDLE; tx_frame_valid <= 1'b0; tx_bus <= '0;
            snap_active <= 1'b0; snap_cursor <= 6'd0; frozen_rev <= 16'd0;
            diff_since <= 16'd0; diff_mode <= 1'b0;
            term_held <= 1'b0; term_seq <= 0; term_key <= 0; term_host <= 0;
            term_rev <= 16'd0;
            read_req_valid <= 1'b0; cancel_valid <= 1'b0;            fill_start_valid <= 1'b0; reclaim_valid <= 1'b0;
            dir_snap_index <= 5'd0; snap_fetch <= 1'b0;
            // Explicitly clear the multi-page request fields so the unused
            // mask/page inputs are never left undriven in synthesis.
            read_lp1 <= 5'd0; read_lp2 <= 5'd0; read_lp3 <= 5'd0;
            read_m1 <= 8'd0; read_m2 <= 8'd0; read_m3 <= 8'd0;
            read_count <= 2'd0; read_op <= 1'b0; read_ticket <= 16'd0;
            read_gen <= 8'd0;
        end else if (!link_up) begin
            // Link dropped: abort any in-flight snapshot/transaction and return
            // to idle, but retain the single confirmed terminal (term_held) so
            // a 0x35 query after reconnect can still resolve it.
            cstate <= C_IDLE;
            tx_frame_valid <= 1'b0;
            snap_active <= 1'b0; snap_cursor <= 6'd0;
            diff_mode <= 1'b0;
            read_req_valid <= 1'b0; fill_start_valid <= 1'b0;
            reclaim_valid <= 1'b0; cancel_valid <= 1'b0;
        end else begin
            cancel_valid <= 1'b0;
            if (tx_frame_valid && tx_frame_ready) tx_frame_valid <= 1'b0;
            if (cstate == C_WAIT_TX) reclaim_valid <= 1'b0;

            case (cstate)
                C_IDLE: if (rx_frame_valid) begin
                    if (!rx_crc_ok || !rx_len_ok) begin
                        // Malformed frame: explicit reject, no state change.
                        tx_bus <= build_reply(op, flags, seq, key, index,
                                              payload, 8'd6);
                        tx_frame_valid <= 1'b1; cstate <= C_WAIT_TX;
                    end else if (epoch[7:0] != device_epoch) begin
                        tx_bus <= build_reply(op, flags, seq, key, index,
                                              payload, 8'd5);
                        tx_frame_valid <= 1'b1; cstate <= C_WAIT_TX;
                    end else begin
                        saved_op <= op; saved_seq <= seq; saved_key <= key;
                        saved_index <= index; saved_payload <= payload;
                        case (op)
                            8'h31: begin
                                if (snap_active) begin
                                    tx_bus <= build_reply(op, 8'h00, seq, key,
                                              index, payload, 8'd5); // busy
                                    tx_frame_valid <= 1'b1; cstate <= C_WAIT_TX;
                                end else begin
                                    snap_active <= 1'b1;
                                    diff_mode <= 1'b0;
                                    frozen_rev <= dir_revision;
                                    snap_cursor <= 6'd0;
                                    dir_snap_index <= 5'd0;
                                    snap_fetch <= 1'b1;
                                    cstate <= C_SNAP;
                                end
                            end
                            8'h32: begin
                                // Diff walk: return entries whose publish
                                // revision is newer than the supplied one.
                                // A revision ahead of the device's oldest
                                // retained history is rejected as re-fetch.
                                if (snap_active) begin
                                    tx_bus <= build_reply(op, 8'h00, seq, key,
                                              index, payload, 8'd5);
                                    tx_frame_valid <= 1'b1; cstate <= C_WAIT_TX;
                                end else if (index[15:0] > dir_revision) begin
                                    tx_bus <= build_reply(op, 8'h00, seq, key,
                                              index, payload, 8'd4); // re-fetch
                                    tx_frame_valid <= 1'b1; cstate <= C_WAIT_TX;
                                end else begin
                                    snap_active <= 1'b1;
                                    diff_mode <= 1'b1;
                                    diff_since <= index[15:0];
                                    frozen_rev <= dir_revision;
                                    snap_cursor <= 6'd0;
                                    dir_snap_index <= 5'd0;
                                    snap_fetch <= 1'b1;
                                    cstate <= C_SNAP;
                                end
                            end
                            8'h33: begin
                                if (term_held && term_seq != seq) begin
                                    tx_bus <= build_reply(op, 0, seq, key,
                                              index, payload, 8'd5);
                                    tx_frame_valid <= 1'b1;
                                    cstate <= C_WAIT_TX;
                                end else begin
                                    reclaim_valid <= 1'b1;
                                    reclaim_slot <= key[4:0];
                                    reclaim_expected_rev <= index[15:0];
                                    cstate <= C_REC_WAIT;
                                end
                            end
                            8'h34: begin
                                // Idempotent terminal confirm.
                                if (term_held && term_seq == payload[31:16] &&
                                    term_key == key) begin
                                    term_held <= 1'b0;
                                    tx_bus <= build_reply(op, 0, seq, key,
                                              index, payload, 8'd3);
                                end else begin
                                    tx_bus <= build_reply(op, 0, seq, key,
                                              index, payload, 8'd7);
                                end
                                tx_frame_valid <= 1'b1; cstate <= C_WAIT_TX;
                            end
                            8'h35: begin
                                if (term_held && term_seq == index[15:0]) begin
                                    tx_bus <= build_reply(op, 0, seq, term_key,
                                              index,
                                              {48'd0, term_host, term_rev},
                                              8'd3);
                                end else begin
                                    tx_bus <= build_reply(op, 0, seq, key,
                                              index, payload, 8'd7);
                                end
                                tx_frame_valid <= 1'b1; cstate <= C_WAIT_TX;
                            end
                            8'h12: begin // read request
                                read_req_valid <= 1'b1;
                                read_op <= key[0];
                                read_ticket <= key[31:16];
                                // payload[1:0] is the zero-based page count;
                                // read_engine converts it to the 1-based count.
                                read_count <= payload[1:0];
                                read_gen <= payload[15:8];
                                read_lp0 <= index[4:0];
                                read_m0 <= payload[23:16];
                                // Single-page command: drive the remaining
                                // page/mask slots to defined constants so the
                                // read engine inputs are never undriven.
                                read_lp1 <= 5'd0; read_lp2 <= 5'd0; read_lp3 <= 5'd0;
                                read_m1 <= 8'd0; read_m2 <= 8'd0; read_m3 <= 8'd0;
                                cstate <= C_EMIT;
                            end
                            8'h13: begin // cancel
                                cancel_valid <= 1'b1; cancel_op <= key[0];
                                tx_bus <= build_reply(op, 0, seq, key, index,
                                                      payload, 8'd3);
                                tx_frame_valid <= 1'b1; cstate <= C_WAIT_TX;
                            end
                            8'h10: begin // fill reservation/start
                                fill_slot <= key[4:0];
                                fill_bank <= key[5];
                                fill_generation <= payload[15:8];
                                fill_logpage <= index[4:0];
                                fill_ticket <= key[31:16];
                                fill_segmap <= payload[23:16];
                                // Raise valid now and hold it; the engine
                                // accepts on its ready edge inside C_EMIT.
                                fill_start_valid <= 1'b1;
                                cstate <= C_EMIT;
                            end
                            default: begin
                                tx_bus <= build_reply(op, 0, seq, key, index,
                                                      payload, 8'd7);
                                tx_frame_valid <= 1'b1; cstate <= C_WAIT_TX;
                            end
                        endcase
                    end
                end

                C_EMIT: begin
                    if (saved_op == 8'h10) begin
                        // fill_start_valid is held high from dispatch; wait
                        // for the engine to accept, then clear and reply.
                        if (fill_start_ready) begin
                            fill_start_valid <= 1'b0;
                            tx_bus <= build_reply(saved_op, 0, saved_seq,
                                      saved_key, saved_index, saved_payload,
                                      8'd2);
                            tx_frame_valid <= 1'b1; cstate <= C_WAIT_TX;
                        end
                    end else begin
                        read_req_valid <= 1'b1;
                        if (read_req_ready) begin
                            read_req_valid <= 1'b0;
                            tx_bus <= build_reply(saved_op, 0, saved_seq,
                                      saved_key, saved_index, saved_payload,
                                      8'd2);
                            tx_frame_valid <= 1'b1; cstate <= C_WAIT_TX;
                        end
                    end
                end

                // reclaim_valid has been high for a clock; the directory has
                // now computed its registered reclaim_status.
                C_REC_WAIT: cstate <= C_RECLAIM;

                C_RECLAIM: begin
                    tx_bus <= build_reply(8'h33, 0, saved_seq, saved_key,
                              saved_index,
                              {48'd0, dir_revision, saved_payload[15:0]},
                              reclaim_status);
                    tx_frame_valid <= 1'b1;
                    if (reclaim_status == 3'd3) begin
                        term_held <= 1'b1; term_seq <= saved_seq;
                        term_key <= saved_key; term_host <= saved_payload[15:0];
                        term_rev <= dir_revision;
                    end
                    cstate <= C_WAIT_TX;
                end

                C_SNAP: begin
                    // Only present the next frame once the transmitter has
                    // drained the previous one (frame_ready == !busy), so all
                    // 32 frozen entries are emitted as complete frames.
                    if (tx_frame_ready) begin
                        snap_fetch <= 1'b0;
                        // In diff mode the reply carries the changed flag in
                        // payload bit 32 and the entry in the low word; in
                        // snapshot mode all entries are returned as accepted.
                        tx_bus <= build_reply(diff_mode ? 8'h32 : 8'h31,
                                  (snap_cursor == 6'd31) ? 8'h80 : 8'h00,
                                  saved_seq, saved_key,
                                  {26'd0, snap_cursor},
                                  {31'd0, dir_snap_changed, dir_snap_entry},
                                  8'd2);
                        tx_frame_valid <= 1'b1;
                        if (snap_cursor == 6'd31) begin
                            snap_active <= 1'b0; cstate <= C_WAIT_TX;
                        end else begin
                            snap_cursor <= snap_cursor + 6'd1;
                            dir_snap_index <= snap_cursor[4:0] + 5'd1;
                        end
                    end
                end

                C_WAIT_TX: if (!tx_frame_valid) cstate <= C_IDLE;
                default: cstate <= C_IDLE;
            endcase
        end
    end
endmodule
