// Read engine: one active request per operator, up to four sparse pages per
// request with an 8-bit position mask each, delivery in requested logical
// position order, per-page offsets ascending, each 64-bit word as low then
// high 32-bit half.
//
// The two operator contexts are written out explicitly (suffix _0/_1) rather
// than as variable-indexed unpacked arrays, so every combinational select is a
// constant-index hardware mux -- this maps cleanly to synthesis and avoids
// simulator mis-handling of variable array selects inside always_comb.
//
// Semantics:
//   * unregistered page or unsatisfied local-sector mask -> retryable fault;
//   * DECLARED = first half-word handshake; a later cancel cannot withdraw a
//     declared vector, delivery runs to its final word;
//   * holds are acquired per page during qualification and released as each
//     page's final high half is accepted (and a pre-declare cancel cleans up).
module read_engine (
    input  logic        clk,
    input  logic        rst,

    input  logic        req_valid,
    output logic        req_ready,
    input  logic        req_op,
    input  logic [15:0] req_ticket,
    input  logic [1:0]  req_count,
    input  logic [4:0]  req_logpage0, req_logpage1, req_logpage2, req_logpage3,
    input  logic [7:0]  req_mask0, req_mask1, req_mask2, req_mask3,
    input  logic [7:0]  req_generation,

    input  logic        cancel_valid,
    input  logic        cancel_op,

    output logic [4:0]  dir_logpage,
    output logic [7:0]  dir_generation,
    input  logic [4:0]  dir_slot,
    input  logic        dir_hit,
    input  logic [7:0]  dir_segmap,
    input  logic [1:0]  dir_holds,

    output logic        hold_acq,
    output logic [4:0]  hold_slot,
    output logic        hold_op,
    output logic        hold_rel,
    output logic        hold_rel_op,

    output logic        final_served,
    output logic        final_op,

    output logic        status_valid,
    output logic [15:0] status_ticket,
    output logic [2:0]  status_code,
    input  logic        status_ready,

    output logic [31:0] portA_data, output logic portA_valid, input logic portA_ready,
    output logic [31:0] portB_data, output logic portB_valid, input logic portB_ready,
    output logic        portA_op, portB_op,
    output logic        portA_hi, portB_hi,
    output logic        portA_last, portB_last,

    output logic        r_b0_en, output logic [7:0] r_b0_addr, input logic [63:0] r_b0_q,
    output logic        r_b1_en, output logic [7:0] r_b1_addr, input logic [63:0] r_b1_q,

    output logic [4:0]  dbg_state
);
    typedef enum logic [2:0] {
        E_FREE, E_CHECK, E_FETCH, E_DELIVER, E_FAULT, E_DONE
    } estate_t;

    // ---- Per-operator context (explicit) ---------------------------------
    estate_t      st0, st1;
    logic         used0, used1;
    logic         declared0, declared1;
    logic         cancel_r0, cancel_r1;
    logic [15:0]  ticket0, ticket1;
    logic [7:0]   gen0, gen1;
    logic [2:0]   count0, count1;          // actual page count 1..4
    logic [4:0]   pages0_0, pages0_1, pages0_2, pages0_3;
    logic [4:0]   pages1_0, pages1_1, pages1_2, pages1_3;
    logic [7:0]   masks0_0, masks0_1, masks0_2, masks0_3;
    logic [7:0]   masks1_0, masks1_1, masks1_2, masks1_3;
    logic [4:0]   slots0_0, slots0_1, slots0_2, slots0_3;
    logic [4:0]   slots1_0, slots1_1, slots1_2, slots1_3;
    logic [1:0]   pidx0, pidx1;
    logic [1:0]   held_n0, held_n1;
    logic [2:0]   widx0, widx1;
    logic         hi0, hi1;
    logic [63:0]  cap0, cap1;
    logic         capv0, capv1;
    logic         pend0, pend1;
    logic         stat_pend0, stat_pend1;
    logic [15:0]  stat_tk0, stat_tk1;
    logic [2:0]   stat_code0, stat_code1;

    // ---- Submission -------------------------------------------------------
    assign req_ready = req_op ? (st1 == E_FREE) : (st0 == E_FREE);

    // ---- Directory lookup round robin ------------------------------------
    logic rr_tok;
    logic [1:0] cop;
    always_comb begin
        cop = 1'b0;
        if (st0 == E_CHECK && st1 == E_CHECK) cop = rr_tok;
        else if (st0 == E_CHECK) cop = 1'b0;
        else if (st1 == E_CHECK) cop = 1'b1;
    end

    // Constant-index page/gen mux for the current lookup operator.
    logic [4:0] cur_page0, cur_page1;
    logic [7:0] cur_gen0, cur_gen1;
    always_comb begin
        case (pidx0)
            2'd0: cur_page0 = pages0_0;
            2'd1: cur_page0 = pages0_1;
            2'd2: cur_page0 = pages0_2;
            default: cur_page0 = pages0_3;
        endcase
        case (pidx1)
            2'd0: cur_page1 = pages1_0;
            2'd1: cur_page1 = pages1_1;
            2'd2: cur_page1 = pages1_2;
            default: cur_page1 = pages1_3;
        endcase
        cur_gen0 = gen0;
        cur_gen1 = gen1;
    end
    assign dir_logpage    = cop ? cur_page1 : cur_page0;
    assign dir_generation = cop ? cur_gen1 : cur_gen0;

    // Current mask/slot per operator via constant-index muxes.
    logic [7:0] cur_mask0, cur_mask1;
    logic [4:0] cur_slot0, cur_slot1;
    always_comb begin
        case (pidx0)
            2'd0: begin cur_mask0 = masks0_0; cur_slot0 = slots0_0; end
            2'd1: begin cur_mask0 = masks0_1; cur_slot0 = slots0_1; end
            2'd2: begin cur_mask0 = masks0_2; cur_slot0 = slots0_2; end
            default: begin cur_mask0 = masks0_3; cur_slot0 = slots0_3; end
        endcase
        case (pidx1)
            2'd0: begin cur_mask1 = masks1_0; cur_slot1 = slots1_0; end
            2'd1: begin cur_mask1 = masks1_1; cur_slot1 = slots1_1; end
            2'd2: begin cur_mask1 = masks1_2; cur_slot1 = slots1_2; end
            default: begin cur_mask1 = masks1_3; cur_slot1 = slots1_3; end
        endcase
    end

    // ---- Fetch issue (explicit two-way arbitration) ----------------------
    logic issue0, issue1;
    always_comb begin
        r_b0_en = 1'b0; r_b0_addr = 8'd0;
        r_b1_en = 1'b0; r_b1_addr = 8'd0;
        issue0 = 1'b0; issue1 = 1'b0;
        if (st0 == E_FETCH && !capv0 && !pend0) begin
            issue0 = 1'b1;
            if (cur_slot0[0] == 1'b0) begin
                r_b0_en = 1'b1; r_b0_addr = {cur_slot0, widx0};
            end else begin
                r_b1_en = 1'b1; r_b1_addr = {cur_slot0, widx0};
            end
        end else if (st1 == E_FETCH && !capv1 && !pend1) begin
            issue1 = 1'b1;
            if (cur_slot1[0] == 1'b0) begin
                r_b0_en = 1'b1; r_b0_addr = {cur_slot1, widx1};
            end else begin
                r_b1_en = 1'b1; r_b1_addr = {cur_slot1, widx1};
            end
        end
    end

    // ---- Outputs ----------------------------------------------------------
    wire hs0 = portA_valid && portA_ready;
    wire hs1 = portB_valid && portB_ready;

    function automatic logic has_above(input [7:0] m, input [2:0] w);
        reg [7:0] above;
        begin
            case (w)
                3'd0: above = m & 8'hFE;
                3'd1: above = m & 8'hFC;
                3'd2: above = m & 8'hF8;
                3'd3: above = m & 8'hF0;
                3'd4: above = m & 8'hE0;
                3'd5: above = m & 8'hC0;
                3'd6: above = m & 8'h80;
                default: above = 8'h00;
            endcase
            has_above = (above != 8'h00);
        end
    endfunction
    function automatic [2:0] first_set(input [7:0] m);
        begin
            first_set = 3'd0;
            if (m[0]) first_set = 3'd0;
            else if (m[1]) first_set = 3'd1;
            else if (m[2]) first_set = 3'd2;
            else if (m[3]) first_set = 3'd3;
            else if (m[4]) first_set = 3'd4;
            else if (m[5]) first_set = 3'd5;
            else if (m[6]) first_set = 3'd6;
            else first_set = 3'd7;
        end
    endfunction
    function automatic [2:0] next_set(input [7:0] m, input [2:0] w);
        reg [7:0] above;
        begin
            case (w)
                3'd0: above = m & 8'hFE;
                3'd1: above = m & 8'hFC;
                3'd2: above = m & 8'hF8;
                3'd3: above = m & 8'hF0;
                3'd4: above = m & 8'hE0;
                3'd5: above = m & 8'hC0;
                3'd6: above = m & 8'h80;
                default: above = 8'h00;
            endcase
            next_set = first_set(above);
        end
    endfunction

    assign portA_data = hi0 ? cap0[63:32] : cap0[31:0];
    assign portB_data = hi1 ? cap1[63:32] : cap1[31:0];
    assign portA_valid = (st0 == E_DELIVER) && capv0;
    assign portB_valid = (st1 == E_DELIVER) && capv1;
    assign portA_op = 1'b0; assign portB_op = 1'b1;
    assign portA_hi = hi0; assign portB_hi = hi1;
    assign portA_last = portA_valid && hi0 && (pidx0 == count0-1) &&
                        !has_above(cur_mask0, widx0);
    assign portB_last = portB_valid && hi1 && (pidx1 == count1-1) &&
                        !has_above(cur_mask1, widx1);

    // ---- Hold / status ----------------------------------------------------
    always_comb begin
        hold_acq = 1'b0; hold_slot = 5'd0; hold_op = 1'b0;
        hold_rel = 1'b0; hold_rel_op = 1'b0;
        final_served = 1'b0; final_op = 1'b0;
        if (st0 == E_CHECK && cop == 1'b0 && dir_hit &&
            ((dir_segmap & cur_mask0) == cur_mask0)) begin
            hold_acq = 1'b1; hold_slot = dir_slot; hold_op = 1'b0;
        end else if (st1 == E_CHECK && cop == 1'b1 && dir_hit &&
            ((dir_segmap & cur_mask1) == cur_mask1)) begin
            hold_acq = 1'b1; hold_slot = dir_slot; hold_op = 1'b1;
        end
        if (hs0 && portA_last) begin
            final_served = 1'b1; final_op = 1'b0;
            hold_rel = 1'b1; hold_rel_op = 1'b0; hold_slot = cur_slot0;
        end
        if (hs1 && portB_last) begin
            final_served = 1'b1; final_op = 1'b1;
            hold_rel = 1'b1; hold_rel_op = 1'b1; hold_slot = cur_slot1;
        end
    end

    always_comb begin
        status_valid = 1'b0; status_ticket = 16'd0; status_code = 3'd0;
        if (stat_pend0) begin
            status_valid = 1'b1; status_ticket = stat_tk0; status_code = stat_code0;
        end else if (stat_pend1) begin
            status_valid = 1'b1; status_ticket = stat_tk1; status_code = stat_code1;
        end
    end

    // ---- Registered body --------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            st0 <= E_FREE; st1 <= E_FREE;
            used0 <= 1'b0; used1 <= 1'b0;
            declared0 <= 1'b0; declared1 <= 1'b0;
            cancel_r0 <= 1'b0; cancel_r1 <= 1'b0;
            ticket0 <= 16'd0; ticket1 <= 16'd0;
            gen0 <= 8'd0; gen1 <= 8'd0;
            count0 <= 3'd0; count1 <= 3'd0;
            pidx0 <= 2'd0; pidx1 <= 2'd0; held_n0 <= 2'd0; held_n1 <= 2'd0;
            widx0 <= 3'd0; widx1 <= 3'd0; hi0 <= 1'b0; hi1 <= 1'b0;
            cap0 <= 64'd0; cap1 <= 64'd0; capv0 <= 1'b0; capv1 <= 1'b0;
            pend0 <= 1'b0; pend1 <= 1'b0;
            stat_pend0 <= 1'b0; stat_pend1 <= 1'b0;
            stat_tk0 <= 16'd0; stat_tk1 <= 16'd0;
            stat_code0 <= 3'd0; stat_code1 <= 3'd0;
            rr_tok <= 1'b0;
        end else begin
            if (st0 == E_CHECK && st1 == E_CHECK) rr_tok <= ~rr_tok;

            // ---- Submission ----------------------------------------------
            if (req_valid && req_ready) begin
                if (req_op == 1'b0) begin
                    used0 <= 1'b1; st0 <= E_CHECK; declared0 <= 1'b0;
                    cancel_r0 <= 1'b0; ticket0 <= req_ticket; gen0 <= req_generation;
                    count0 <= {1'b0, req_count} + 3'd1;
                    pidx0 <= 2'd0; held_n0 <= 2'd0;
                    widx0 <= first_set(req_mask0); hi0 <= 1'b0; capv0 <= 1'b0;
                    pages0_0 <= req_logpage0; masks0_0 <= req_mask0;
                    pages0_1 <= req_logpage1; masks0_1 <= req_mask1;
                    pages0_2 <= req_logpage2; masks0_2 <= req_mask2;
                    pages0_3 <= req_logpage3; masks0_3 <= req_mask3;
                end else begin
                    used1 <= 1'b1; st1 <= E_CHECK; declared1 <= 1'b0;
                    cancel_r1 <= 1'b0; ticket1 <= req_ticket; gen1 <= req_generation;
                    count1 <= {1'b0, req_count} + 3'd1;
                    pidx1 <= 2'd0; held_n1 <= 2'd0;
                    widx1 <= first_set(req_mask0); hi1 <= 1'b0; capv1 <= 1'b0;
                    pages1_0 <= req_logpage0; masks1_0 <= req_mask0;
                    pages1_1 <= req_logpage1; masks1_1 <= req_mask1;
                    pages1_2 <= req_logpage2; masks1_2 <= req_mask2;
                    pages1_3 <= req_logpage3; masks1_3 <= req_mask3;
                end
            end

            // ---- Cancellation (wins only before declaration) -------------
            if (cancel_valid && cancel_op == 1'b0 && used0 &&
                !declared0 && st0 != E_FAULT) begin
                cancel_r0 <= 1'b1; st0 <= E_DONE;
                stat_pend0 <= 1'b1; stat_tk0 <= ticket0; stat_code0 <= 3'd2;
            end
            if (cancel_valid && cancel_op == 1'b1 && used1 &&
                !declared1 && st1 != E_FAULT) begin
                cancel_r1 <= 1'b1; st1 <= E_DONE;
                stat_pend1 <= 1'b1; stat_tk1 <= ticket1; stat_code1 <= 3'd2;
            end

            // ---- Operator 0 qualification / fetch / delivery -------------
            if (st0 == E_CHECK && cop == 1'b0) begin
                if (!dir_hit || ((dir_segmap & cur_mask0) != cur_mask0)) begin
                    st0 <= E_FAULT; stat_pend0 <= 1'b1;
                    stat_tk0 <= ticket0; stat_code0 <= 3'd1;
                end else begin
                    case (held_n0)
                        2'd0: slots0_0 <= dir_slot;
                        2'd1: slots0_1 <= dir_slot;
                        2'd2: slots0_2 <= dir_slot;
                        default: slots0_3 <= dir_slot;
                    endcase
                    if (held_n0 == count0-1) st0 <= E_FETCH;
                    held_n0 <= held_n0 + 2'd1;
                end
            end
            if (issue0) pend0 <= 1'b1;
            if (pend0 && !issue0) begin
                pend0 <= 1'b0; capv0 <= 1'b1;
                cap0 <= cur_slot0[0] ? r_b1_q : r_b0_q;
                st0 <= E_DELIVER;
            end
            if (hs0) begin
                declared0 <= 1'b1;
                if (!hi0) hi0 <= 1'b1;
                else begin
                    hi0 <= 1'b0; capv0 <= 1'b0;
                    if (has_above(cur_mask0, widx0)) begin
                        widx0 <= next_set(cur_mask0, widx0); st0 <= E_FETCH;
                    end else if (pidx0 != count0-1) begin
                        pidx0 <= pidx0 + 2'd1;
                        widx0 <= first_set((pidx0==2'd0)?masks0_1:
                                  (pidx0==2'd1)?masks0_2:masks0_3);
                        st0 <= E_FETCH;
                    end else begin
                        st0 <= E_DONE; stat_pend0 <= 1'b1;
                        stat_tk0 <= ticket0;
                        stat_code0 <= cancel_r0 ? 3'd2 : 3'd0;
                    end
                end
            end

            // ---- Operator 1 qualification / fetch / delivery -------------
            if (st1 == E_CHECK && cop == 1'b1) begin
                if (!dir_hit || ((dir_segmap & cur_mask1) != cur_mask1)) begin
                    st1 <= E_FAULT; stat_pend1 <= 1'b1;
                    stat_tk1 <= ticket1; stat_code1 <= 3'd1;
                end else begin
                    case (held_n1)
                        2'd0: slots1_0 <= dir_slot;
                        2'd1: slots1_1 <= dir_slot;
                        2'd2: slots1_2 <= dir_slot;
                        default: slots1_3 <= dir_slot;
                    endcase
                    if (held_n1 == count1-1) st1 <= E_FETCH;
                    held_n1 <= held_n1 + 2'd1;
                end
            end
            if (issue1) pend1 <= 1'b1;
            if (pend1 && !issue1) begin
                pend1 <= 1'b0; capv1 <= 1'b1;
                cap1 <= cur_slot1[0] ? r_b1_q : r_b0_q;
                st1 <= E_DELIVER;
            end
            if (hs1) begin
                declared1 <= 1'b1;
                if (!hi1) hi1 <= 1'b1;
                else begin
                    hi1 <= 1'b0; capv1 <= 1'b0;
                    if (has_above(cur_mask1, widx1)) begin
                        widx1 <= next_set(cur_mask1, widx1); st1 <= E_FETCH;
                    end else if (pidx1 != count1-1) begin
                        pidx1 <= pidx1 + 2'd1;
                        widx1 <= first_set((pidx1==2'd0)?masks1_1:
                                  (pidx1==2'd1)?masks1_2:masks1_3);
                        st1 <= E_FETCH;
                    end else begin
                        st1 <= E_DONE; stat_pend1 <= 1'b1;
                        stat_tk1 <= ticket1;
                        stat_code1 <= cancel_r1 ? 3'd2 : 3'd0;
                    end
                end
            end

            // ---- Status retire --------------------------------------------
            if (status_valid && status_ready) begin
                if (stat_pend0 && stat_tk0 == status_ticket) begin
                    stat_pend0 <= 1'b0; used0 <= 1'b0; st0 <= E_FREE;
                end
                if (stat_pend1 && stat_tk1 == status_ticket) begin
                    stat_pend1 <= 1'b0; used1 <= 1'b0; st1 <= E_FREE;
                end
            end
        end
    end

    assign dbg_state = {st1, st0};
endmodule
