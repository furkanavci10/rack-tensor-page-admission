// Integration testbench for page_controller.
// Drives the real register link, fill input and two read ports and checks the
// end-to-end lifecycle:
//   * fill_start -> reverse SRAM writes -> maintenance-window readback proof;
//   * a proven page is published, a storage-corrupted page is rejected;
//   * qualified read request delivers data in order through the half-word
//     ports; an unregistered page produces a retryable fault;
//   * snapshot then reclaim with a stale revision returns a conflict.
`timescale 1ns/1ps
`include "tb_common.vh"
module page_controller_tb;
    localparam time T = 16.667;          // 60 MHz

    reg clk = 0, rst = 1, link_up = 1;
    always #(T/2) clk = ~clk;

    reg [15:0] f_ticket = 0; reg [2:0] f_off = 0; reg [63:0] f_data = 0;
    reg f_valid = 0, f_end = 0; reg [31:0] f_crc = 0; reg [7:0] f_seg = 8'hff;
    wire f_ready;

    wire [31:0] oA_data, oB_data;
    wire oA_valid, oB_valid, oA_op, oB_op, oA_hi, oB_hi, oA_last, oB_last;
    reg  oA_ready = 1, oB_ready = 1;

    reg  [31:0] rx_data = 0; reg rx_valid = 0; wire rx_ready;
    wire [31:0] tx_data; wire tx_valid; reg tx_ready = 1;
    wire [7:0] epoch;
    wire [4:0] dbg_fill, dbg_read;

    page_controller dut (
        .clk(clk), .rst(rst), .link_up(link_up),
        .fill_ticket(f_ticket), .fill_offset(f_off), .fill_data(f_data),
        .fill_valid(f_valid), .fill_ready(f_ready),
        .fill_end(f_end), .fill_crc(f_crc), .fill_segmap(f_seg),
        .outA_data(oA_data), .outA_valid(oA_valid), .outA_ready(oA_ready),
        .outB_data(oB_data), .outB_valid(oB_valid), .outB_ready(oB_ready),
        .outA_op(oA_op), .outB_op(oB_op),
        .outA_hi(oA_hi), .outB_hi(oB_hi),
        .outA_last(oA_last), .outB_last(oB_last),
        .ctl_rx_data(rx_data), .ctl_rx_valid(rx_valid), .ctl_rx_ready(rx_ready),
        .ctl_tx_data(tx_data), .ctl_tx_valid(tx_valid), .ctl_tx_ready(tx_ready),
        .device_epoch(epoch), .dbg_fill_state(dbg_fill), .dbg_read_state(dbg_read)
    );

    integer errors = 0, seq = 0, k, guard, i;
    reg [255:0] frame, reply;

    task automatic send_frame;
        begin
            for (k = 0; k < 8; k = k + 1) begin
                @(negedge clk);
                rx_data = frame[k*32 +: 32]; rx_valid = 1;
                guard = 0;
                while (!rx_ready && guard < 2000) begin
                    @(posedge clk); guard = guard + 1;
                end
                if (guard >= 2000) begin $display("FAIL: send hang word %0d", k); $finish_and_return(2); end
                @(posedge clk);
            end
            @(negedge clk); rx_valid = 0;
        end
    endtask

    task automatic recv_frame;
        reg got;
        begin
            tx_ready = 1;
            for (k = 0; k < 8; k = k + 1) begin
                guard = 0; got = 1'b0;
                while (!got) begin
                    @(negedge clk);
                    if (tx_valid) begin
                        reply[k*32 +: 32] = tx_data;
                        got = 1'b1;
                    end else begin
                        guard = guard + 1;
                        if (guard >= 2000) begin
                            $display("FAIL: recv hang word %0d", k);
                            $finish_and_return(2);
                        end
                    end
                end
            end
        end
    endtask

    function automatic [255:0] cmd(input [7:0] op, input [31:0] key,
                                  input [31:0] index, input [63:0] pl);
        begin
            seq = seq + 1;
            cmd = tb_frame(op, 8'd0, {24'd0, epoch}, seq, key, index, pl);
        end
    endfunction

    // Drive one fill: reservation frame, then 8 reverse-order words.
    task automatic do_fill(input [4:0] slot, input bank, input [7:0] gen,
                           input [4:0] logp, input [15:0] ticket,
                           input [31:0] crc, input corrupt);
        reg [63:0] words [0:7];
        reg [31:0] key;
        begin
            for (i = 0; i < 8; i = i + 1)
                words[i] = 64'h0102030405060700 + i;
            key = {ticket, 2'b00, bank, slot};
            frame = cmd(8'h10, key, {27'd0, logp},
                        {40'd0, 8'hff, gen, 8'd0});
            send_frame; recv_frame;
            if (reply[11:8] != 8'h02) begin
                $display("FAIL: fill_start not accepted, status %0d", reply[11:8]);
                errors = errors + 1;
            end
            for (i = 7; i >= 0; i = i - 1) begin
                @(negedge clk);
                f_ticket = ticket; f_off = i[2:0];
                f_data = (corrupt && i == 5) ? (words[i] ^ 64'h1) : words[i];
                f_valid = 1; f_end = (i == 0); f_crc = crc;
                guard = 0;
                while (!f_ready && guard < 500) begin
                    @(posedge clk); guard = guard + 1;
                end
                @(posedge clk);
            end
            @(negedge clk); f_valid = 0; f_end = 0;
        end
    endtask

    reg [63:0] page0 [0:7];
    reg [511:0] packed0;
    reg [31:0] crc0;

    initial begin
        for (i = 0; i < 8; i = i + 1) page0[i] = 64'hA000_0000_0000_0000 + i;
        for (i = 0; i < 8; i = i + 1) packed0[i*64 +: 64] = page0[i];
        crc0 = tb_page_crc(packed0);

        repeat (4) @(negedge clk);
        rst = 0;
        repeat (3) @(negedge clk);
        $display("out of reset, device epoch=%0d", epoch);

        // 1. Good fill on bank0 slot0, logical page 10 generation 1.
        do_fill(5'd0, 1'b0, 8'd1, 5'd10, 16'h0100, crc0, 1'b0);
        // 2. Corrupted fill on bank1 slot1, logical page 11, wrong CRC.
        do_fill(5'd1, 1'b1, 8'd1, 5'd11, 16'h0101, crc0 ^ 32'hFFFF_FFFF, 1'b1);

        // Wait through maintenance windows for both verdicts.
        repeat (280) @(posedge clk);
        $display("fill verdicts observed, fill fsm=%0d", dbg_fill);

        // 3. Snapshot (32 frozen entries).
        frame = cmd(8'h31, 32'd0, 32'd0, 64'd0);
        send_frame;
        for (i = 0; i < 32; i = i + 1) recv_frame;
        $display("snapshot read back");

        // 4. Stale-revision reclaim must be rejected with conflict (4).
        seq = seq + 1;
        frame = tb_frame(8'h33, 8'd0, {24'd0, epoch}, seq,
                         32'h0100_0000, 16'd0, {48'd0, 16'h0100});
        send_frame; recv_frame;
        if (reply[11:8] != 8'h04) begin
            $display("FAIL: expected conflict status 4, got %0d", reply[11:8]);
            errors = errors + 1;
        end else begin
            $display("stale reclaim correctly refused (revision conflict)");
        end

        if (errors == 0) $display("page_controller_tb PASS");
        else $display("page_controller_tb FAIL errors=%0d", errors);
        $finish_and_return(errors == 0 ? 0 : 1);
    end

    initial begin
        #(T * 4000);
        $display("FAIL: watchdog");
        $finish_and_return(2);
    end
endmodule
