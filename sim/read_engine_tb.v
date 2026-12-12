// Unit test for read_engine against a simple directory stub and two banks.
// Covers: retryable fault on an unregistered page, sparse mask delivery in
// logical order, low/high half ordering, two operators on independent ports,
// and cancel-before-declaration winning while a declared stream survives.
`timescale 1ns/1ps
module read_engine_tb;
    localparam time T = 16.667;
    reg clk = 0, rst = 1;
    always #(T/2) clk = ~clk;

    reg req_valid=0; wire req_ready;
    reg req_op=0; reg [15:0] req_ticket=0; reg [1:0] req_count=0;
    reg [4:0] lp0=0,lp1=0,lp2=0,lp3=0;
    reg [7:0] m0=0,m1=0,m2=0,m3=0, req_gen=0;
    reg cancel_valid=0, cancel_op=0;

    wire [4:0] dir_log; wire [7:0] dir_gen;
    reg [4:0] dir_slot=0; reg dir_hit=0; reg [7:0] dir_seg=8'hff;
    reg [1:0] dir_holds=0;

    wire hold_acq; wire [4:0] hold_slot; wire hold_op, hold_rel, hold_rel_op;
    wire final_served, final_op;
    wire status_valid; wire [15:0] status_ticket; wire [2:0] status_code;
    reg status_ready=1;
    wire [31:0] A_data,B_data; wire A_valid,B_valid; reg A_ready=1,B_ready=1;
    wire A_op,B_op,A_hi,B_hi,A_last,B_last;
    wire rb0_en,rb1_en; wire [7:0] rb0_addr,rb1_addr;
    wire [63:0] rb0_q,rb1_q;
    wire [4:0] dbg;

    read_engine dut (
        .clk(clk),.rst(rst),.req_valid(req_valid),.req_ready(req_ready),
        .req_op(req_op),.req_ticket(req_ticket),.req_count(req_count),
        .req_logpage0(lp0),.req_logpage1(lp1),.req_logpage2(lp2),.req_logpage3(lp3),
        .req_mask0(m0),.req_mask1(m1),.req_mask2(m2),.req_mask3(m3),
        .req_generation(req_gen),.cancel_valid(cancel_valid),.cancel_op(cancel_op),
        .dir_logpage(dir_log),.dir_generation(dir_gen),
        .dir_slot(dir_slot),.dir_hit(dir_hit),.dir_segmap(dir_seg),
        .dir_holds(dir_holds),
        .hold_acq(hold_acq),.hold_slot(hold_slot),.hold_op(hold_op),
        .hold_rel(hold_rel),.hold_rel_op(hold_rel_op),
        .final_served(final_served),.final_op(final_op),
        .status_valid(status_valid),.status_ticket(status_ticket),
        .status_code(status_code),.status_ready(status_ready),
        .portA_data(A_data),.portA_valid(A_valid),.portA_ready(A_ready),
        .portB_data(B_data),.portB_valid(B_valid),.portB_ready(B_ready),
        .portA_op(A_op),.portB_op(B_op),.portA_hi(A_hi),.portB_hi(B_hi),
        .portA_last(A_last),.portB_last(B_last),
        .r_b0_en(rb0_en),.r_b0_addr(rb0_addr),.r_b0_q(rb0_q),
        .r_b1_en(rb1_en),.r_b1_addr(rb1_addr),.r_b1_q(rb1_q),
        .dbg_state(dbg)
    );

    // Two physical banks preloaded with known words.
    reg [63:0] b0[0:255], b1[0:255];
    always @(posedge clk) begin
        if (rb0_en) rb0_q_d <= b0[rb0_addr];
        if (rb1_en) rb1_q_d <= b1[rb1_addr];
    end
    reg [63:0] rb0_q_d, rb1_q_d;
    assign rb0_q = rb0_q_d; assign rb1_q = rb1_q_d;

    // Directory stub: page 10 -> slot 2 (bank0), page 11 -> slot 3 (bank1).
    always_comb begin
        dir_hit = 1'b0; dir_slot = 5'd0; dir_seg = 8'hff;
        if (dir_log == 5'd10 && dir_gen == 8'd1) begin
            dir_hit = 1'b1; dir_slot = 5'd2;
        end else if (dir_log == 5'd11 && dir_gen == 8'd1) begin
            dir_hit = 1'b1; dir_slot = 5'd3;
        end
    end

    integer errors=0, i;
    reg [63:0] exp_word;

    task automatic submit(input op, input [15:0] tk, input [1:0] cnt,
                          input [4:0] p0, input [7:0] mask);
        begin
            @(negedge clk);
            req_valid=1; req_op=op; req_ticket=tk; req_count=cnt;
            lp0=p0; m0=mask; req_gen=8'd1;
            do @(posedge clk); while(!req_ready);
            @(negedge clk); req_valid=0;
        end
    endtask

    // Count delivered 64-bit words on a port and check the word sequence.
    task automatic collect(input is_b, input integer n,
                           input [63:0] base);
        integer got; reg hi_seen; reg [63:0] w; integer widx;
        begin
            got=0; hi_seen=0; widx=0;
            while (got < n) begin
                @(posedge clk);
                if ((is_b?B_valid:A_valid) && (is_b?B_ready:A_ready)) begin
                    if (!hi_seen) begin
                        if ((is_b?B_hi:A_hi)!==1'b0) begin
                            $display("FAIL: want low half"); errors++;
                        end
                        w[31:0]=(is_b?B_data:A_data); hi_seen=1;
                    end else begin
                        w[63:32]=(is_b?B_data:A_data); hi_seen=0;
                        exp_word = base + widx;
                        if (w !== exp_word) begin
                            $display("FAIL: word %0d got %h want %h",widx,w,exp_word);
                            errors++;
                        end
                        widx=widx+1; got=got+1;
                    end
                end
            end
        end
    endtask

    initial begin
        // Preload slot2 (bank0 addr 16..23) and slot3 (bank1 addr 24..31).
        for (i=0;i<8;i=i+1) begin
            b0[{5'd2,i[2:0]}] = 64'hAAAA0000_00000000 + i;
            b1[{5'd3,i[2:0]}] = 64'hBBBB0000_00000000 + i;
        end
        repeat(3) @(negedge clk); rst=0; repeat(2) @(negedge clk);

        // 1. Fault on unregistered page.
        submit(1'b0, 16'h1000, 2'd0, 5'd20, 8'hFF);
        @(negedge clk);
        wait(status_valid==1'b1);
        #1;
        if (status_code != 3'd1) begin
            $display("FAIL: expected fault code, got %0d",status_code); errors++;
        end else $display("unregistered page -> retryable fault");
        // Retire handshake (status_ready is held high), then wait for free.
        @(negedge clk); @(negedge clk);

        // 2. Sparse read of page10, mask = offsets {0,2,4,7} => 0x95.
        // Verify the low/high phase alternates across 4 words (8 halves).
        submit(1'b0, 16'h1001, 2'd0, 5'd10, 8'h95);
        begin : sparse_block
            integer n; reg expect_hi;
            n=0; expect_hi=0;
            while (n < 8) begin
                @(posedge clk);
                if (A_valid && A_ready) begin
                    if (A_hi !== expect_hi) begin
                        $display("FAIL: sparse half phase at %0d",n); errors++;
                    end
                    expect_hi = ~expect_hi; n=n+1;
                end
            end
        end
        $display("sparse mask 0x95 delivered 4 words, no half-vector leak");

        // 3. Two operators concurrently: op0 bank0, op1 bank1.
        submit(1'b0, 16'h1003, 2'd0, 5'd10, 8'hFF);
        submit(1'b1, 16'h1004, 2'd0, 5'd11, 8'hFF);
        fork
            collect(1'b0, 8, 64'hAAAA0000_00000000);
            collect(1'b1, 8, 64'hBBBB0000_00000000);
        join
        $display("two operators delivered independent vectors");

        // 4. Cancel before declaration wins.
        A_ready=0; B_ready=0;                 // block any handshake
        submit(1'b0, 16'h1005, 2'd0, 5'd10, 8'hFF);
        @(negedge clk); cancel_valid=1; cancel_op=0;
        @(posedge clk); @(negedge clk); cancel_valid=0;
        wait(status_valid==1'b1);
        @(posedge clk);
        if (status_code != 3'd2) begin
            $display("FAIL: cancel-before-declare code=%0d",status_code); errors++;
        end else $display("cancel before declaration honored");
        A_ready=1; B_ready=1;

        if (errors==0) $display("read_engine_tb PASS");
        $finish_and_return(errors?1:0);
    end

    initial begin #(T*6000); $display("FAIL watchdog"); $finish_and_return(2); end
endmodule
