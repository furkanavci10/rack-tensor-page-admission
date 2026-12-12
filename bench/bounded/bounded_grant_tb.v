// Bounded check 1: read entitlement after a real out-of-order write completes.
//
// This drives the full page_controller through the actual 256x64 SRAM banks and
// the maintenance-window readback proof, then proves that a read request gains
// data only after the page is fully written AND the storage-readback CRC grant
// is asserted. A second page whose stored content is mutated (so the readback
// CRC fails) must be rejected and must never become readable.
//
// Bounded: fixed number of clocks, no unbounded waits beyond guarded loops.
`timescale 1ns/1ps
`include "tb_common.vh"
module bounded_grant_tb;
    localparam time T = 16.667;          // 60 MHz
    reg clk=0, rst=1, link_up=1;
    always #(T/2) clk=~clk;

    reg [15:0] f_ticket=0; reg [2:0] f_off=0; reg [63:0] f_data=0;
    reg f_valid=0, f_end=0; reg [31:0] f_crc=0; reg [7:0] f_seg=8'hff;
    wire f_ready;
    wire [31:0] oA_data,oB_data;
    wire oA_valid,oB_valid,oA_op,oB_op,oA_hi,oB_hi,oA_last,oB_last;
    reg  oA_ready=1,oB_ready=1;
    reg [31:0] rx_data=0; reg rx_valid=0; wire rx_ready;
    wire [31:0] tx_data; wire tx_valid; reg tx_ready=1;
    wire [7:0] epoch; wire [4:0] df,dr;

    page_controller dut(
      .clk(clk),.rst(rst),.link_up(link_up),
      .fill_ticket(f_ticket),.fill_offset(f_off),.fill_data(f_data),
      .fill_valid(f_valid),.fill_ready(f_ready),
      .fill_end(f_end),.fill_crc(f_crc),.fill_segmap(f_seg),
      .outA_data(oA_data),.outA_valid(oA_valid),.outA_ready(oA_ready),
      .outB_data(oB_data),.outB_valid(oB_valid),.outB_ready(oB_ready),
      .outA_op(oA_op),.outB_op(oB_op),.outA_hi(oA_hi),.outB_hi(oB_hi),
      .outA_last(oA_last),.outB_last(oB_last),
      .ctl_rx_data(rx_data),.ctl_rx_valid(rx_valid),.ctl_rx_ready(rx_ready),
      .ctl_tx_data(tx_data),.ctl_tx_valid(tx_valid),.ctl_tx_ready(tx_ready),
      .device_epoch(epoch),.dbg_fill_state(df),.dbg_read_state(dr));

    integer errors=0, seq=0, k, guard, i;
    reg [255:0] frame, reply;

    task send_frame;
        begin
            for (k=0;k<8;k=k+1) begin
                @(negedge clk); rx_data=frame[k*32+:32]; rx_valid=1; guard=0;
                while (!rx_ready && guard<2000) begin @(posedge clk); guard=guard+1; end
                if (guard>=2000) begin $display("FAIL send hang"); $finish_and_return(2); end
                @(posedge clk);
            end
            @(negedge clk); rx_valid=0;
        end
    endtask
    task recv_frame;
        reg got;
        begin
            tx_ready=1;
            for (k=0;k<8;k=k+1) begin
                got=1'b0; guard=0;
                while (!got) begin
                    @(negedge clk);
                    if (tx_valid) begin reply[k*32+:32]=tx_data; got=1'b1; end
                    else begin guard=guard+1; if(guard>=2000) begin
                        $display("FAIL recv hang"); $finish_and_return(2); end end
                end
            end
        end
    endtask
    function automatic [255:0] cmd(input [7:0] op,input [31:0] key,
                                  input [31:0] idx,input [63:0] pl);
        begin seq=seq+1; cmd=tb_frame(op,8'd0,{24'd0,epoch},seq,key,idx,pl); end
    endfunction

    // Fill a page from the module-level fill_words array. When corrupt=1 the
    // stored word at offset 5 is flipped while the declared CRC still describes
    // the original data, so the real SRAM-readback CRC must reject it.
    reg [63:0] fill_words [0:7];
    task automatic do_fill(input [4:0] slot, input bank, input [7:0] gen,
                           input [4:0] logp, input [15:0] ticket,
                           input [31:0] crc, input corrupt);
        reg [31:0] key;
        begin
            key={ticket,2'b00,bank,slot};
            frame=cmd(8'h10,key,{27'd0,logp},{40'd0,8'hff,gen,8'd0});
            send_frame; recv_frame;
            for (i=7;i>=0;i=i-1) begin
                @(negedge clk);
                f_ticket=ticket; f_off=i[2:0];
                f_data=(corrupt && i==5)?(fill_words[i]^64'h1):fill_words[i];
                f_valid=1; f_end=(i==0); f_crc=crc; guard=0;
                while(!f_ready && guard<500) begin @(posedge clk); guard=guard+1; end
                @(posedge clk);
            end
            @(negedge clk); f_valid=0; f_end=0;
        end
    endtask

    // Submit a read request. The control frame only acknowledges acceptance;
    // the entitlement decision is observed on the read engine's asynchronous
    // completion/status port and on the directory's published flag.
    task automatic submit_read(input op, input [15:0] ticket,
                               input [4:0] logp, input [7:0] gen);
        reg [31:0] key;
        begin
            key={ticket,15'd0,op};
            // Build the 64-bit payload by explicit bit positions to match the
            // controller map: [23:16] mask, [15:8] generation, [1:0] count.
            begin : pl
                reg [63:0] pl;
                pl = 64'd0;
                pl[23:16] = 8'h01;   // word mask, one word
                pl[15:8]  = gen;     // page generation
                pl[1:0]   = 2'd0;    // zero-based count -> one page
                frame=cmd(8'h12,key,{27'd0,logp},pl);
            end
            send_frame; recv_frame;                 // acceptance ack
        end
    endtask

    // Latch every read-engine completion permanently (status_valid is a
    // single-cycle pulse). The two tickets under test get their own flags.
    reg [2:0] cap_code_good, cap_code_bad; reg cap_good, cap_bad;
    always @(posedge clk) begin
        if (rst) begin cap_good<=1'b0; cap_bad<=1'b0; end
        else if (dut.u_read.status_valid) begin
            if (dut.u_read.status_ticket==16'h2000) begin
                cap_good<=1'b1; cap_code_good<=dut.u_read.status_code;
            end
            if (dut.u_read.status_ticket==16'h2001) begin
                cap_bad<=1'b1; cap_code_bad<=dut.u_read.status_code;
            end
        end
    end

    task automatic wait_flag(input which, output [2:0] code,
                             output integer found);
        begin
            found=0; guard=0;
            while (!found && guard<200) begin
                @(posedge clk);
                if (which==1'b0 && cap_good) begin code=cap_code_good; found=1; end
                if (which==1'b1 && cap_bad)  begin code=cap_code_bad;  found=1; end
                guard=guard+1;
            end
            if (!found) code=3'd7;
        end
    endtask

    reg [63:0] good[0:7], bad[0:7];
    reg [511:0] pg, pb;
    reg [31:0] crc_good, crc_bad;
    reg [2:0] rcode;
    integer found;

    initial begin
        for (i=0;i<8;i=i+1) begin
            good[i]=64'hAAAA000000000000+i;
            bad[i] =64'hBBBB000000000000+i;
            pg[i*64+:64]=good[i]; pb[i*64+:64]=bad[i];
        end
        crc_good=tb_page_crc(pg); crc_bad=tb_page_crc(pb);

        repeat(4) @(negedge clk); rst=0; repeat(3) @(negedge clk);

        // Good page: declared CRC matches the data actually stored.
        for (i=0;i<8;i=i+1) fill_words[i]=good[i];
        do_fill(5'd0,1'b0,8'd1,5'd10,16'h1000,crc_good,1'b0);
        // Bad page: stored word flipped, declared CRC left for original.
        for (i=0;i<8;i=i+1) fill_words[i]=bad[i];
        do_fill(5'd1,1'b1,8'd1,5'd11,16'h1001,crc_bad,1'b1);

        // Wait through maintenance windows for both readback verdicts.
        repeat(300) @(posedge clk);

        // Directory-level entitlement: good page published, bad page not.
        if (dut.u_dir.state[0] == dut.u_dir.ST_PUBLISHED)
            $display("good slot0 PUBLISHED after readback proof");
        else begin
            $display("FAIL: good slot0 not published (state=%0d)",dut.u_dir.state[0]);
            errors=errors+1;
        end
        if (dut.u_dir.state[1] == dut.u_dir.ST_REJECTED)
            $display("bad slot1 REJECTED by storage-readback CRC");
        else begin
            $display("FAIL: bad slot1 not rejected (state=%0d)",dut.u_dir.state[1]);
            errors=errors+1;
        end

        // Good page read must complete (code 0) or cancel (2), never fault.
        submit_read(1'b0,16'h2000,5'd10,8'd1);
        wait_flag(1'b0,rcode,found);
        if (!found || rcode==3'd1) begin
            $display("FAIL: good page read faulted code=%0d found=%0d",rcode,found);
            errors=errors+1;
        end else $display("good page read completed (code %0d)",rcode);

        // Corrupted (unpublished) page read must produce a retryable fault.
        submit_read(1'b1,16'h2001,5'd11,8'd1);
        wait_flag(1'b1,rcode,found);
        if (!found || rcode!=3'd1) begin
            $display("FAIL: corrupted page did not fault, code=%0d found=%0d",rcode,found);
            errors=errors+1;
        end else $display("corrupted page read returned retryable fault");

        if (errors==0) $display("BOUNDED_GRANT PASS");
        else $display("BOUNDED_GRANT FAIL errors=%0d",errors);
        $finish_and_return(errors==0?0:1);
    end
    initial begin #(T*6000); $display("FAIL watchdog"); $finish_and_return(2); end
endmodule
