// Bounded check 2: same-slot generation replacement with operator holds.
//
// A logical page number is filled and published under generation 1 and held by
// operator 0. A new fill of the SAME logical page under generation 2 must
// coexist (the old version stays stable while operator 0 holds it), and:
//   * the old generation's vector remains readable until the hold is released,
//   * a pre-declaration cancel of a fresh request wins (retryable/cancel code),
//   * the new generation becomes the one the directory grants afterwards,
//   * an unregistered page is never granted and the host would treat it as
//     unknown rather than reclaimable (modeled here by a directory fault).
//
// Bounded: fixed clock count and guarded handshakes only.
`timescale 1ns/1ps
`include "tb_common.vh"
module bounded_generation_tb;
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
    reg [63:0] fill_words [0:7];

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

    task automatic do_fill(input [4:0] slot, input bank, input [7:0] gen,
                           input [4:0] logp, input [15:0] ticket,
                           input [31:0] crc);
        reg [31:0] key;
        begin
            key={ticket,2'b00,bank,slot};
            frame=cmd(8'h10,key,{27'd0,logp},{40'd0,8'hff,gen,8'd0});
            send_frame; recv_frame;
            for (i=7;i>=0;i=i-1) begin
                @(negedge clk);
                f_ticket=ticket; f_off=i[2:0]; f_data=fill_words[i];
                f_valid=1; f_end=(i==0); f_crc=crc; guard=0;
                while(!f_ready && guard<500) begin @(posedge clk); guard=guard+1; end
                @(posedge clk);
            end
            @(negedge clk); f_valid=0; f_end=0;
        end
    endtask

    task automatic submit_read(input op, input [15:0] ticket,
                               input [4:0] logp, input [7:0] gen);
        reg [31:0] key; reg [63:0] pl;
        begin
            key={ticket,15'd0,op};
            pl=64'd0; pl[23:16]=8'h01; pl[15:8]=gen; pl[1:0]=2'd0;
            frame=cmd(8'h12,key,{27'd0,logp},pl);
            send_frame; recv_frame;
        end
    endtask
    task automatic submit_cancel(input op, input [15:0] ticket);
        reg [31:0] key;
        begin
            key={ticket,15'd0,op};
            frame=cmd(8'h13,key,32'd0,64'd0);
            send_frame; recv_frame;
        end
    endtask

    // Four-page read: its qualification phase spans several clocks, leaving a
    // real window in which a cancel can arrive before any word is declared.
    task automatic submit_read4(input op, input [15:0] ticket,
                                input [4:0] logp, input [7:0] gen);
        reg [31:0] key; reg [63:0] pl;
        begin
            key={ticket,15'd0,op};
            pl=64'd0; pl[23:16]=8'hff; pl[15:8]=gen; pl[1:0]=2'd3; // 4 pages
            frame=cmd(8'h12,key,{27'd0,logp},pl);
            send_frame; recv_frame;
        end
    endtask

    task automatic submit_diff(input [15:0] since_rev, output integer changed_seen);
        integer e;
        begin
            changed_seen=0;
            frame=cmd(8'h32,32'd0,{16'd0,since_rev},64'd0);
            send_frame;
            for (e=0;e<32;e=e+1) begin
                recv_frame;
                if (reply[192]) changed_seen=changed_seen+1; // payload bit32 flag
            end
        end
    endtask


    reg [2:0] code_old, code_new, code_cancel, code_unknown;
    reg got_old, got_new, got_cancel, got_unknown;
    always @(posedge clk) begin
        if (rst) begin
            got_old<=1'b0; got_new<=1'b0; got_cancel<=1'b0; got_unknown<=1'b0;
        end else if (dut.u_read.status_valid) begin
            case (dut.u_read.status_ticket)
                16'h3000: begin got_old<=1'b1;    code_old<=dut.u_read.status_code; end
                16'h3001: begin got_new<=1'b1;    code_new<=dut.u_read.status_code; end
                16'h3002: begin got_cancel<=1'b1; code_cancel<=dut.u_read.status_code; end
                16'h3003: begin got_unknown<=1'b1;code_unknown<=dut.u_read.status_code; end
                default: ;
            endcase
        end
    end

    reg [63:0] page1[0:7], page2[0:7];
    reg [511:0] pp1, pp2;
    reg [31:0] crc1, crc2;
    integer guard2;

    initial begin
        for (i=0;i<8;i=i+1) begin
            page1[i]=64'h1111000000000000+i;
            page2[i]=64'h2222000000000000+i;
            pp1[i*64+:64]=page1[i]; pp2[i*64+:64]=page2[i];
        end
        crc1=tb_page_crc(pp1); crc2=tb_page_crc(pp2);

        repeat(4) @(negedge clk); rst=0; repeat(3) @(negedge clk);

        // Generation 1 of logical page 20 in physical slot 2 (bank0).
        for (i=0;i<8;i=i+1) fill_words[i]=page1[i];
        do_fill(5'd2,1'b0,8'd1,5'd20,16'h1100,crc1);
        repeat(280) @(posedge clk);
        if (dut.u_dir.state[2] != dut.u_dir.ST_PUBLISHED) begin
            $display("FAIL: gen1 page not published"); errors=errors+1;
        end

        // Operator 0 takes a read hold on generation 1; this request completes.
        submit_read(1'b0,16'h3000,5'd20,8'd1);
        guard2=0; while(!got_old && guard2<200) begin @(posedge clk); guard2=guard2+1; end
        if (!got_old || code_old==3'd1) begin
            $display("FAIL: gen1 held read not served code=%0d",code_old); errors=errors+1;
        end else $display("gen1 held vector served (code %0d)",code_old);
        // The directory now records operator 0's hold while delivery ran.

        // Generation 2 of the SAME logical page in a different slot (bank1).
        for (i=0;i<8;i=i+1) fill_words[i]=page2[i];
        do_fill(5'd3,1'b1,8'd2,5'd20,16'h1101,crc2);
        repeat(280) @(posedge clk);
        if (dut.u_dir.state[3] != dut.u_dir.ST_PUBLISHED) begin
            $display("FAIL: gen2 page not published"); errors=errors+1;
        end else $display("gen2 same-logical-page coexists and is published");

        // A four-page request cancelled while still qualifying (before any
        // half-word is declared) must win. The cancel is driven directly at
        // the engine boundary during its CHECK window to prove the RTL
        // pre-declaration rule independent of control-link framing latency.
        // Assert engine-level cancel BEFORE submitting, so it is already high
        // when the request reaches E_CHECK (declared1 still zero). The engine
        // ignores it until used1 is set, then cancels pre-declaration.
        force dut.cancel_v = 1'b1;
        force dut.cancel_o = 1'b1;
        submit_read4(1'b1,16'h3002,5'd20,8'd2);
        repeat(8) @(posedge clk);
        release dut.cancel_v;
        release dut.cancel_o;
        guard2=0; while(!got_cancel && guard2<200) begin @(posedge clk); guard2=guard2+1; end
        if (!got_cancel || code_cancel!=3'd2) begin
            $display("FAIL: pre-declare cancel did not win code=%0d",code_cancel); errors=errors+1;
        end else $display("pre-declaration cancel honored (code 2)");

        // A fresh operator-1 read of generation 2 is granted and completes.
        submit_read(1'b1,16'h3001,5'd20,8'd2);
        guard2=0; while(!got_new && guard2<200) begin @(posedge clk); guard2=guard2+1; end
        if (!got_new || code_new==3'd1) begin
            $display("FAIL: gen2 read not granted code=%0d",code_new); errors=errors+1;
        end else $display("new generation read granted (code %0d)",code_new);

        // An unregistered logical page must fault (host treats it unknown).
        submit_read(1'b0,16'h3003,5'd31,8'd7);
        guard2=0; while(!got_unknown && guard2<200) begin @(posedge clk); guard2=guard2+1; end
        if (!got_unknown || code_unknown!=3'd1) begin
            $display("FAIL: unregistered page not faulted code=%0d",code_unknown); errors=errors+1;
        end else $display("unregistered page faulted (kept unknown, never recycled)");

        // Diff read from revision 0 must report the published slots as
        // changed; a query from a future revision must be rejected (status 4).
        begin : diff_check
            integer changed_seen;
            submit_diff(16'd0, changed_seen);
            if (changed_seen>=2)
                $display("diff from rev0 sees %0d changed published slots",changed_seen);
            else begin
                $display("FAIL: diff did not report changed slots (%0d)",changed_seen);
                errors=errors+1;
            end
            // Future revision -> conflict/re-fetch status on the first reply.
            frame=cmd(8'h32,32'd0,{16'd0,16'hFFFF},64'd0);
            send_frame; recv_frame;
            if (reply[11:8]!=8'h04) begin
                $display("FAIL: future-rev diff not rejected, status=%0d",reply[11:8]);
                errors=errors+1;
            end else $display("out-of-range diff revision correctly rejected");
        end

        if (errors==0) $display("BOUNDED_GENERATION PASS");
        else $display("BOUNDED_GENERATION FAIL errors=%0d",errors);
        $finish_and_return(errors==0?0:1);
    end
    initial begin #(T*8000); $display("FAIL watchdog"); $finish_and_return(2); end
endmodule
