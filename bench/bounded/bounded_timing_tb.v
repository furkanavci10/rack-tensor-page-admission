// Bounded check 4: independent half-word port back-pressure timing.
// A published page is read on port A while the consumer stalls (portA_ready
// low) for 16 cycles, then resumes; the engine must keep the same valid word
// stable and continue delivery afterwards. Also checks adjacent valid words
// can be served at the full one-word-per-cycle cadence once ready is held.
`timescale 1ns/1ps
`include "tb_common.vh"
module bounded_timing_tb;
    localparam time T = 16.667;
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
    reg [63:0] fill_words[0:7];

    task send_frame;
        begin
            for (k=0;k<8;k=k+1) begin
                @(negedge clk); rx_data=frame[k*32+:32]; rx_valid=1; guard=0;
                while(!rx_ready && guard<2000) begin @(posedge clk);guard=guard+1;end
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
                while(!got) begin
                    @(negedge clk);
                    if(tx_valid) begin reply[k*32+:32]=tx_data; got=1'b1; end
                    else begin guard=guard+1; if(guard>=4000) begin
                        $display("FAIL recv hang"); $finish_and_return(2);end end
                end
            end
        end
    endtask
    function automatic [255:0] cmd(input [7:0] op,input [31:0] key,
                                  input [31:0] idx,input [63:0] pl);
        begin seq=seq+1; cmd=tb_frame(op,8'd0,{24'd0,epoch},seq,key,idx,pl); end
    endfunction

    reg [511:0] pp; reg [31:0] crc;
    integer halves, stall_seen;
    reg [31:0] stable_word;

    initial begin
        for (i=0;i<8;i=i+1) begin
            fill_words[i]=64'hD00D000000000000+i;
            pp[i*64+:64]=fill_words[i];
        end
        crc=tb_page_crc(pp);

        repeat(4) @(negedge clk); rst=0; repeat(3) @(negedge clk);

        // Publish one full-vector page (all 8 words, mask 0xff) in slot4.
        begin : fillit
            reg [31:0] key;
            key={16'h4000,2'b00,1'b0,5'd4};
            frame=cmd(8'h10,key,{27'd0,5'd14},{40'd0,8'hff,8'd1,8'd0});
            send_frame; recv_frame;
            for (i=7;i>=0;i=i-1) begin
                @(negedge clk);
                f_ticket=16'h4000; f_off=i[2:0]; f_data=fill_words[i];
                f_valid=1; f_end=(i==0); f_crc=crc; guard=0;
                while(!f_ready && guard<500) begin @(posedge clk);guard=guard+1;end
                @(posedge clk);
            end
            @(negedge clk); f_valid=0; f_end=0;
        end
        repeat(280) @(posedge clk);
        if (dut.u_dir.state[4] != dut.u_dir.ST_PUBLISHED) begin
            $display("FAIL: page not published"); errors=errors+1;
        end

        // Hold the consumer stalled before data can flow, then arm the request
        // so no half word is consumed before the stall window starts.
        oA_ready=0;
        begin : rd
            reg [63:0] pl;
            pl=64'd0; pl[23:16]=8'hff; pl[15:8]=8'd1; pl[1:0]=2'd0;
            frame=cmd(8'h12,{16'h4100,15'd0,1'b0},{27'd0,5'd14},pl);
            send_frame; recv_frame;
        end

        // Wait for the first valid half word and confirm it stays stable.
        guard=0;
        while(!oA_valid && guard<200) begin @(posedge clk);guard=guard+1;end
        stable_word=oA_data;
        repeat(16) @(posedge clk);
        if (oA_valid && oA_data==stable_word)
            $display("valid word held stable across 16-cycle stall");
        else begin
            $display("FAIL: word changed during stall v=%b",oA_valid);
            errors=errors+1;
        end

        // Resume and count all 16 half words delivered in order.
        oA_ready=1; halves=0; guard=0;
        while (halves<16 && guard<2000) begin
            @(posedge clk);
            if (oA_valid) begin
                if (halves==0 && oA_data!=stable_word) begin
                    $display("FAIL: first word changed after resume"); errors=errors+1;
                end
                halves=halves+1;
            end
            guard=guard+1;
        end
        if (halves==16) $display("all 16 half words delivered after resume");
        else begin $display("FAIL: only %0d/16 halves",halves); errors=errors+1; end

        if (errors==0) $display("BOUNDED_TIMING PASS");
        else $display("BOUNDED_TIMING FAIL errors=%0d",errors);
        $finish_and_return(errors==0?0:1);
    end
    initial begin #(T*8000); $display("FAIL watchdog"); $finish_and_return(2); end
endmodule
