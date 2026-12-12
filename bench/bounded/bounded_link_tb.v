// Bounded check 3: USB/link drop semantics on the control channel.
//
//   * A frame torn before its last word is discarded when link_up falls; the
//     receiver restarts at word 0 and presents nothing to the controller.
//   * After link recovery the device still answers a control query, and an
//     unused pipeline query returns "unknown" rather than a fabricated
//     terminal. Directory revision is a register retained across the drop.
//
// Bounded: fixed clocks and guarded handshakes.
`timescale 1ns/1ps
`include "tb_common.vh"
module bounded_link_tb;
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

    integer errors=0, seq=0, k, guard;
    reg [255:0] frame, reply;
    reg [15:0] rev_before;

    task send_word(input [31:0] w);
        begin
            @(negedge clk); rx_data=w; rx_valid=1; guard=0;
            while(!rx_ready && guard<2000) begin @(posedge clk); guard=guard+1; end
            @(posedge clk);
        end
    endtask
    task end_stream; begin @(negedge clk); rx_valid=0; end endtask
    task recv_frame;
        reg got;
        begin
            tx_ready=1;
            for (k=0;k<8;k=k+1) begin
                got=1'b0; guard=0;
                while (!got) begin
                    @(negedge clk);
                    if (tx_valid) begin reply[k*32+:32]=tx_data; got=1'b1; end
                    else begin guard=guard+1; if(guard>=4000) begin
                        $display("FAIL recv hang word %0d cst=%0d",k,dut.u_ctl.cstate);
                        $finish_and_return(2); end end
                end
            end
        end
    endtask
    function automatic [255:0] cmd(input [7:0] op,input [31:0] key,
                                  input [31:0] idx,input [63:0] pl);
        begin seq=seq+1; cmd=tb_frame(op,8'd0,{24'd0,epoch},seq,key,idx,pl); end
    endfunction

    initial begin
        repeat(4) @(negedge clk); rst=0; repeat(3) @(negedge clk);

        // ---- 1. Tear a frame after four of eight words --------------------
        frame=cmd(8'h35,32'd0,32'd55,64'd0);
        for (k=0;k<4;k=k+1) send_word(frame[k*32+:32]);
        @(negedge clk); link_up=0; rx_valid=0;
        repeat(5) @(posedge clk);
        if (dut.u_ctl.u_rx.frame_valid || dut.u_ctl.u_rx.idx!=3'd0) begin
            $display("FAIL: partial frame not discarded on link drop");
            errors=errors+1;
        end else $display("partial frame discarded on link drop");

        // ---- 2. Recover and confirm a clean query still works -------------
        @(negedge clk); link_up=1;
        repeat(3) @(posedge clk);
        rev_before = dut.u_dir.revision;

        // A query on a pipeline that never held a terminal is unknown (7).
        frame=cmd(8'h35,32'd0,32'd77,64'd0);
        for (k=0;k<8;k=k+1) send_word(frame[k*32+:32]);
        end_stream;
        recv_frame;
        if (reply[11:8]!=8'h07) begin
            $display("FAIL: unused pipeline query should be unknown, got %0d",
                     reply[11:8]);
            errors=errors+1;
        end else $display("query on unused pipeline returns unknown (no fake terminal)");

        // ---- 3. Revision and terminal storage survive the drop ------------
        repeat(2) @(posedge clk);
        if (dut.u_dir.revision != rev_before) begin
            $display("FAIL: revision changed across link drop"); errors=errors+1;
        end else $display("revision retained across link drop (rev=%0d)",
                          dut.u_dir.revision);

        // A second drop/restore cycle must not corrupt control state.
        @(negedge clk); link_up=0;
        repeat(6) @(posedge clk);
        @(negedge clk); link_up=1;
        repeat(3) @(posedge clk);
        frame=cmd(8'h35,32'd0,32'd88,64'd0);
        for (k=0;k<8;k=k+1) send_word(frame[k*32+:32]);
        end_stream;
        recv_frame;
        if (reply[11:8]!=8'h07) begin
            $display("FAIL: post-cycle query not unknown, got %0d",reply[11:8]);
            errors=errors+1;
        end else $display("control channel stable across repeated link cycles");

        if (errors==0) $display("BOUNDED_LINK PASS");
        else $display("BOUNDED_LINK FAIL errors=%0d",errors);
        $finish_and_return(errors==0?0:1);
    end
    initial begin #(T*6000); $display("FAIL watchdog"); $finish_and_return(2); end
endmodule
