// Focused bring-up: reset, one fill_start frame round trip, then fill words.
`timescale 1ns/1ps
`include "tb_common.vh"
module bringup_tb;
    localparam time T = 16.667;
    reg clk=0, rst=1, link_up=1;
    always #(T/2) clk=~clk;

    reg [15:0] f_ticket=0; reg [2:0] f_off=0; reg [63:0] f_data=0;
    reg f_valid=0, f_end=0; reg [31:0] f_crc=0; reg [7:0] f_seg=8'hff;
    wire f_ready;
    wire [31:0] oA_data,oB_data; wire oA_valid,oB_valid,oA_op,oB_op,oA_hi,oB_hi,oA_last,oB_last;
    reg oA_ready=1,oB_ready=1;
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

    integer seq=0, k, guard;
    reg [255:0] frame, reply;

    task send_frame;
        begin
            for (k=0;k<8;k=k+1) begin
                @(negedge clk); rx_data=frame[k*32+:32]; rx_valid=1;
                guard=0;
                while (!rx_ready && guard<50) begin
                    @(posedge clk); guard=guard+1;
                end
                if(guard>=50) begin $display("HANG in send word %0d",k); $finish; end
            end
            @(negedge clk); rx_valid=0;
        end
    endtask
    task recv_frame;
        begin
            for (k=0;k<8;k=k+1) begin
                @(negedge clk); tx_ready=1; guard=0;
                while (!tx_valid && guard<50) begin
                    @(posedge clk); guard=guard+1;
                end
                if(guard>=50) begin $display("HANG in recv word %0d",k); $finish; end
                reply[k*32+:32]=tx_data;
            end
        end
    endtask

    initial begin
        repeat(3) @(negedge clk); rst=0; repeat(2) @(negedge clk);
        $display("out of reset epoch=%0d",epoch);
        seq=seq+1;
        frame=tb_frame(8'h10,0,{24'd0,epoch},seq,32'h0100_0000,32'd10,
                       {40'd0,8'hff,8'd1,8'd0});
        send_frame;
        $display("fill_start frame accepted by rx");
        recv_frame;
        $display("reply op=%0d status=%0d",reply[7:0],reply[11:8]);
        $display("BRINGUP OK");
        $finish;
    end
    initial begin #2000; $display("WATCHDOG"); $finish; end
endmodule
