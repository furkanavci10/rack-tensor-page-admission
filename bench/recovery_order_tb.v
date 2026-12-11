`timescale 1ns/1ps
module recovery_order_tb;
    reg clk=0,connected=1, reply=0, end_old=0, attempt=0, new_view=0, host_ack=0;
    reg [15:0] revision=24, compared=0;
    reg [31:0] packet_key=0;
    integer tick=0, mode, first=-1, lost=-1, retired=-1, conflict=-1, refresh=-1, release_at=-1, confirm_at=-1;
    always #8.33 clk=~clk;
    always @(posedge clk) begin
        tick=tick+1;
        if(reply && connected) begin
            if(packet_key!==32'h13060208) $finish_and_return(2);
            if(new_view && revision==25) refresh=tick;
            else if(first<0) first=tick;
        end
        if(reply && !connected) lost=tick;
        if(end_old) retired=tick;
        if(attempt) begin
            if(packet_key!==32'h13060208) $finish_and_return(3);
            if(compared!=revision) conflict=tick;
            else release_at=tick;
        end
        if(host_ack) begin
            if(packet_key!==32'h13070208 || release_at<0) $finish_and_return(4);
            confirm_at=tick;
        end
    end
    initial begin
        if (!$value$plusargs("recovery=%d",mode)) $finish_and_return(1);
        repeat(3) @(negedge clk);
        packet_key=32'h13060208; reply=1;
        @(negedge clk);
        connected=mode==1;
        @(negedge clk);
        reply=0;
        repeat(3) @(negedge clk);
        end_old=1; revision=25;
        @(negedge clk);
        end_old=0; connected=1; attempt=1; compared=24;
        @(negedge clk);
        attempt=0; reply=1; new_view=1;
        @(negedge clk);
        new_view=0; reply=0; attempt=1; compared=25;
        @(negedge clk);
        attempt=0; host_ack=1; packet_key=32'h13070208;
        @(negedge clk);
        if(!(first<retired && retired<conflict && conflict<refresh && refresh<release_at &&
              release_at<confirm_at) || (mode==2 ? lost<0 : lost!=-1)) $finish_and_return(5);
        $display("page recovery case=%0d snapshot=%0d lost_old_reply=%0d old_retired=%0d stale_compare=%0d refresh=%0d release_at=%0d new_epoch=%0d",
            mode,first,lost,retired,conflict,refresh,release_at,confirm_at);
        $finish;
    end
endmodule
