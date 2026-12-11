`timescale 1ns/1ps
module bridge_probe_tb;
    reg clk=0, reset=1, word_valid=0;
    reg [31:0] word_data=0;
    wire word_ready, frame_valid;
    wire [31:0] accepted_digest;
    wire [2:0] word_index;
    reg [31:0] words [0:31];
    integer mode, n, i, j, completed=0;
    reg [31:0] expected;
    bridge_probe dut(clk,reset,word_valid,word_ready,word_data,frame_valid,accepted_digest,word_index);
    always #5 clk=~clk;
    initial begin
        if (!$value$plusargs("bridge_case=%d",mode)) $finish_and_return(2);
        $readmemh("build/packets.mem",words);
        repeat(3) @(negedge clk);
        reset=0;
        for(n=0;n<4;n=n+1) begin
            expected=0;
            for(i=0;i<8;i=i+1) begin
                if(mode==2 && n==1 && i==3) begin
                    word_valid=0; reset=1;
                    repeat(3) @(negedge clk);
                    reset=0;
                    i=8;
                end else begin
                    word_data=words[8*n+i];
                    word_valid=1;
                    expected=expected^word_data;
                    @(posedge clk); #1;
                    if(!word_ready || frame_valid!==(i==7)) $finish_and_return(3);
                    if(i==7) begin
                        if(expected!==accepted_digest) $finish_and_return(4);
                        completed=completed+1;
                        $display("bridge case=%0d packet=%0d device_epoch=%0d sequence=%0d device_key=%08x",
                           mode,n,words[8*n+1],words[8*n+2],words[8*n+3]);
                    end
                    @(negedge clk);
                end
            end
            word_valid=0;
            for(j=0;j<2+n;j=j+1) @(negedge clk);
        end
        if(completed!==(mode==1 ? 4:3)) $finish_and_return(5);
        $display("bridge completed=%0d reset_abandoned_partial=%0d",completed,mode==2);
        $finish;
    end
endmodule
