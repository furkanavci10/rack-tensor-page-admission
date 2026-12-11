`timescale 1ns/1ps
module trace_tb;
    reg clk=0, reset=1, source_valid=0;
    reg [127:0] source_payload=0;
    wire tapped_valid;
    wire [127:0] tapped_payload;
    reg [159:0] stimulus [0:4095];
    reg [159:0] raw;
    reg [31:0] current_tick=0;
    reg [127:0] expected;
    reg [63:0] digest=64'h0;
    reg [31:0] count_by_op [0:255];
    reg [1023:0] path;
    integer count, k, index, requested_tick;
    input_probe dut(clk,reset,source_valid,source_payload,tapped_valid,tapped_payload);
    always #5 clk=~clk;
    initial begin
        if (!$value$plusargs("wire=%s",path) || !$value$plusargs("rows=%d",count) ||
            count<2 || count>4096) $finish_and_return(2);
        $readmemh(path,stimulus,0,count-1);
        for(k=0;k<256;k=k+1) count_by_op[k]=0;
        repeat(2) @(negedge clk);
        reset=0;
        index=0;
        while(index<count) begin
            raw=stimulus[index];
            requested_tick=raw[159:128];
            if(requested_tick<current_tick) $finish_and_return(3);
            while(current_tick<requested_tick) begin
                @(negedge clk); current_tick=current_tick+1;
            end
            while(index<count && stimulus[index][159:128]==current_tick) begin
                raw=stimulus[index];
                expected=raw[127:0];
                source_payload=expected; source_valid=1;
                @(posedge clk); #1;
                if(tapped_valid!==1 || tapped_payload!==expected) $finish_and_return(4);
                digest={digest[56:0],digest[63:57]} ^ raw[63:0] ^ {raw[127:96],raw[95:64]};
                count_by_op[raw[127:120]]=count_by_op[raw[127:120]]+1;
                @(negedge clk);
                index=index+1;
            end
            source_valid=0;
        end
        @(posedge clk); #1;
        if(tapped_valid!==0) $finish_and_return(5);
        $write("pin stimulus rows=%0d last_tick=%0d digest=%016x ops=",count,current_tick,digest);
        for(k=0;k<256;k=k+1)
            if(count_by_op[k]!=0) $write("%0d/%0d ",k,count_by_op[k]);
        $display("");
        $finish;
    end
endmodule
