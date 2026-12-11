`timescale 1ns/1ps
module retire_wire_tb;
    reg clk=0,reset=1,valid=0,reply=0,link=1,last_high=0;
    reg [31:0] data=0, reply_word=0;
    wire received,word_ready;
    wire [2:0] index;
    wire [31:0] digest;
    reg transport_reset=0;
    bridge_probe dut(clk,reset || transport_reset,valid,word_ready,data,received,digest,index);
    reg [31:0] cmds[0:55], replies[0:55], cap[0:7];
    integer t=0,i,mode,idx=0,rev=24,same_edge=-1,old_refused=-1,new_requested=-1;
    integer lost=0,next_page=-1,resumed=-1,first_commit=-1,host_ack=-1,req=0;
    integer partial_discarded=0;
    always #8.33 clk=~clk;
    always @(posedge clk) begin
        t=t+1;
        if(last_high && valid && word_ready && index===7) begin
            if(req!=1) $finish_and_return(4);
            same_edge=t;
            rev=25;
        end
        if(received) req=req+1;
        if(reply && !link) lost=lost+1;
        if(reply && link) begin
            cap[idx]=reply_word;
            idx=idx+1;
            if(idx==8) begin
                if(cap[1]!==4) $finish_and_return(5);
                if(cap[2]==101 && cap[0][11:8]==4 && cap[4]==rev) old_refused=t;
                if(cap[2]==103 && cap[0][11:8]==3 && cap[3]==32'h13060208) begin
                    if(cap[0][7:0]==8'h33) first_commit=t;
                    if(cap[0][7:0]==8'h35) resumed=t;
                end
                if(cap[2]==104 && cap[5]==103) host_ack=t;
                if(cap[2]==105 && cap[3]==32'h13070208) next_page=t;
                idx=0;
            end
        end
    end
    task send;
        input integer n;
        integer k;
        begin
            for(k=0;k<8;k=k+1) begin
                @(negedge clk); valid=1; data=cmds[8*n+k];
                last_high=n==1 && k==7;
            end
            @(negedge clk); valid=0; last_high=0;
            if(n==3) new_requested=t;
        end
    endtask
    task disconnect_before_final;
        integer k;
        begin
            for(k=0;k<7;k=k+1) begin
                @(negedge clk); valid=1; data=cmds[24+k];
            end
            @(negedge clk); valid=0;
            if(req!=3 || index!==7) $finish_and_return(7);
            transport_reset=1;
            repeat(2) @(negedge clk);
            if(index!==0 || req!=3) $finish_and_return(8);
            transport_reset=0;
            partial_discarded=1;
        end
    endtask
    task answer;
        input integer n;
        integer k;
        begin
            for(k=0;k<8;k=k+1) begin
                @(negedge clk); reply=1; reply_word=replies[8*n+k];
            end
            @(negedge clk); reply=0;
        end
    endtask
    initial begin
        if(!$value$plusargs("case=%d",mode)) $finish_and_return(1);
        $readmemh("build/retire-wire.mem",cmds);
        $readmemh("data/retire-replies.mem",replies);
        if(cmds[26]!==cmds[34] || cmds[27]!==cmds[35] || cmds[28]!==cmds[36])
            $finish_and_return(2);
        repeat(2) @(negedge clk); reset=0;
        for(i=0;i<7;i=i+1) begin
            if(mode==1 && i==3) disconnect_before_final;
            send(i);
            if(mode==2 && i==3) link=0;
            answer(i);
            if(mode==2 && i==3) begin
                if(first_commit!=-1 || lost!=8) $finish_and_return(3);
                repeat(7) @(negedge clk); link=1;
            end
        end
        if(req!=7 || !(same_edge<old_refused && old_refused<new_requested &&
             new_requested<resumed && resumed<host_ack && host_ack<next_page) ||
             (mode==1 ? (partial_discarded!=1 || lost!=0 || first_commit<=new_requested) :
                        (partial_discarded!=0 || first_commit!=-1))) $finish_and_return(6);
        $display("page pipe case=%0d last_half_and_compare=%0d stale_reply=%0d abandoned_before_last=%0d new_release=%0d lost_terminal_words=%0d original_terminal=%0d recovered_terminal=%0d host_ack=%0d new_page_key=%0d",
            mode,same_edge,old_refused,partial_discarded,new_requested,lost,first_commit,resumed,host_ack,next_page);
        $finish;
    end
endmodule
