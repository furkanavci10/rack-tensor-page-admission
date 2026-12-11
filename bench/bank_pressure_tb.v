`timescale 1ns/1ps
module bank_pressure_tb;
    reg clk=0,rd0=0,rd1=0,wr=0;
    reg [7:0] ti0=0,ti1=0,fill_addr=0;
    reg [63:0] in_word=0;
    reg [63:0] b0 [0:255], b1 [0:255];
    reg [63:0] read0=0,read1=0;
    reg [15:0] ticket0=16'h0571,ticket1=16'h0572;
    integer t=0, cycle, mode, reads0=0,reads1=0,writes=0,collisions=0, held=0,late_old=-1;
    reg old_raw=0,hold0=0,bank1=0;
    always #8.33 clk=~clk;
    always @(posedge clk) begin
        t=t+1;
        if(hold0) held=held+1;
        if(old_raw) late_old=t;
        if(wr) begin
            if(bank1) b1[fill_addr]<=in_word;
            else b0[fill_addr]<=in_word;
            writes=writes+1;
        end
        if(rd0 && !hold0) begin
            reads0=reads0+1;
            read0<=b0[ti0];
        end
        if(rd1) begin
            reads1=reads1+1;
            read1<=b0[ti1];
        end
        if ((rd0 && rd1 && !hold0) || (wr && !bank1 && ((rd0 && !hold0) || rd1)))
            collisions=collisions+1;
    end
    initial begin
        if(!$value$plusargs("bank=%d",mode)) $finish_and_return(1);
        for(cycle=0;cycle<48;cycle=cycle+1) begin
            @(negedge clk);
            hold0=cycle>=12 && cycle<28;
            old_raw=cycle==27;
            rd0=cycle%3==0;
            rd1=cycle%3==1;
            wr=cycle%3==2;
            ti0=8'd32+(cycle/6);
            ti1=8'd48+(cycle/6);
            fill_addr=8'd64+(cycle/3);
            bank1=mode==2;
            in_word={ticket0,ticket1,16'h0009,8'h00,cycle[7:0]};
        end
        @(negedge clk);
        rd0=0; rd1=0; wr=0; old_raw=0; hold0=0;
        if(reads0!=10 || reads1!=16 || writes!=16 || held!=16 ||
          collisions!=0 || late_old!=29) $finish_and_return(2);
        $display("bank case=%0d readers=%0d/%0d accepted_fill=%0d held_a=%0d late_old=%0d local_writes=%0d simultaneous_bank_conflicts=%0d",
            mode,reads0,reads1,writes,held,late_old,mode==1?writes:0,collisions);
        $finish;
    end
endmodule
