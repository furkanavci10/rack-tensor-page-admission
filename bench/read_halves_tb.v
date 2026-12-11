`timescale 1ns/1ps
module read_halves_tb;
    reg clk=0, av=0,bv=0,ar=1,br=1;
    reg [31:0] a=0,b=0;
    reg ah=0,bh=0;
    reg [63:0] complete_a=0, complete_b=0;
    integer mode,t=0,n,accepted_a=0,accepted_b=0,held_a=0,held_b=0,end_a=-1,end_b=-1;
    always #8.33 clk=~clk;
    always @(posedge clk) begin
        t=t+1;
        if(av && !ar) begin
            if(!ah || a!==32'h44556677) $finish_and_return(2);
            held_a=held_a+1;
        end
        if(bv && !br) begin
            if(!bh || b!==32'h89001122) $finish_and_return(3);
            held_b=held_b+1;
        end
        if(av && ar) begin
            if(ah) begin
                complete_a[63:32]=a;
                end_a=t;
            end else complete_a[31:0]=a;
            accepted_a=accepted_a+1;
        end
        if(bv && br) begin
            if(bh) begin
                complete_b[63:32]=b;
                end_b=t;
            end else complete_b[31:0]=b;
            accepted_b=accepted_b+1;
        end
    end
    initial begin
        if(!$value$plusargs("halves=%d",mode)) $finish_and_return(1);
        for(n=0;n<25;n=n+1) begin
            @(negedge clk);
            if(n==2) begin av=1; a=32'h00570032; end
            if(n==3) begin
                ah=1; a=32'h44556677; ar=(mode==2);
                bv=1; b=32'h00580042;
            end
            if(n==4) begin
                if(mode==2) av=0;
                bh=1; b=32'h89001122; br=(mode==1);
            end
            if(n==5 && mode==1) bv=0;
            if(n==19 && mode==1) ar=1;
            if(n==20) begin
                if(mode==1) av=0;
                else br=1;
            end
            if(n==21 && mode==2) bv=0;
        end
        if(accepted_a!=2 || accepted_b!=2 ||
            complete_a!==64'h4455667700570032 || complete_b!==64'h8900112200580042 ||
            (mode==1 ? !(end_b<end_a && held_a==16 && !held_b) :
                       !(end_a<end_b && held_b==16 && !held_a))) $finish_and_return(4);
        $display("halves case=%0d held_high_a=%0d held_high_b=%0d first_end_a=%0d first_end_b=%0d outputs=%h/%h",
          mode,held_a,held_b,end_a,end_b,complete_a,complete_b);
        $finish;
    end
endmodule
