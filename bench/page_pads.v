module page_pads(input clk,reset,input [63:0] fill_word,input fill_valid,output fill_ready,
    output reg [31:0] out_a, output reg a_valid,input a_ready,
    output reg [31:0] out_b, output reg b_valid,input b_ready,
    input [31:0] ctl_word,input ctl_valid,output ctl_ready,
    output reg [31:0] reply_word,output reg reply_valid,input reply_ready);
    reg [63:0] bank0[0:255],bank1[0:255];
    reg [63:0] q0,q1,in_word;
    reg [7:0] address;
    reg wr,selected;
    assign fill_ready=!reset;
    assign ctl_ready=!reply_valid || reply_ready;
    always @(posedge clk) begin
        if(reset) begin
            wr<=0; address<=0; selected<=0;
            a_valid<=0; b_valid<=0; reply_valid<=0;
            reply_word<=0; out_a<=0; out_b<=0; in_word<=0;
        end else begin
            wr<=fill_valid;
            if(fill_valid) in_word<=fill_word;
            if(ctl_valid && ctl_ready) begin
                address<=ctl_word[7:0]; selected<=ctl_word[8];
                reply_valid<=1; reply_word<=ctl_word;
            end else if(reply_ready) reply_valid<=0;
            if(a_ready || !a_valid) begin
                a_valid<=!wr; out_a<=q0[31:0]^q1[63:32];
            end
            if(b_ready || !b_valid) begin
                b_valid<=!wr; out_b<=q1[31:0]^q0[63:32];
            end
        end
        if(wr && !selected) bank0[address]<=in_word;
        else q0<=bank0[address];
        if(wr && selected) bank1[address]<=in_word;
        else q1<=bank1[address];
    end
endmodule
