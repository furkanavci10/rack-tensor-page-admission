// 256x64 synchronous single-port storage. On iCE40 it maps to four
// SB_SPRAM16 (16384x16) blocks with the high address lines tied off; in
// simulation a plain behavioural array is used. One cycle read latency:
// q holds mem[addr] the cycle after en/addr are presented. Write and read are
// mutually exclusive on the port, matching the physical single-port contract.
module sram_bank #(
    parameter integer DEPTH = 256
) (
    input  logic         clk,
    input  logic         en,
    input  logic         we,
    input  logic [7:0]   addr,
    input  logic [63:0]  wdata,
    output logic [63:0]  q
);
`ifdef ICE40_SPRAM
    genvar i;
    generate
        for (i = 0; i < 4; i = i + 1) begin : g_spram
            SB_SRAM16 #(
                .DATA_WIDTH(16), .ADDR_WIDTH(14)
            ) u_sp (
                .CLK(clk),
                .CSB(~en),
                .WE(~we),
                .ADDR({6'd0, addr}),
                .WDATA(wdata[i*16 +: 16]),
                .MASK(16'h0000),
                .RDATA(q[i*16 +: 16])
            );
        end
    endgenerate
`else
    reg [63:0] mem [0:DEPTH-1];
    integer mi;
    initial begin
        for (mi = 0; mi < DEPTH; mi = mi + 1) mem[mi] = 64'd0;
        q = 64'd0;
    end
    always @(posedge clk) begin
        if (en) begin
            if (we) mem[addr] <= wdata;
            q <= mem[addr];
        end
    end
`endif
endmodule
