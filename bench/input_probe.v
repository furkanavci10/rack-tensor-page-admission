module input_probe(
    input clk, input reset,
    input source_valid,
    input [127:0] source_payload,
    output reg tapped_valid,
    output reg [127:0] tapped_payload
);
    always @(posedge clk) begin
        if (reset) begin
            tapped_valid <= 0;
            tapped_payload <= 0;
        end else begin
            tapped_valid <= source_valid;
            if (source_valid)
                tapped_payload <= source_payload;
        end
    end
endmodule
