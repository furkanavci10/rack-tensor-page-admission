module bridge_probe(
    input clk, reset, input word_valid, output word_ready,
    input [31:0] word_data, output reg frame_valid,
    output reg [31:0] accepted_digest, output reg [2:0] word_index
);
    reg [31:0] partial_digest;
    assign word_ready = !reset;
    always @(posedge clk) begin
        if (reset) begin
            partial_digest <= 0;
            frame_valid <= 0;
            word_index <= 0;
            accepted_digest <= 0;
        end else begin
            frame_valid <= 0;
            if (word_valid && word_ready) begin
                word_index <= word_index + 1;
                if (&word_index) begin
                    accepted_digest <= partial_digest ^ word_data;
                    partial_digest <= 0;
                    frame_valid <= 1;
                end else
                    partial_digest <= partial_digest ^ word_data;
            end
        end
    end
endmodule
