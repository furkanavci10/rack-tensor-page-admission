// Control-link frame transmitter. Takes one 32-byte frame (CRC field may be
// supplied or zeroed; this module always recomputes it over the first 28
// bytes) and streams eight ordered 32-bit words. Pauses while link_up is low;
// a frame already fully handed to the business logic stays committed, a frame
// still in flight is retained and replayed after the link returns.
module frame_tx (
    input  logic        clk,
    input  logic        rst,
    input  logic        link_up,

    input  logic [255:0] frame_bus,
    input  logic        frame_valid,
    output logic        frame_ready,

    output logic [31:0] m_data,
    output logic        m_valid,
    input  logic        m_ready
);
    logic [31:0] words [0:7];
    logic [31:0] crc;
    logic [2:0]  idx;
    logic        busy;
    logic [223:0] head28;

    always_comb begin
        head28 = '0;
        for (int g = 0; g < 7; g++)
            head28[g*32 +: 32] = words[g];
    end
    crc32_core #(.N_BYTES(28)) u_crc (.data(head28), .crc(crc));

    assign frame_ready = !busy;
    assign m_valid     = busy && link_up;
    assign m_data      = (idx == 3'd7) ? crc : words[idx];

    always_ff @(posedge clk) begin
        if (rst) begin
            busy <= 1'b0;
            idx  <= 3'd0;
            for (int k = 0; k < 8; k = k + 1) words[k] <= 32'd0;
        end else if (!busy) begin
            if (frame_valid) begin
                busy <= 1'b1;
                idx  <= 3'd0;
                for (int k = 0; k < 8; k = k + 1)
                    words[k] <= frame_bus[k*32 +: 32];
            end
        end else if (link_up && m_ready) begin
            if (idx == 3'd7) begin
                busy <= 1'b0;
                idx  <= 3'd0;
            end else begin
                idx <= idx + 3'd1;
            end
        end
    end
endmodule
