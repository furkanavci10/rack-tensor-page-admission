// Control-link frame receiver.
// Ordered 32-bit little-endian words arrive over valid/ready. Eight words
// make a frame; the final word's handshake accepts the whole frame. A link
// drop (link_up falling) or reset discards any partial frame. Length and IEEE
// CRC32 over the first 28 bytes are checked from the fully-latched word
// array, never from a mux the incoming word can overwrite on the final beat.
module frame_rx (
    input  logic        clk,
    input  logic        rst,
    input  logic        link_up,

    input  logic [31:0] s_data,
    input  logic        s_valid,
    output logic        s_ready,

    output logic        frame_valid,
    output logic [255:0] frame_bus,
    output logic        frame_crc_ok,
    output logic        frame_len_ok,
    input  logic        frame_ready
);
    logic [31:0] words [0:7];
    logic [2:0]  idx;
    logic        check_pending;
    logic [31:0] calc_crc;
    logic [223:0] head28;
    logic        accepting;

    genvar g;
    generate
        for (g = 0; g < 7; g = g + 1) begin : g_head
            assign head28[g*32 +: 32] = words[g];
        end
    endgenerate
    crc32_core #(.N_BYTES(28)) u_crc (.data(head28), .crc(calc_crc));

    assign accepting = s_valid && s_ready;
    assign s_ready   = link_up && !rst &&
                       !check_pending && !(frame_valid && !frame_ready);

    integer k;
    always_ff @(posedge clk) begin
        if (rst || !link_up) begin
            idx           <= 3'd0;
            frame_valid   <= 1'b0;
            frame_bus     <= '0;
            frame_crc_ok  <= 1'b0;
            frame_len_ok  <= 1'b0;
            check_pending <= 1'b0;
            for (k = 0; k < 8; k = k + 1) words[k] <= 32'd0;
        end else begin
            if (frame_valid && frame_ready)
                frame_valid <= 1'b0;

            if (accepting) begin
                words[idx] <= s_data;
                if (idx == 3'd7) begin
                    idx           <= 3'd0;
                    check_pending <= 1'b1;
                end else begin
                    idx <= idx + 3'd1;
                end
            end

            if (check_pending) begin
                check_pending <= 1'b0;
                frame_valid   <= 1'b1;
                frame_len_ok  <= (words[0][31:16] == 16'd32);
                frame_crc_ok  <= (words[7] == calc_crc);
                for (k = 0; k < 8; k = k + 1)
                    frame_bus[k*32 +: 32] <= words[k];
            end
        end
    end
endmodule
