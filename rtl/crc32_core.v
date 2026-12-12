// IEEE CRC32, poly 0xEDB88320 reflected, init/xorout 0xFFFFFFFF.
// Purely combinational over an arbitrary byte vector (1..16 bytes), shared by
// the control-link frame checker and the fill-page storage readback checker.
module crc32_core #(
    parameter integer N_BYTES = 28
) (
    input  logic [N_BYTES*8-1:0] data,
    output logic [31:0]          crc
);
    function automatic [31:0] crc_step(input [31:0] cur, input [7:0] b);
        reg [31:0] x;
        integer k;
        begin
            x = cur ^ {24'd0, b};
            for (k = 0; k < 8; k = k + 1)
                x = (x >> 1) ^ (x[0] ? 32'hEDB88320 : 32'd0);
            crc_step = x;
        end
    endfunction

    always_comb begin
        crc = 32'hFFFFFFFF;
        for (int i = 0; i < N_BYTES; i = i + 1)
            crc = crc_step(crc, data[i*8 +: 8]);
        crc = ~crc;
    end
endmodule
