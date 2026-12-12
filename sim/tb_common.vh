// Common testbench helpers: frame packing, CRC32 and control-link tasks for
// driving page_controller over its 32-bit register channel.
`ifndef TB_COMMON_VH
`define TB_COMMON_VH

// IEEE CRC32 over the first 28 bytes of an 8-word frame.
function automatic [31:0] tb_crc32(input [255:0] frame);
    reg [31:0] crc;
    integer i, k;
    reg [7:0] b;
    begin
        crc = 32'hffffffff;
        for (i = 0; i < 28; i = i + 1) begin
            b = frame[i*8 +: 8];
            crc = crc ^ {24'd0, b};
            for (k = 0; k < 8; k = k + 1)
                crc = (crc >> 1) ^ (crc[0] ? 32'hedb88320 : 32'd0);
        end
        tb_crc32 = ~crc;
    end
endfunction

// CRC32 over eight 64-bit words (64 bytes), matching fill_engine readback.
function automatic [31:0] tb_page_crc(input [511:0] page);
    reg [31:0] crc;
    integer i, k;
    reg [7:0] b;
    begin
        crc = 32'hffffffff;
        for (i = 0; i < 64; i = i + 1) begin
            b = page[i*8 +: 8];
            crc = crc ^ {24'd0, b};
            for (k = 0; k < 8; k = k + 1)
                crc = (crc >> 1) ^ (crc[0] ? 32'hedb88320 : 32'd0);
        end
        tb_page_crc = ~crc;
    end
endfunction

// Build a 32-byte frame (256 bits, word 0 in low bits) with CRC in word 7.
function automatic [255:0] tb_frame(
    input [7:0] op, input [7:0] flags, input [31:0] epoch,
    input [31:0] seq, input [31:0] key, input [31:0] index,
    input [63:0] payload);
    reg [255:0] f;
    begin
        // Assemble whole 32-bit words; word 0 holds bytes 0..3 little endian,
        // word 1 the epoch, and so on. No overlapping part-assigns.
        f          = 256'd0;
        f[31:0]    = {16'd32, flags, op};
        f[63:32]   = epoch;
        f[95:64]   = seq;
        f[127:96]  = key;
        f[159:128] = index;
        f[223:160] = payload;
        f[255:224] = tb_crc32(f);
        tb_frame = f;
    end
endfunction

`endif
