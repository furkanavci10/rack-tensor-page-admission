// Shared wire protocol definitions for the 32-byte little-endian register
// channel, used by both the deployment host tool and the simulation link.
#pragma once
#include <cstdint>
#include <cstring>
#include <array>

namespace pageproto {

constexpr std::uint32_t CRC_POLY = 0xEDB88320u;

inline std::uint32_t crc32(const std::uint8_t* p, std::size_t n) {
    std::uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < n; ++i) {
        crc ^= p[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc >> 1) ^ ((crc & 1u) ? CRC_POLY : 0u);
    }
    return ~crc;
}

// Frame layout (32 bytes, little endian).
struct Frame {
    std::uint8_t  op = 0;        // byte 0
    std::uint8_t  flags = 0;     // byte 1
    std::uint16_t length = 32;   // bytes 2-3
    std::uint32_t epoch = 0;     // bytes 4-7 device reset generation
    std::uint32_t seq = 0;       // bytes 8-11 host pipeline sequence
    std::uint32_t key = 0;       // bytes 12-15 business full key
    std::uint32_t index = 0;     // bytes 16-19 segment index
    std::uint64_t payload = 0;   // bytes 20-27 data/status bitmap
    std::uint32_t crc = 0;       // bytes 28-31

    std::array<std::uint8_t, 32> bytes() const {
        std::array<std::uint8_t, 32> b{};
        auto put = [&](std::size_t off, auto v, std::size_t n) {
            for (std::size_t i = 0; i < n; ++i)
                b[off + i] = static_cast<std::uint8_t>(v >> (8 * i));
        };
        b[0] = op; b[1] = flags;
        put(2, length, 2); put(4, epoch, 4); put(8, seq, 4);
        put(12, key, 4); put(16, index, 4); put(20, payload, 8);
        std::uint32_t computed = crc32(b.data(), 28);
        put(28, computed, 4);
        return b;
    }

    std::array<std::uint32_t, 8> words() const {
        auto b = bytes();
        std::array<std::uint32_t, 8> w{};
        for (int i = 0; i < 8; ++i)
            for (int j = 0; j < 4; ++j)
                w[i] |= static_cast<std::uint32_t>(b[i * 4 + j]) << (8 * j);
        return w;
    }

    static Frame parse(const std::array<std::uint8_t, 32>& b) {
        auto get = [&](std::size_t off, std::size_t n) {
            std::uint64_t v = 0;
            for (std::size_t i = 0; i < n; ++i)
                v |= std::uint64_t(b[off + i]) << (8 * i);
            return v;
        };
        Frame f;
        f.op = b[0]; f.flags = b[1];
        f.length = static_cast<std::uint16_t>(get(2, 2));
        f.epoch = static_cast<std::uint32_t>(get(4, 4));
        f.seq = static_cast<std::uint32_t>(get(8, 4));
        f.key = static_cast<std::uint32_t>(get(12, 4));
        f.index = static_cast<std::uint32_t>(get(16, 4));
        f.payload = get(20, 8);
        f.crc = static_cast<std::uint32_t>(get(28, 4));
        return f;
    }

    bool crc_ok() const {
        auto b = bytes();           // recomputes CRC over first 28 bytes
        return crc == crc32(b.data(), 28);
    }

    std::uint8_t status() const { return flags & 0x0F; }
    bool last_segment() const { return (flags & 0x80) != 0; }
};

// Operations.
constexpr std::uint8_t OP_SNAPSHOT   = 0x31;
constexpr std::uint8_t OP_DIFF       = 0x32;
constexpr std::uint8_t OP_RECLAIM    = 0x33;
constexpr std::uint8_t OP_CONFIRM    = 0x34;
constexpr std::uint8_t OP_QUERY      = 0x35;
constexpr std::uint8_t OP_FILL_START = 0x10;
constexpr std::uint8_t OP_FILL_WORD  = 0x11;
constexpr std::uint8_t OP_READ_REQ   = 0x12;
constexpr std::uint8_t OP_CANCEL     = 0x13;

// Reply status codes.
constexpr std::uint8_t ST_RELEASED   = 3;
constexpr std::uint8_t ST_CONFLICT   = 4;
constexpr std::uint8_t ST_BUSY       = 5;
constexpr std::uint8_t ST_CRC_BAD    = 6;
constexpr std::uint8_t ST_OCCUPIED   = 7;
constexpr std::uint8_t ST_UNKNOWN    = 8;
constexpr std::uint8_t ST_ACCEPTED   = 2;
constexpr std::uint8_t ST_EPOCH      = 5;

// Snapshot entry packing mirrored from page_dir.pack_entry. The 32-bit entry
// is {generation[31:24], logpage[23:19], holds[18:17], state[16:14], zero};
// the frozen revision travels separately in the reply payload low 16 bits.
struct SnapEntry {
    std::uint8_t  generation;
    std::uint8_t  logpage;
    std::uint8_t  holds;
    std::uint8_t  state;
    static SnapEntry decode(std::uint32_t e) {
        return {static_cast<std::uint8_t>(e >> 24),
                static_cast<std::uint8_t>((e >> 19) & 0x1F),
                static_cast<std::uint8_t>((e >> 17) & 0x3),
                static_cast<std::uint8_t>((e >> 14) & 0x7)};
    }
};

} // namespace pageproto
