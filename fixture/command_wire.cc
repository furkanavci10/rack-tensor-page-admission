#include <array>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using WordList = std::array<std::uint32_t, 8>;

static std::uint32_t crc32(const WordList& packet) {
    std::uint32_t crc=0xffffffffu;
    for (unsigned word=0; word<7; ++word) {
        for (unsigned byte=0; byte<4; ++byte) {
            crc^=(packet[word]>>(byte*8))&255u;
            for (unsigned bit=0; bit<8; ++bit) {
                const std::uint32_t mask=0u-(crc&1u);
                crc=(crc>>1)^(mask&0xedb88320u);
            }
        }
    }
    return ~crc;
}

int main(int argc,char* argv[]) {
    if (argc!=3 && argc!=4) return 2;
    const unsigned frames=argc==4 ? std::stoul(argv[3]) : 4;
    std::ifstream in(argv[1]);
    std::ofstream out(argv[2]);
    if (!in || !out) return 3;
    for (unsigned n=0; n<frames; ++n) {
        std::uint32_t op=0, flags=0, epoch=0, sequence=0, key=0, index=0;
        std::uint64_t value=0;
        if (!(in>>op>>flags>>epoch>>sequence>>key>>index>>value) ||
            op==0 || op>255 || flags>255) return 4;
        WordList packet{op|(flags<<8)|(32u<<16),epoch,sequence,key,index,
                        static_cast<std::uint32_t>(value),static_cast<std::uint32_t>(value>>32),0};
        packet.back()=crc32(packet);
        for (const auto word:packet)
            out<<std::hex<<std::setw(8)<<std::setfill('0')<<word<<'\n';
    }
    return !out;
}
