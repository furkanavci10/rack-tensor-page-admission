#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

struct Beat {
    std::uint32_t tick;
    std::uint8_t op;
    std::uint8_t flags;
    std::uint32_t tag;
    std::uint16_t offset;
    std::uint64_t data;
};

static Beat read_beat(const std::string& text) {
    std::istringstream in(text);
    std::uint64_t tick=0, op=0, flags=0, tag=0, offset=0, data=0;
    std::string trailing;
    if (!(in>>tick>>op>>flags>>tag>>offset>>data) || (in>>trailing) ||
        tick>0xffffffffu || op==0 || op>255 || flags>255 ||
        tag>0xffffffffu || offset>65535) {
        throw std::runtime_error("来件不是有效的六字段针脚记录");
    }
    return {static_cast<std::uint32_t>(tick), static_cast<std::uint8_t>(op),
            static_cast<std::uint8_t>(flags), static_cast<std::uint32_t>(tag),
            static_cast<std::uint16_t>(offset), data};
}

int main(int argc, char* argv[]) {
    if (argc!=3) {
        std::cerr<<"需要观测记录路径和输出路径\n";
        return 2;
    }
    try {
        std::ifstream input(argv[1]);
        std::ofstream output(argv[2]);
        if (!input || !output) throw std::runtime_error("无法打开记录");
        std::string line;
        std::uint32_t last=0;
        unsigned count=0;
        while (std::getline(input,line)) {
            if (line.empty() || line.front()=='#') continue;
            const auto beat=read_beat(line);
            if (beat.tick<last) throw std::runtime_error("时间倒退");
            last=beat.tick;
            output << std::hex << std::setfill('0')
                   << std::setw(8) << beat.tick << std::setw(2) << unsigned(beat.op)
                   << std::setw(2) << unsigned(beat.flags) << std::setw(8) << beat.tag
                   << std::setw(4) << beat.offset << std::setw(16) << beat.data << '\n';
            ++count;
        }
        if (count<2 || !output) throw std::runtime_error("输入不足或写记录失败");
        std::cout<<"来件数 "<<count<<"，最后主拍 "<<last<<'\n';
    } catch (const std::exception& error) {
        std::cerr<<error.what()<<'\n';
        return 3;
    }
}
