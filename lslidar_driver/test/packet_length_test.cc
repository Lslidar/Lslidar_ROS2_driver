// SPDX-License-Identifier: GPL-3.0-or-later
#include "lslidar_driver/packet_length.h"
#include <cassert>
#include <vector>

using namespace lslidar_driver;

int main()
{
    unsigned char out[frame::capacity];
    bool difop = false;
    for (int length : {20, 160, frame::capacity})
    {
        std::vector<unsigned char> packet(length, 0x12);
        packet[0] = 0xa5;
        packet[1] = 0x5a;
        packet[2] = length >> 8;
        packet[3] = length & 0xff;
        for (int offset : {0, 1})
        {
            const auto *data = packet.data() + offset;
            const int size = length - offset;
            assert(frame::copyFrame("M10_P", data, size - 1, out, false, difop) == 0);
            assert(frame::copyFrame("M10_P", data, size, out, false, difop) == length);
            assert(std::equal(packet.begin(), packet.end(), out));
            assert(!difop);
        }
    }

    unsigned char header[] = {0xa5, 0x5a, 0, 0};
    for (int length : {0, 19, frame::capacity + 1})
    {
        header[2] = length >> 8;
        header[3] = length & 0xff;
        assert(frame::scanLength("M10_DOUBLE", header) == 0);
    }
    assert(frame::scanLength("N10", header) == 58);
    assert(frame::scanLength("N10_P", header) == 108);
    assert(frame::scanLength("M10_GPS", header) == 102);

    std::vector<unsigned char> config(frame::difop_size, 0);
    config[0] = 0xa5;
    config[1] = 0x5a;
    config[2] = 0x55;
    config[186] = 0xfa;
    config[187] = 0xfb;
    assert(frame::copyFrame("M10_P", config.data(), 187, out, true, difop) == 0);
    assert(frame::copyFrame("M10_P", config.data() + 1, 187, out, true, difop) == 188);
    assert(difop);
    assert(frame::copyFrame("M10", header, 3, out, false, difop) == 0);
    assert(!difop);

    std::vector<unsigned char> fixed(92, 0);
    fixed[0] = 0xa5;
    fixed[1] = 0x5a;
    assert(frame::copyFrame("M10", fixed.data(), 91, out, false, difop) == 0);
    assert(frame::copyFrame("M10", fixed.data(), 92, out, false, difop) == 92);
    assert(std::equal(fixed.begin(), fixed.end(), out));
}
