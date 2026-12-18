// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef LSLIDAR_DRIVER_PACKET_LENGTH_H
#define LSLIDAR_DRIVER_PACKET_LENGTH_H

#include <algorithm>
#include <string>

namespace lslidar_driver
{
namespace frame
{
constexpr int capacity = 500;
constexpr int difop_size = 188;

inline bool isDifopHeader(const std::string &model, const unsigned char *header)
{
    return (model == "M10" || model == "M10_DOUBLE" || model == "M10_GPS" ||
            model == "M10_P" || model == "M10_PLUS") &&
           header[2] == 0x55 && header[3] == 0x00;
}

// The variable-length models reserve 20 bytes for header and trailer.
inline int scanLength(const std::string &model, const unsigned char *header)
{
    if (model == "N10" || model == "L10")
        return 58;
    if (model == "M10")
        return 92;
    if (model == "N10_P")
        return 108;
    if (model == "M10_GPS")
        return 102;
    const int length = header[2] * 256 + header[3];
    return length >= 20 && length <= capacity ? length : 0;
}

// Some devices omit the leading A5. Restore it in the destination only.
inline int copyFrame(const std::string &model, const unsigned char *data, int received,
                     unsigned char (&out)[capacity], bool compensation, bool &difop)
{
    difop = false;
    if (received < 3)
        return 0;
    const int offset = data[0] == 0x5a ? 1 : 0;
    if (received < 4 - offset)
        return 0;
    out[0] = 0xa5;
    std::copy_n(data, 4 - offset, out + offset);
    if (out[0] != 0xa5 || out[1] != 0x5a)
        return 0;

    int length = scanLength(model, out);
    if (compensation && isDifopHeader(model, out))
    {
        if (received < difop_size - offset || data[difop_size - 2 - offset] != 0xfa ||
            data[difop_size - 1 - offset] != 0xfb)
            return 0;
        length = difop_size;
        difop = true;
    }
    if (length == 0 || received < length - offset)
        return 0;
    std::copy_n(data + 4 - offset, length - 4, out + 4);
    return length;
}
} // namespace frame
} // namespace lslidar_driver

#endif
