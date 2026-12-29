#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace Esp32Sdr {

static const double kCs16FullScale = 32767.0;

inline void cs16ToCf32(const int16_t *in, float *out, size_t samples)
{
    for (size_t i = 0; i < 2 * samples; ++i) out[i] = static_cast<float>(in[i] / kCs16FullScale);
}

inline void cf32ToCs16(const float *in, int16_t *out, size_t samples)
{
    for (size_t i = 0; i < 2 * samples; ++i)
    {
        const double scaled = std::round(in[i] * kCs16FullScale);
        out[i] = static_cast<int16_t>(std::max(-kCs16FullScale, std::min(kCs16FullScale, scaled)));
    }
}

}  // namespace Esp32Sdr
