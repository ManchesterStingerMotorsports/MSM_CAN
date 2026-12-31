//generic CAN packet shape, generic enough that it works for classic, FD and FD pro max

#pragma once

#include <array>
#include <cstdint>

namespace msm_can {

    enum class FrameFormat {
        Classic,
        FD,
        FDWithBitrateSwitch
    };

    struct CanFrame {
        std::uint32_t id = 0;
        bool extended = false;
        FrameFormat format = FrameFormat::Classic; //classic is the default (for now)
        std::uint8_t length = 0;
        std::array<std::uint8_t, 64> data{}; // Originally wanted to use std::vector<std::byte> and ditch the length field, but rejected in favour of keeping the bytes in the packet so queues can copy it without needing heap
    };

    struct TxPacket : CanFrame {};
    struct RxPacket : CanFrame {};

} // namespace msm_can
