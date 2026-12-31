#pragma once

#include <cstdint>
#include <optional>

#include "packet.hpp"

namespace msm_can {

    // Bus settings generated from master-dbc/network.toml.
    struct BusConfig {
        std::uint32_t nominal_bitrate;
        FrameFormat format;
        std::uint32_t data_bitrate;

        constexpr BusConfig(std::uint32_t nominal_bitrate, FrameFormat format,
                            std::uint32_t data_bitrate)
            : nominal_bitrate(nominal_bitrate), format(format), data_bitrate(data_bitrate) {} //BusConfig is called from each nodes individual .hpp (generated from master-dbc)
    };

    enum class SendResult {
        Queued,
        QueueFull,
        InvalidPacket,
        Unavailable
    };

    class Socket {
    public:
        Socket() = default;
        Socket(const Socket&) = delete;
        Socket& operator=(const Socket&) = delete;

        // interface_id is an individual CAN controller/transceiver (e.g. 0 for CAN0 which could mean LV can or HV can or who knows).
        //open() should do the following:
                // Apply or verify the bus settings before starting the interface. e.g if its a classic CAN controller dont accept CAN FD. Return false if failure
                // just be sensible and dont allow bs like a bitrate of 0 or things that will break stuff.
                // Return false if the socket is already open or the interface is in use.
                // A 0 data bitrate is valid when bit-rate switching is disabled.
        bool open(const BusConfig& bus, std::uint8_t interface_id);

        //close() should safely wrap up the interface, return all hardware whatever. keep it simple
        void close();

        // send() tries to copy the packet into the TX queue without waiting.
            // Queued confirms acceptance into the queue only.
        SendResult send(const TxPacket& packet);

        //take one packet from RX queue, return false if queue empty.
        //also call platform::notify() when queuing received data
        // Leave packet untouched if the queue is empty.
        bool receive(RxPacket& packet);

    private:
        // Empty while closed. The port uses the ID to look up its controller state.
        std::optional<std::uint8_t> interface_id_;
    };

} // namespace msm_can
